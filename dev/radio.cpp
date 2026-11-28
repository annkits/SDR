#include "radio.h"

#include "packet.h"
#include "udp.h"

#include <SoapySDR/Formats.h>
#include <stdio.h>

#include <algorithm>
#include <memory>
#include <vector>

namespace sdr {

namespace {

constexpr double SAMPLE_RATE = 1e6;
constexpr long STREAM_TIMEOUT_US = 400000;
constexpr long long TX_DELAY_NS = 4000000;

using Device = std::unique_ptr<SoapySDRDevice, decltype(&SoapySDRDevice_unmake)>;
struct FileCloser {
  void operator()(FILE *file) const { fclose(file); }
};

Device make_device(const char *uri) {
  SoapySDRKwargs args = {};
  SoapySDRKwargs_set(&args, "driver", "plutosdr");
  SoapySDRKwargs_set(&args, "uri", uri);
  SoapySDRKwargs_set(&args, "direct", "1");              // прямой доступ к буферам
  SoapySDRKwargs_set(&args, "timestamp_every", "1920");  // размер буфера с меткой времени
  SoapySDRKwargs_set(&args, "loopback", "0");            // работа через антенны
  SoapySDRDevice *sdr = SoapySDRDevice_make(&args);
  SoapySDRKwargs_clear(&args);
  if (!sdr) {
    printf("SoapySDRDevice_make fail (%s): %s\n", uri, SoapySDRDevice_lastError());
  }
  return Device(sdr, SoapySDRDevice_unmake);
}

class Stream {
 public:
  Stream(SoapySDRDevice *device, int direction)
      : device(device),
        stream(SoapySDRDevice_setupStream(device, direction, SOAPY_SDR_CS16, &CHANNEL, 1, nullptr)) {}

  Stream(const Stream &) = delete;
  Stream &operator=(const Stream &) = delete;

  ~Stream() {
    if (active) SoapySDRDevice_deactivateStream(device, stream, 0, 0);
    if (stream) SoapySDRDevice_closeStream(device, stream);
  }

  SoapySDRStream *get() const { return stream; }

  bool activate() {
    active = SoapySDRDevice_activateStream(device, stream, 0, 0, 0) == 0;
    if (!active) printf("activateStream fail: %s\n", SoapySDRDevice_lastError());
    return active;
  }

  size_t mtu() const { return SoapySDRDevice_getStreamMTU(device, stream); }

 private:
  SoapySDRDevice *device;
  SoapySDRStream *stream;
  bool active = false;
};

}  // namespace

int run_rx(const char *uri, double freq, const char *filename, uint16_t port,
           const volatile sig_atomic_t &running) {
  const auto sdr = make_device(uri);
  if (!sdr) return 1;

  printf("RX freq: %.0f Hz\n", freq);
  SoapySDRDevice_setSampleRate(sdr.get(), SOAPY_SDR_RX, CHANNEL, SAMPLE_RATE);
  SoapySDRDevice_setFrequency(sdr.get(), SOAPY_SDR_RX, CHANNEL, freq, nullptr);
  SoapySDRDevice_setGain(sdr.get(), SOAPY_SDR_RX, CHANNEL, 20.0);

  Stream rx(sdr.get(), SOAPY_SDR_RX);
  if (!rx.get()) {
    printf("setupStream RX fail: %s\n", SoapySDRDevice_lastError());
    return 1;
  }
  if (!rx.activate()) return 1;

  const size_t mtu = rx.mtu();
  printf("RX MTU: %zu\n", mtu);
  std::vector<int16_t> buffer(IQ_COMPONENTS * mtu);
  void *buffs[] = {buffer.data()};

  const std::unique_ptr<FILE, FileCloser> file(fopen(filename, "wb"));
  if (!file) {
    printf("Cannot open %s\n", filename);
    return 1;
  }

  const UdpSocket live;
  if (live.get() < 0) printf("UDP socket fail, live view disabled\n");
  const auto addr = loopback_address(port);
  printf("Live: UDP 127.0.0.1:%u\n", port);
  const UdpSocket control;
  const int ctrl = bind_control(control.get(), port + CTRL_OFFSET_RX);

  size_t buffers_read = 0;
  uint64_t samples_read = 0;
  long long last_time = 0;
  while (running) {
    int flags = 0;
    long long time_ns = 0;
    const int count = SoapySDRDevice_readStream(sdr.get(), rx.get(), buffs, mtu,
                                                 &flags, &time_ns, STREAM_TIMEOUT_US);
    if (count < 0) {
      printf("readStream error: %i\n", count);
      continue;
    }

    printf("Buffer: %zu - Samples: %i, Flags: %i, Time: %lli, TimeDiff: %lli\n",
           buffers_read, count, flags, time_ns, time_ns - last_time);
    fwrite(buffer.data(), sizeof(int16_t), IQ_COMPONENTS * count, file.get());
    send_samples(live.get(), addr, buffer.data(), count, samples_read);
    samples_read += count;
    last_time = time_ns;
    ++buffers_read;
    handle_control(sdr.get(), ctrl);
  }

  printf("Saved %zu buffers to %s\n", buffers_read, filename);
  return 0;
}

int run_tx(const char *uri, double freq_tx, double freq_rx, bool qpsk, uint16_t port,
           const volatile sig_atomic_t &running) {
  const auto sdr = make_device(uri);
  if (!sdr) return 1;

  printf("TX freq: %.0f Hz\n", freq_tx);
  // Поток RX передатчика нужен для текущих меток времени.
  SoapySDRDevice_setSampleRate(sdr.get(), SOAPY_SDR_RX, CHANNEL, SAMPLE_RATE);
  SoapySDRDevice_setSampleRate(sdr.get(), SOAPY_SDR_TX, CHANNEL, SAMPLE_RATE);
  SoapySDRDevice_setFrequency(sdr.get(), SOAPY_SDR_RX, CHANNEL, freq_rx, nullptr);
  SoapySDRDevice_setFrequency(sdr.get(), SOAPY_SDR_TX, CHANNEL, freq_tx, nullptr);
  SoapySDRDevice_setGain(sdr.get(), SOAPY_SDR_TX, CHANNEL, 89.0);

  Stream tx(sdr.get(), SOAPY_SDR_TX);
  if (!tx.get()) {
    printf("setupStream TX fail: %s\n", SoapySDRDevice_lastError());
    return 1;
  }
  Stream rx(sdr.get(), SOAPY_SDR_RX);
  if (!rx.get()) {
    printf("setupStream RX fail: %s\n", SoapySDRDevice_lastError());
    return 1;
  }
  if (!tx.activate() || !rx.activate()) return 1;

  const size_t tx_mtu = tx.mtu();
  const size_t rx_mtu = rx.mtu();
  printf("TX MTU: %zu, RX MTU: %zu\n", tx_mtu, rx_mtu);
  TxPacket packet(tx_mtu, qpsk);
  const size_t data_bits = packet.refill();
  const size_t symbols = tx_mtu / SPS;
  const size_t preamble_symbols = std::min(symbols, PREAMBLE_LEN);
  printf("%s: SPS %zu, symbols per packet %zu (preamble %zu + data %zu), data bits %zu\n",
         qpsk ? "QPSK" : "BPSK", SPS, symbols, preamble_symbols, symbols - preamble_symbols, data_bits);

  const std::vector<int16_t> silence(IQ_COMPONENTS * tx_mtu);
  std::vector<int16_t> rx_buffer(IQ_COMPONENTS * rx_mtu);
  void *rx_buffs[] = {rx_buffer.data()};
  const UdpSocket control;
  const int ctrl = bind_control(control.get(), port + CTRL_OFFSET_TX);

  long long rx_time = 0;
  size_t buffers_sent = 0;
  while (running) {
    int flags = 0;
    const int received = SoapySDRDevice_readStream(sdr.get(), rx.get(), rx_buffs, rx_mtu,
                                                    &flags, &rx_time, STREAM_TIMEOUT_US);
    if (received < 0) {
      printf("readStream error: %i\n", received);
      continue;
    }

    // Четные буферы несут пакет, нечетные содержат тишину.
    const void *tx_buffs[] = {(buffers_sent % 2 == 0) ? packet.samples.data() : silence.data()};
    flags = SOAPY_SDR_HAS_TIME;
    const int sent = SoapySDRDevice_writeStream(sdr.get(), tx.get(), tx_buffs, tx_mtu,
                                                &flags, rx_time + TX_DELAY_NS, STREAM_TIMEOUT_US);
    if (sent < 0 || static_cast<size_t>(sent) != tx_mtu) printf("TX Failed: %i\n", sent);
    if (buffers_sent % 100 == 0) printf("buffers sent: %zu\n", buffers_sent);
    ++buffers_sent;
    handle_control(sdr.get(), ctrl, &packet);
  }
  return 0;
}

}  // namespace sdr
