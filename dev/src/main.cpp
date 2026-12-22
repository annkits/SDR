#include "radio.h"
#include "udp.h"

#include <stdio.h>
#include <string.h>

namespace {

// Флаг остановки по Ctrl+C
static volatile sig_atomic_t running = 1;
static void on_sigint(int) { running = 0; }

// Частоты каналов: downlink и uplink
constexpr double FREQ_DOWN = 433e6;
constexpr double FREQ_UP   = 434e6;

}  // namespace

int main(int argc, char *argv[]) {
  if (argc < 4) {
    // URI у двух SDR разный (SoapySDRUtil --find)
    printf("Использовать так: %s <rx|tx> <uri> <down|up> [bpsk|qpsk]\n", argv[0]);
    printf("  down - прямой канал (downlink), %.0f МГц\n", FREQ_DOWN / 1e6);
    printf("  up   - обратный канал (uplink), %.0f МГц\n", FREQ_UP / 1e6);
    printf("  bpsk|qpsk - модуляция передатчика, по умолчанию bpsk\n");
    printf("Примеры:\n");
    printf("  %s tx usb:1.3.5 down   # SDR №1 передает на %.0f МГц\n", argv[0], FREQ_DOWN / 1e6);
    printf("  %s rx usb:1.5.5 down   # SDR №2 принимает на %.0f МГц\n", argv[0], FREQ_DOWN / 1e6);
    printf("  %s tx usb:1.5.5 up qpsk  # SDR №2 передает QPSK на %.0f МГц\n", argv[0], FREQ_UP / 1e6);
    printf("  %s rx usb:1.3.5 up     # SDR №1 принимает на %.0f МГц\n", argv[0], FREQ_UP / 1e6);
    return 1;
  }
  const char *uri = argv[2];
  const char *channel = argv[3];

  double freq, freq_other;
  const char *filename;
  uint16_t port;
  if (strcmp(channel, "down") == 0) {
    freq = FREQ_DOWN; freq_other = FREQ_UP; filename = "rx_down.pcm"; port = sdr::UDP_PORT_DOWN;
  } else if (strcmp(channel, "up") == 0) {
    freq = FREQ_UP; freq_other = FREQ_DOWN; filename = "rx_up.pcm"; port = sdr::UDP_PORT_UP;
  } else {
    printf("Ошибка канала: %s (ожидается down или up)\n", channel);
    return 1;
  }

  // Модуляция нужна только передатчику, приемник пишет сырые I/Q
  bool qpsk = false;
  if (argc > 4) {
    if (strcmp(argv[4], "qpsk") == 0) {
      qpsk = true;
    } else if (strcmp(argv[4], "bpsk") != 0) {
      printf("Ошибка модуляции: %s (ожидается bpsk или qpsk)\n", argv[4]);
      return 1;
    }
  }

  signal(SIGINT, on_sigint);
  if (strcmp(argv[1], "rx") == 0) return sdr::run_rx(uri, freq, filename, port, running);
  if (strcmp(argv[1], "tx") == 0) return sdr::run_tx(uri, freq, freq_other, qpsk, port, running);
  printf("Ошибка режима работы\n");
  return 1;
}
