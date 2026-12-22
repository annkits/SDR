#include "packet.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace sdr {

namespace {

// Преамбула - код Баркера-13
constexpr uint8_t PREAMBLE[PREAMBLE_LEN] = {1, 1, 1, 1, 1, 0, 0, 1, 1, 0, 1, 0, 1};

// Генератор PRBS-9 (x^9 + x^5 + 1, период 511)
constexpr uint16_t PRBS9_SEED = 0x1FF;  // начальное состояние, не 0

uint8_t prbs9_next(uint16_t &lfsr) {
  const uint8_t bit = ((lfsr >> 8) ^ (lfsr >> 4)) & 1;
  lfsr = ((lfsr << 1) | bit) & 0x1FF;
  return bit;
}

int16_t dac_level(uint8_t bit, int16_t amp) {
  constexpr int DAC_SCALE = 16;  // 12 бит ЦАП в старших битах CS16
  return (bit ? amp : -amp) * DAC_SCALE;
}

size_t fill_packet(int16_t *buf, size_t n_samples, bool qpsk, int16_t amp) {
  // Длина, UTF-8 и CRC-16/CCITT-FALSE по длине и тексту, старший бит первым.
  constexpr char message[] = "Excelsior";
  constexpr size_t length = sizeof(message) - 1;
  uint8_t frame[length + 3] = {length};
  std::copy_n(message, length, frame + 1);
  uint16_t crc = 0xffff;
  for (size_t j = 0; j <= length; ++j) {
    crc ^= frame[j] << 8;
    for (int b = 0; b < 8; ++b)
      crc = (crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0);
  }
  frame[length + 1] = crc >> 8;
  frame[length + 2] = crc & 0xff;

  uint16_t lfsr = PRBS9_SEED;
  size_t pos = 0;
  auto next_bit = [&]() -> uint8_t {
    if (pos >= sizeof(frame) * 8) return prbs9_next(lfsr);
    const size_t bit = pos++;
    return (frame[bit / 8] >> (7 - bit % 8)) & 1;
  };
  const auto data_amp = qpsk ? static_cast<int16_t>(lround(amp / sqrt(2.0))) : amp;
  const size_t n_symbols = n_samples / SPS;
  const size_t preamble_symbols = std::min(n_symbols, PREAMBLE_LEN);

  if ((n_symbols - preamble_symbols) * (qpsk ? 2 : 1) < sizeof(frame) * 8)
    throw std::length_error("MTU too small for text frame");

  // Повышение частоты и свертка с прямоугольным импульсом длиной SPS
  // эквивалентны записи каждого символа в SPS последовательных отсчетов.
  for (size_t k = 0; k < n_symbols; ++k) {
    const bool preamble = k < preamble_symbols;
    const int16_t i = preamble ? dac_level(PREAMBLE[k], amp)
                               : dac_level(next_bit(), data_amp);
    const int16_t q = !preamble && qpsk ? dac_level(next_bit(), data_amp) : 0;
    for (size_t n = 0; n < SPS; ++n) {
      *buf++ = i;
      *buf++ = q;
    }
  }
  std::fill_n(buf, IQ_COMPONENTS * (n_samples % SPS), 0);
  return (n_symbols - preamble_symbols) * (qpsk ? 2 : 1);
}

}  // namespace

TxPacket::TxPacket(size_t mtu, bool qpsk) : samples(IQ_COMPONENTS * mtu), qpsk(qpsk) {}

size_t TxPacket::refill() {
  return fill_packet(samples.data(), samples.size() / IQ_COMPONENTS, qpsk, amp);
}

}  // namespace sdr
