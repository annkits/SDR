#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace sdr {

constexpr size_t IQ_COMPONENTS = 2;

// Параметры модуляции
constexpr size_t SPS = 10;     // отсчетов на символ (1 МГц / 10 = 100 кбод)
constexpr int16_t AMP = 1500;      // амплитуда по умолчанию, ЦАП 12 бит
constexpr int16_t AMP_MAX = 2047;  // предел ЦАП
constexpr size_t PREAMBLE_LEN = 13;

struct TxPacket {
  std::vector<int16_t> samples;
  int16_t amp = AMP;
  bool qpsk;

  TxPacket(size_t mtu, bool qpsk);
  size_t refill();
};

}  // namespace sdr
