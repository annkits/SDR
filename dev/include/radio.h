#pragma once

#include <signal.h>

#include <cstddef>
#include <cstdint>

namespace sdr {

constexpr size_t CHANNEL = 0;

int run_rx(const char *uri, double freq, const char *filename, uint16_t port,
           const volatile sig_atomic_t &running);
int run_tx(const char *uri, double freq_tx, double freq_rx, bool qpsk, uint16_t port,
           const volatile sig_atomic_t &running);

}  // namespace sdr
