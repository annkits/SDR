#pragma once

#include <SoapySDR/Device.h>
#include <netinet/in.h>
#include <stdint.h>

namespace sdr {

// UDP-порты на localhost: приемник шлет копию сэмплов для read.py live
constexpr uint16_t UDP_PORT_DOWN = 5555;
constexpr uint16_t UDP_PORT_UP   = 5556;

// Управление по UDP: read.py live шлет на управляющий порт команду
// "ключ=значение ..." (пустая - только запрос), процесс применяет ее между
// буферами и отвечает текущими настройками в том же виде.
// Порт: порт данных канала + 10 для rx, + 20 для tx
constexpr uint16_t CTRL_OFFSET_RX = 10;
constexpr uint16_t CTRL_OFFSET_TX = 20;

struct TxPacket;

class UdpSocket {
 public:
  UdpSocket();
  UdpSocket(const UdpSocket &) = delete;
  UdpSocket &operator=(const UdpSocket &) = delete;
  ~UdpSocket();

  int get() const { return fd; }

 private:
  int fd;
};

sockaddr_in loopback_address(uint16_t port);
int bind_control(int sock, uint16_t port);
void handle_control(SoapySDRDevice *sdr, int sock, TxPacket *packet = nullptr);
void send_samples(int sock, const sockaddr_in &addr, const int16_t *samples,
                  int count, uint64_t first_sample);

}  // namespace sdr
