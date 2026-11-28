#include "udp.h"

#include "packet.h"
#include "radio.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>

namespace sdr {

namespace {

// Отсчетов в датаграмме: 8 + 360 * 4 = 1448 байт, без IP-фрагментации
// (фрагментированные датаграммы на loopback в WSL могут теряться).
// В начале датаграммы uint64 - номер ее первого отсчета с начала приема,
// по нему read.py ставит отсчеты на свое место и видит потери
constexpr int UDP_CHUNK = 360;

// Одна команда без ожидания: текст в buf, отправитель в from. false - команд нет
bool recv_control(int sock, char *buf, size_t size, struct sockaddr_in *from) {
  if (sock < 0) return false;
  socklen_t len = sizeof(*from);
  ssize_t n = recvfrom(sock, buf, size - 1, MSG_DONTWAIT, reinterpret_cast<sockaddr *>(from), &len);
  if (n < 0) return false;
  buf[n] = 0;
  return true;
}

// Следующая пара "ключ=значение" из команды: ключ - возвращаемое значение, NULL - пар больше нет
char *next_pair(char **save, char *cmd, char **value) {
  for (char *tok = strtok_r(cmd, " \n", save); tok; tok = strtok_r(nullptr, " \n", save)) {
    char *eq = strchr(tok, '=');
    if (!eq) continue;
    *eq = 0;
    *value = eq + 1;
    return tok;
  }
  return nullptr;
}

void reply_control(int sock, const struct sockaddr_in *to, const char *text) {
  sendto(sock, text, strlen(text), MSG_DONTWAIT, reinterpret_cast<const sockaddr *>(to), sizeof(*to));
}

}  // namespace

UdpSocket::UdpSocket() : fd(socket(AF_INET, SOCK_DGRAM, 0)) {}

UdpSocket::~UdpSocket() {
  if (fd >= 0) close(fd);
}

sockaddr_in loopback_address(uint16_t port) {
  sockaddr_in addr = {};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port);
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  return addr;
}

// ---------------- Управление по UDP ----------------

int bind_control(int sock, uint16_t port) {
  if (sock < 0) return -1;
  const auto addr = loopback_address(port);
  if (bind(sock, reinterpret_cast<const sockaddr *>(&addr), sizeof(addr)) < 0) {
    printf("Control: bind UDP %u fail, управление отключено\n", port);
    return -1;
  }
  printf("Control: UDP 127.0.0.1:%u\n", port);
  return sock;
}

void handle_control(SoapySDRDevice *sdr, int sock, TxPacket *packet) {
  const int direction = packet ? SOAPY_SDR_TX : SOAPY_SDR_RX;
  char cmd[512];
  sockaddr_in from;
  while (recv_control(sock, cmd, sizeof(cmd), &from)) {
    bool refill = false;
    char *save, *value;
    for (char *key = next_pair(&save, cmd, &value); key; key = next_pair(&save, nullptr, &value)) {
      printf("Control: %s = %s\n", key, value);
      if (strcmp(key, "freq") == 0) {
        SoapySDRDevice_setFrequency(sdr, direction, CHANNEL, atof(value), nullptr);
      } else if (strcmp(key, "gain") == 0) {
        SoapySDRDevice_setGain(sdr, direction, CHANNEL, atof(value));
      } else if (!packet && strcmp(key, "agc") == 0) {
        SoapySDRDevice_setGainMode(sdr, direction, CHANNEL, atoi(value) != 0);
      } else if (packet && strcmp(key, "amp") == 0) {
        packet->amp = std::max(0, std::min(atoi(value), static_cast<int>(AMP_MAX)));
        refill = true;
      } else if (packet && strcmp(key, "mod") == 0) {
        if (strcmp(value, "qpsk") == 0 || strcmp(value, "bpsk") == 0) {
          packet->qpsk = strcmp(value, "qpsk") == 0;
          refill = true;
        }
      }
    }
    if (refill) packet->refill();

    const auto gain_range = SoapySDRDevice_getGainRange(sdr, direction, CHANNEL);
    const double freq = SoapySDRDevice_getFrequency(sdr, direction, CHANNEL);
    const double gain = SoapySDRDevice_getGain(sdr, direction, CHANNEL);
    char reply[256];
    if (packet) {
      snprintf(reply, sizeof(reply),
               "role=tx freq=%.0f gain=%.1f gain_min=%.1f gain_max=%.1f amp=%d amp_max=%d mod=%s",
               freq, gain, gain_range.minimum, gain_range.maximum,
               packet->amp, AMP_MAX, packet->qpsk ? "qpsk" : "bpsk");
    } else {
      snprintf(reply, sizeof(reply),
               "role=rx freq=%.0f gain=%.1f gain_min=%.1f gain_max=%.1f agc=%d",
               freq, gain, gain_range.minimum, gain_range.maximum,
               SoapySDRDevice_getGainMode(sdr, direction, CHANNEL) ? 1 : 0);
    }
    reply_control(sock, &from, reply);
  }
}

void send_samples(int sock, const sockaddr_in &addr, const int16_t *samples,
                  int count, uint64_t first_sample) {
  if (sock < 0) return;
  unsigned char datagram[sizeof(uint64_t) + UDP_CHUNK * IQ_COMPONENTS * sizeof(int16_t)];
  for (int offset = 0; offset < count; offset += UDP_CHUNK) {
    const uint64_t position = first_sample + offset;
    const size_t payload_size = std::min(count - offset, UDP_CHUNK) * IQ_COMPONENTS * sizeof(int16_t);
    memcpy(datagram, &position, sizeof(position));
    memcpy(datagram + sizeof(position), samples + IQ_COMPONENTS * offset, payload_size);
    sendto(sock, datagram, sizeof(position) + payload_size, MSG_DONTWAIT,
           reinterpret_cast<const sockaddr *>(&addr), sizeof(addr));
  }
}

}  // namespace sdr
