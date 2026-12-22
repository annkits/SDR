import socket
import threading
import time

import numpy as np

# Режим live: сэмплы приходят от ./main rx по UDP (порты как в include/udp.h)
UDP_PORTS = {"down": 5555, "up": 5556}
UDP_HEADER = 8            # uint64 в начале датаграммы: номер ее первого отсчета
LIVE_SAMPLES = 500000     # длина кольцевого буфера, отсчетов (500 мс)
# Управление ./main по UDP: порт данных канала + 10 для rx, + 20 для tx (как в include/udp.h)
CTRL_OFFSET = {"rx": 10, "tx": 20}
CTRL_POLL = 0.5           # период запроса настроек, с
CTRL_SEND = 0.05          # изменения отправляются не чаще, с
CTRL_HOLD = 1.0           # сколько после изменения показывать свое значение, а не ответ процесса


class Receiver:
    # Прием UDP-датаграмм в отдельном потоке и запись в кольцевой буфер.
    # Отсчет с номером k (с начала приема в ./main rx) лежит в buf[k % size],
    # GUI забирает копию последних LIVE_SAMPLES отсчетов через snapshot()
    def __init__(self, port, size=LIVE_SAMPLES):
        self.port = port
        self.buf = np.zeros(size, dtype=np.complex64)
        self.samples = 0          # номер отсчета, следующего за последним принятым
        self.received = 0         # всего принято отсчетов
        self.lost = 0             # пропущено отсчетов (потерянные датаграммы)
        self.datagrams = 0
        self.restarts = 0         # сколько раз ./main rx перезапускался
        self.lock = threading.Lock()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        # Запас на случай, когда GUI надолго занял процессор
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)
        self.sock.bind(("127.0.0.1", port))
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        while True:
            data = self.sock.recv(65536)
            if len(data) < UDP_HEADER:
                continue
            pos = int(np.frombuffer(data, dtype='<u8', count=1)[0])
            # Дальше как в файле: int16 little-endian I, Q, I, Q, ...
            raw = np.frombuffer(data, dtype='<i2', offset=UDP_HEADER)
            n = len(raw) // 2
            x = raw[0:2 * n:2] + 1j * raw[1:2 * n:2].astype(np.float32)
            size = len(self.buf)
            with self.lock:
                if pos + n <= self.samples - size:
                    # Номер меньше, чем помещается в буфер: ./main rx запущен заново
                    self.buf[:] = 0
                    self.samples = 0
                    self.restarts += 1
                if pos > self.samples:
                    # Датаграммы потерялись: на их месте нули, а не старые отсчеты
                    gap = pos - self.samples
                    self.buf[(self.samples + np.arange(min(gap, size))) % size] = 0
                    self.lost += gap
                self.buf[(pos + np.arange(n)) % size] = x
                self.samples = max(self.samples, pos + n)
                self.received += n
                self.datagrams += 1

    def snapshot(self, start=0):
        # (номер первого отсчета, отсчеты от start до последнего принятого по порядку).
        # Если start уже вышел из буфера - с самого старого отсчета в буфере
        with self.lock:
            size = len(self.buf)
            first = max(start, self.samples - size, 0)
            n = self.samples - first
            i = first % size
            if i + n <= size:
                return first, self.buf[i:i + n].copy()
            return first, np.concatenate((self.buf[i:], self.buf[:i + n - size]))


class Control:
    # Настройка ./main rx или ./main tx во время работы (см. src/udp.cpp): команда
    # "ключ=значение ..." на управляющий порт, в ответ - текущие настройки в том же виде.
    # Изменения копятся и уходят не чаще CTRL_SEND, без изменений раз в CTRL_POLL
    # уходит пустая команда - запрос настроек
    def __init__(self, port):
        self.port = port
        self.state = {}           # последние настройки от процесса, строки
        self.replied = -1e9       # когда пришел последний ответ
        self.wanted = {}          # изменения, еще не отправленные
        self.shown = {}           # значения в виджетах
        self.edited = {}          # ключ -> когда пользователь менял его последний раз
        self.sent = -1e9
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        while True:
            try:
                data = self.sock.recv(4096)
            except OSError:
                continue
            pairs = (p.split("=", 1) for p in data.decode(errors="replace").split())
            self.state = {p[0]: p[1] for p in pairs if len(p) == 2}
            self.replied = time.monotonic()

    def connected(self):
        return time.monotonic() - self.replied < 3 * CTRL_POLL

    def get(self, key, kind=float):
        # Значение для виджета: свое, пока пользователь его недавно менял, иначе от процесса
        if time.monotonic() - self.edited.get(key, -1e9) > CTRL_HOLD and key in self.state:
            try:
                self.shown[key] = kind(float(self.state[key])) if kind is not str else self.state[key]
            except ValueError:
                pass
        return self.shown.get(key, kind())

    def set(self, key, value):
        self.shown[key] = value
        self.wanted[key] = value
        self.edited[key] = time.monotonic()

    def update(self):
        # Каждый кадр: отправка накопленных изменений или запрос настроек
        now = time.monotonic()
        if (self.wanted and now - self.sent >= CTRL_SEND) or now - self.sent >= CTRL_POLL:
            cmd = " ".join(f"{k}={v}" for k, v in self.wanted.items())
            self.wanted = {}
            self.sent = now
            try:
                self.sock.sendto(cmd.encode(), ("127.0.0.1", self.port))
            except OSError:
                pass
