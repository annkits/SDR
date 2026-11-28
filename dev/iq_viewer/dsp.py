import os

import numpy as np

FS = 1e6                  # частота дискретизации, как в main.cpp
BUFFER = 1920             # отсчетов в пакете
PREAMBLE = np.array([1, 1, 1, 1, 1, 0, 0, 1, 1, 0, 1, 0, 1], dtype=np.uint8)  # Баркер-13

MODULATIONS = ("Авто", "BPSK", "QPSK")
# Идеальные точки созвездий при единичной средней мощности
IDEAL = {
    "BPSK": np.array([1, -1], dtype=complex),
    "QPSK": np.array([1 + 1j, -1 + 1j, -1 - 1j, 1 - 1j]) / np.sqrt(2),
}


# Генератор PRBS-9 как в main.cpp (x^9 + x^5 + 1, сброс в начале каждого пакета)
PRBS9_SEED = 0x1FF


def prbs9(n):
    lfsr = PRBS9_SEED
    bits = np.empty(n, dtype=np.uint8)
    for i in range(n):
        bit = ((lfsr >> 8) ^ (lfsr >> 4)) & 1
        lfsr = ((lfsr << 1) | bit) & 0x1FF
        bits[i] = bit
    return bits


def channel_path(channel):
    # Файл канала down/up: dev/build/rx_<канал>.pcm
    return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                        "build", f"rx_{channel}.pcm")


def load(name):
    # Формат файла: int16 little-endian I, Q, I, Q, ...
    data = np.fromfile(name, dtype='<i2').astype(np.float32)
    n = len(data) // 2
    return data[0:2 * n:2] + 1j * data[1:2 * n:2]


def find_packets(complex_signal, amplitude, sps, win, margin):
    # ---------------- Символьная синхронизация ----------------
    # Преамбула всегда BPSK (Баркер-13 в I), данные - BPSK или QPSK
    n_symbols = BUFFER // sps
    # Преамбула в отсчетах: 0 -> -1, 1 -> +1, каждый символ SPS раз
    template = np.repeat(2.0 * PREAMBLE - 1, sps)

    # 1. Поиск пакетов по энергии: порог посередине между шумом и сигналом
    env = np.convolve(amplitude, np.ones(win) / win, mode='same')
    lo, hi = np.percentile(env, [5, 95])
    above = env > (lo + hi) / 2
    rises = np.flatnonzero(above[1:] & ~above[:-1]) + 1
    # Доля отсчетов выше порога на любом отрезке - через накопленную сумму
    above_sum = np.concatenate(([0], np.cumsum(above)))

    starts = []
    taus = []
    symbols = []
    next_free = 0             # раньше этого отсчета новый пакет не ищем

    for r in rises:
        if r < next_free:     # фронт внутри уже найденного пакета
            continue
        if r < margin or r + BUFFER + margin > len(complex_signal):
            continue
        if above_sum[r + BUFFER] - above_sum[r] < 0.8 * BUFFER:  # выброс шума
            continue
        seg = complex_signal[r - margin:r + BUFFER + margin]

        # 2. Корреляция с преамбулой: пик - начало пакета, фаза пика - фаза несущей
        corr = np.correlate(seg[:2 * margin + len(template)], template, mode='valid')
        p = int(np.argmax(np.abs(corr)))
        next_free = r - margin + p + BUFFER

        # 3. Согласованный фильтр: импульс прямоугольный, фильтр - сумма SPS отсчетов
        mf = np.convolve(seg, np.ones(sps), mode='full')

        # 4. Момент отсчета: сдвиг внутри символа с максимальной энергией.
        #    Окно сдвинуто на SPS // 2 из-за задержки фильтров
        start = p + sps // 2
        blk = mf[start:start + n_symbols * sps].reshape(n_symbols, sps)
        tau = int(np.argmax(np.sum(np.abs(blk) ** 2, axis=0)))

        # 5. Символы данных: поворот на фазу преамбулы, мощность приводится к 1
        data = blk[len(PREAMBLE):, tau] * np.exp(-1j * np.angle(corr[p]))
        data /= np.sqrt(np.mean(np.abs(data) ** 2))

        starts.append(r - margin + p)
        taus.append(sps // 2 + tau)
        symbols.append(data)

    return {
        "threshold": (lo + hi) / 2,
        "starts": np.array(starts, dtype=np.int64),
        "taus": taus,
        # строка - пакет, столбец - символ данных
        "symbols": np.array(symbols) if symbols else np.zeros((0, 0), dtype=complex),
    }


def merge_packets(old, new, oldest):
    # Live: пакеты, найденные раньше (кроме начавшихся до отсчета oldest - они ушли
    # из буфера), плюс новые. Участки поиска перекрываются, поэтому новый пакет,
    # начавшийся не позже последнего старого (с точностью до полпакета), - повтор
    if old is None:
        return new
    keep = old["starts"] >= oldest
    last = old["starts"][-1] if len(old["starts"]) else -BUFFER
    add = new["starts"] > last + BUFFER // 2
    symbols = [s for s in (old["symbols"][keep], new["symbols"][add]) if s.size]
    return {
        "threshold": new["threshold"],
        "starts": np.concatenate((old["starts"][keep], new["starts"][add])),
        "taus": [t for t, k in zip(old["taus"], keep) if k]
                + [t for t, a in zip(new["taus"], add) if a],
        "symbols": np.concatenate(symbols) if symbols else np.zeros((0, 0), dtype=complex),
    }


def detect_modulation(symbols):
    # Возведение в степень M: у BPSK |E[s^2]| ~ 1, у QPSK |E[s^2]| ~ 0, но |E[s^4]| ~ 1.
    # Считается по каждому пакету (фаза у пакетов разная), берется медиана
    m2 = np.median(np.abs(np.mean(symbols ** 2, axis=1)))
    m4 = np.median(np.abs(np.mean(symbols ** 4, axis=1)))
    if m2 > 0.5:
        return "BPSK", m2, m4
    if m4 > 0.5:
        return "QPSK", m2, m4
    return None, m2, m4


def evm(symbols, modulation):
    # EVM: среднеквадратичное отклонение от ближайшей идеальной точки, %
    ideal = IDEAL[modulation]
    nearest = ideal[np.argmin(np.abs(symbols[:, None] - ideal[None, :]), axis=1)]
    return 100 * np.sqrt(np.mean(np.abs(symbols - nearest) ** 2))


def decode(symbols, modulation):
    # Решение по знаку: BPSK - бит из I; QPSK - пара бит (I, Q), как в main.cpp.
    # symbols - строки-пакеты, результат - строки бит
    if modulation == "BPSK":
        return (symbols.real > 0).astype(np.uint8)
    bits = np.empty((symbols.shape[0], 2 * symbols.shape[1]), dtype=np.uint8)
    bits[:, 0::2] = symbols.real > 0
    bits[:, 1::2] = symbols.imag > 0
    return bits


def bit_errors(symbols, modulation):
    # Ошибки по пакетам: сравнение с эталонной PRBS-9
    bits = decode(symbols, modulation)
    return np.sum(bits != prbs9(bits.shape[1])[None, :], axis=1)
