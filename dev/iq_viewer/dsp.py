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


def interpolate_iq(samples, position):
    left = int(position)
    fraction = position - left

    if fraction == 0.0:
        # Для целой позиции правый сосед не нужен, в том числе в конце буфера
        return samples[left]

    return samples[left] + fraction * (samples[left + 1] - samples[left])


def recover_symbols(mf, t0, n_symbols, sps, power, kp, ki, phase_rotation=1.0, use_mm=False):
    if not np.isfinite(power) or power <= 0:
        return None

    amplitude = np.sqrt(power)  # Мюллер–Мюллер умножает отсчет на знак, Гарднер - два отсчета

    last = len(mf) - 1
    if not 0 <= t0 <= last:
        return None

    received = np.empty(n_symbols, dtype=mf.dtype)
    positions = np.empty(n_symbols, dtype=float)

    t_prev = t0
    prev = interpolate_iq(mf, t_prev)
    received[0] = prev
    positions[0] = t_prev

    period = float(sps)
    t = t_prev + period

    for k in range(1, n_symbols):
        if not t_prev < t <= last:
            return None

        cur = interpolate_iq(mf, t)

        # Мюллер–Мюллер включается, когда оба символа пары уже относятся к данным
        if use_mm and k > len(PREAMBLE):
            # После поворота по преамбуле знак I можно использовать и для BPSK, и для QPSK
            prev_i = (prev * phase_rotation).real / amplitude
            cur_i = (cur * phase_rotation).real / amplitude
            error = cur_i * np.sign(prev_i) - prev_i * np.sign(cur_i)
        else:
            # Гарднер берет значение сигнала в середине интервала между символами
            mid = interpolate_iq(mf, (t_prev + t) / 2)
            error = np.real(np.conj(mid) * (prev - cur)) / power

        received[k] = cur
        positions[k] = t

        # ki накапливает поправку к периоду, kp сдвигает следующий отсчет
        period += ki * error
        t_prev, prev = t, cur
        t = t_prev + period + kp * error

    return received, positions


def recover_carrier(symbols, preamble, modulation):
    data = symbols[len(preamble):]
    if not data.size:
        return data

    amplitude = np.sqrt(np.mean(np.abs(data) ** 2))
    if not np.isfinite(amplitude) or amplitude <= 0:
        return data
    symbols = symbols / amplitude
    if modulation is None:
        # На коротком участке остаточный сдвиг меньше размывает моменты.
        prefix = symbols[len(preamble):len(preamble) + 32]
        modulation, _, _ = detect_modulation(prefix[None, :])

    alpha = 0.0315
    beta = 0.000252
    phase = 0.0
    omega = 0.0  # радиан на символ
    corrected = np.empty_like(symbols)
    for k, symbol in enumerate(symbols):
        y = symbol * np.exp(-1j * phase)
        corrected[k] = y
        if k < len(preamble):
            error = preamble[k] * y.imag
        elif modulation == "BPSK":
            error = np.sign(y.real) * y.imag
        elif modulation == "QPSK":
            error = (np.sign(y.real) * y.imag - np.sign(y.imag) * y.real) / np.sqrt(2)
        else:
            error = 0.0
        omega += beta * error
        phase = (phase + omega + alpha * error + np.pi) % (2 * np.pi) - np.pi

    return corrected[len(preamble):]


def find_packets(complex_signal, amplitude, sps, win, margin, modulation=None):
    # ---------------- Символьная синхронизация ----------------
    # Преамбула всегда BPSK (Баркер-13 в I), данные - BPSK или QPSK
    n_symbols = BUFFER // sps
    # Преамбула в отсчетах: 0 -> -1, 1 -> +1, каждый символ SPS раз
    preamble = 2.0 * PREAMBLE - 1
    template = np.repeat(preamble, sps)

    # 1. Поиск пакетов по энергии: порог посередине между шумом и сигналом
    env = np.convolve(amplitude, np.ones(win) / win, mode='same')
    lo, hi = np.percentile(env, [5, 95])
    above = env > (lo + hi) / 2
    rises = np.flatnonzero(above[1:] & ~above[:-1]) + 1
    # Доля отсчетов выше порога на любом отрезке - через накопленную сумму
    above_sum = np.concatenate(([0], np.cumsum(above)))

    starts = []
    taus = []
    timing_corrections = []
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

        order = 4
        guard = margin
        payload_start = margin + len(PREAMBLE) * sps + guard
        payload_end = margin + BUFFER - guard
        payload = seg[payload_start : payload_end]

        if payload.size >= 4:
            window = np.hanning(payload.size)
            spectrum = np.fft.fft(payload**order * window)
            peak = np.argmax(np.abs(spectrum))
            cfo_per_sample = np.fft.fftfreq(payload.size)[peak] / order

            n = np.arange(seg.size)
            seg = seg * np.exp(-2j * np.pi * cfo_per_sample * n)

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

        t0 = float(start + tau)
        power = float(np.mean(np.abs(blk[:, tau]) ** 2))

        phase_rotation = np.exp(-1j * np.angle(corr[p]))

        # 5. Уточняем моменты отсчета: Гарднер на преамбуле, Мюллер–Мюллер на данных
        tracked = recover_symbols(
            mf,
            t0=t0,
            n_symbols=n_symbols,
            sps=sps,
            power=power,
            kp=0.1,
            ki=0.001,
            phase_rotation=phase_rotation,
            use_mm=True,
        )
        if tracked is None:
            continue

        received, positions = tracked

        data = recover_carrier(received * phase_rotation, preamble, modulation)

        starts.append(r - margin + p)
        taus.append(sps // 2 + tau)
        # Поправка для GUI: сдвиг последнего символа относительно сетки с шагом SPS
        nominal_last = positions[0] + (n_symbols - 1) * sps
        timing_corrections.append(float(positions[-1] - nominal_last))
        symbols.append(data)

    return {
        "threshold": (lo + hi) / 2,
        "starts": np.array(starts, dtype=np.int64),
        "taus": taus,
        "timing_corrections": timing_corrections,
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
        "timing_corrections": [c for c, k in zip(old["timing_corrections"], keep) if k]
                              + [c for c, a in zip(new["timing_corrections"], add) if a],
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
