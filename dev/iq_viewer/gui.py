import os
import threading
import time

import numpy as np
from imgui_bundle import hello_imgui, imgui, immapp, implot
from imgui_bundle import icons_fontawesome_4 as fa  # иконки из шрифта hello_imgui по умолчанию

from .dsp import (
    BUFFER, FS, IDEAL, MODULATIONS, bit_errors, channel_path, decode, detect_modulation,
    FRAME_BITS, evm, find_packets, load, merge_packets, read_message,
)
from .live import CTRL_OFFSET, LIVE_SAMPLES, UDP_PORTS, Control

MAX_POINTS = 4000         # сколько точек рисовать на графике амплитуды (остальное прореживается)
MAX_MARKS = 200           # сколько меток пакетов рисовать
MAX_SYMBOLS = 50000       # сколько символов рисовать на созвездии

LIVE_LAG = 100000         # наименьшее отставание правого края графика от приема, отсчетов
                          # (100 мс): запас на то, что отсчеты приходят пачками
LIVE_PERIOD = 0.05        # период поиска пакетов в новых отсчетах, с

# Цвета интерфейса и графиков
ACCENT = imgui.ImVec4(0.36, 0.62, 1.00, 1)
GOOD = imgui.ImVec4(0.42, 0.82, 0.48, 1)
WARN = imgui.ImVec4(0.98, 0.76, 0.30, 1)
BAD = imgui.ImVec4(0.96, 0.42, 0.42, 1)
MARK = imgui.ImVec4(0.42, 0.82, 0.48, 0.65)
# в старых imgui-bundle флаг рамки называется border, в новых — borders
CHILD_BORDERS = getattr(imgui.ChildFlags_, "borders", None) or imgui.ChildFlags_.border
# imgui до 1.92 загружает из шрифта только латиницу, кириллица выводится как "?"
OLD_FONTS = tuple(int(x) for x in imgui.get_version().split(".")[:2]) < (1, 92)
IDEAL_COLOR = imgui.ImVec4(1.00, 0.55, 0.20, 1)
GREY = imgui.ImVec4(0.5, 0.5, 0.5, 1)


def style(flags=0, **kw):
    """Стиль элемента графика: implot.Spec в новых imgui-bundle,
    set_next_*_style + flags в старых (до implot 0.17).
    Возвращает аргументы для **, вызывать прямо в вызове plot_*."""
    if hasattr(implot, "Spec"):
        return {"spec": implot.Spec(flags=flags, **kw)}
    line = {}
    if "line_color" in kw:
        line["col"] = kw["line_color"]
    if "line_weight" in kw:
        line["weight"] = kw["line_weight"]
    if line:
        implot.set_next_line_style(**line)
    fill = {}
    if "fill_color" in kw:
        fill["col"] = kw["fill_color"]
    if "fill_alpha" in kw:
        fill["alpha_mod"] = kw["fill_alpha"]
    if fill:
        implot.set_next_fill_style(**fill)
    if "marker" in kw:
        marker = {"marker": kw["marker"]}
        if "marker_size" in kw:
            marker["size"] = kw["marker_size"]
        if "marker_fill_color" in kw:
            marker["fill"] = kw["marker_fill_color"]
        if "marker_line_color" in kw:
            marker["outline"] = kw["marker_line_color"]
        if "line_weight" in kw:
            marker["weight"] = kw["line_weight"]
        implot.set_next_marker_style(**marker)
    return {"flags": flags}


def decimate(y, i0, i1, offset=0):
    # Отсчеты [i0, i1) для графика: если их больше MAX_POINTS,
    # каждую группу заменяем парой min/max, чтобы не терять пики.
    # offset - номер отсчета y[0], время по оси считается от него
    seg = y[i0:i1]
    step = max(1, len(seg) // (MAX_POINTS // 2))
    if step == 1:
        x = offset + np.arange(i0, i1, dtype=np.float64)
        return x * 1e3 / FS, seg.astype(np.float64)
    n = len(seg) // step
    blk = seg[:n * step].reshape(n, step)
    x = np.repeat(offset + i0 + np.arange(n, dtype=np.float64) * step, 2)
    ys = np.empty(2 * n)
    ys[0::2] = blk.min(axis=1)
    ys[1::2] = blk.max(axis=1)
    return x * 1e3 / FS, ys


# ---------------- Оформление ----------------

def setup_style():
    # Тема и отступы; вызывается на первом кадре, когда контекст ImGui уже создан
    hello_imgui.apply_theme(hello_imgui.ImGuiTheme_.darcula_darker)
    s = imgui.get_style()
    s.window_padding = imgui.ImVec2(10, 10)
    s.frame_padding = imgui.ImVec2(8, 4)
    s.item_spacing = imgui.ImVec2(8, 6)
    s.cell_padding = imgui.ImVec2(4, 3)
    s.frame_rounding = 4
    s.child_rounding = 6
    s.grab_rounding = 4
    s.popup_rounding = 4
    s.scrollbar_rounding = 6
    s.window_rounding = 6
    implot.get_style().plot_padding = imgui.ImVec2(8, 8)
    implot.get_style().fit_padding = imgui.ImVec2(0, 0.08)  # запас над столбцами при подгонке


def tooltip(text):
    # Подсказка при наведении на предыдущий элемент, с переносом строк
    if text and imgui.begin_item_tooltip():
        imgui.push_text_wrap_pos(imgui.get_font_size() * 22)
        imgui.text_unformatted(text)
        imgui.pop_text_wrap_pos()
        imgui.end_tooltip()


def section(icon, title):
    # Сворачиваемый раздел панели, по умолчанию раскрыт
    return imgui.collapsing_header(f"{icon}  {title}", imgui.TreeNodeFlags_.default_open)


def begin_props(name):
    # Таблица "подпись - значение" внутри раздела
    if not imgui.begin_table(name, 2):
        return False
    imgui.table_setup_column("label", imgui.TableColumnFlags_.width_stretch, 0.48)
    imgui.table_setup_column("value", imgui.TableColumnFlags_.width_stretch, 0.52)
    return True


def prop(label, help=None):
    # Строка таблицы: подпись (со значком подсказки) слева, следующий виджет справа
    imgui.table_next_row()
    imgui.table_next_column()
    imgui.align_text_to_frame_padding()
    imgui.text(label)
    tooltip(help)
    if help:
        imgui.same_line(0, 4)
        imgui.text_disabled(fa.ICON_FA_QUESTION_CIRCLE)
        tooltip(help)
    imgui.table_next_column()
    imgui.set_next_item_width(-1)


def value(label, text, color=None, help=None):
    prop(label, help)
    if color is None:
        imgui.text(text)
    else:
        imgui.text_colored(color, text)


def half_width():
    # Ширина кнопки, чтобы две поместились в строку
    return (imgui.get_content_region_avail().x - imgui.get_style().item_spacing.x) / 2


def wide_button(label, width=-1.0):
    return imgui.button(label, imgui.ImVec2(width, 0))


def grade(x, good, warn):
    # Цвет показателя: меньше good - хорошо, меньше warn - так себе, иначе плохо
    return GOOD if x < good else WARN if x < warn else BAD


class App:
    def __init__(self, path, modulation="Авто", receiver=None, packet_samples=BUFFER):
        self.packet_samples = packet_samples
        self.path = path
        self.receiver = receiver  # None - файл, иначе прием по UDP
        self.error = ""
        self.signal = None
        self.amplitude = None
        self.offset = 0           # номер отсчета signal[0] (в live - с начала приема)
        self.view = None          # (t0, t1) в мс, применяется на следующем кадре
        self.window = max(20000, 2 * packet_samples)  # ширина окна просмотра, отсчётов
        self.cur = (0.0, 0.0)     # видимый диапазон, мс
        self.styled = False       # тема применяется на первом кадре

        # Параметры синхронизации
        self.sps = 10             # отсчетов на символ
        self.win = 64             # окно сглаживания огибающей
        self.margin = 100         # запас вокруг начала пакета
        self.result = None
        self.show_marks = True
        self.show_threshold = True

        # Созвездие
        self.mod_choice = MODULATIONS.index(modulation)
        self.detected = None      # (модуляция или None, m2, m4)
        self.only_visible = True  # только пакеты, видимые на графике амплитуды

        # Режим live
        self.paused = False
        self.force_find = False   # искать заново во всем буфере (изменились параметры)
        self.covered = None       # до этого отсчета поиск пакетов уже прошел
        self.lag = float(LIVE_LAG)  # отставание правого края графика от приема, отсчетов
        self.ymax = 0.0           # предел оси амплитуды, чтобы она не прыгала
        self.play = 0.0           # правый край графика, номер отсчета
        self.restarts = 0
        self.last_samples = 0
        self.last_data = 0.0      # когда последний раз пришли новые отсчеты
        self.rate = 0.0           # скорость приема, отсчетов/с
        self.rate_t = time.monotonic()
        self.rate_n = 0
        self.pending = None       # результат поиска из фонового потока
        self.pending_lock = threading.Lock()
        # Настройка ./main rx и ./main tx этого канала во время работы
        self.controls = {}

        if receiver is None:
            self.load()
        else:
            self.controls = {role: Control(receiver.port + off) for role, off in CTRL_OFFSET.items()}
            threading.Thread(target=self.live_worker, daemon=True).start()

    def modulation(self):
        # Выбранная вручную или определенная автоматически модуляция
        if self.mod_choice > 0:
            return MODULATIONS[self.mod_choice]
        return self.detected[0] if self.detected else None

    def load(self):
        try:
            signal = load(self.path)
        except OSError as e:
            self.signal = None
            self.error = str(e)
            return
        if len(signal) == 0:
            self.signal = None
            self.error = "Файл пустой"
            return
        self.set_signal(signal)
        self.go_to_max()

    def set_signal(self, signal):
        self.error = ""
        self.signal = signal
        self.amplitude = np.abs(signal)
        self.find()

    def live_worker(self):
        # Фоновый поток: раз в LIVE_PERIOD ищет пакеты только в новых отсчетах
        # кольцевого буфера и добавляет их к найденным раньше. Так поиск дешевый
        # и результат успевает за графиком, а отрисовка кадров не задерживается
        r = self.receiver
        found = None              # накопленный результат
        params = None             # параметры, с которыми он получен
        searched = 0              # до этого отсчета буфер уже просмотрен
        restarts = r.restarts
        while True:
            time.sleep(LIVE_PERIOD)
            sps, win, margin = self.sps, self.win, self.margin
            modulation = self.selected_modulation()
            search_params = (sps, win, margin, modulation)
            if self.force_find or r.restarts != restarts or search_params != params:
                # Параметры изменились или ./main rx перезапущен: заново по всему буферу
                self.force_find = False
                restarts = r.restarts
                found, params, searched = None, search_params, 0
            elif self.paused or r.samples == searched:
                continue
            # Захватываем и конец прошлого участка: пакет, обрезанный его краем, найдется целиком
            offset, signal = r.snapshot(searched - self.packet_samples - 2 * margin)
            if len(signal) < self.packet_samples + 2 * margin:
                continue
            end = offset + len(signal)
            result = find_packets(signal, np.abs(signal), sps, win, margin, modulation,
                                  self.packet_samples)
            result["starts"] += offset
            found = merge_packets(found, result, end - LIVE_SAMPLES, self.packet_samples)
            searched = end
            symbols = found["symbols"]
            detected = detect_modulation(symbols) if len(symbols) else None
            # Оставляем запас для пакета, который ещё не принят целиком.
            with self.pending_lock:
                self.pending = (found, detected, end - self.packet_samples - margin)

    def update_live(self):
        # Каждый кадр: свежие отсчеты из кольцевого буфера и плавный сдвиг окна
        r = self.receiver
        now = time.monotonic()
        dt = imgui.get_io().delta_time
        if r.restarts != self.restarts:
            # ./main rx перезапущен, номера отсчетов начались с нуля
            self.restarts = r.restarts
            self.play = 0.0
            self.result = None
            self.detected = None
            self.covered = None
        with self.pending_lock:
            pending, self.pending = self.pending, None
        if pending is not None and not self.paused:
            self.result, self.detected, self.covered = pending
            self.errors = {}
            if self.amplitude is not None:
                self.ymax = 1.1 * float(self.amplitude.max())
        if self.paused:
            return
        if r.samples != self.last_samples:
            self.last_samples = r.samples
            self.last_data = now
            self.offset, self.signal = r.snapshot()
            self.amplitude = np.abs(self.signal)
        if self.signal is None:
            return

        # Отставание графика: не меньше LIVE_LAG и такое, чтобы правый край не заходил
        # туда, где пакеты еще не искали. Растет сразу, уменьшается медленно
        lag = LIVE_LAG
        if self.covered is not None:
            lag = max(lag, r.samples - self.covered + 0.02 * FS)
        self.lag = min(max(lag, self.lag - 0.1 * FS * dt), LIVE_SAMPLES / 2)

        # Правый край графика идет равномерно со скоростью FS и плавно
        # подтягивается к принятому минус отставание: отсчеты приходят пачками,
        # и если привязать край прямо к ним, график будет дергаться
        target = r.samples - self.lag
        if now - self.last_data < 0.15:
            self.play += dt * FS
        err = target - self.play
        if abs(err) > 2 * LIVE_LAG:
            self.play = target    # сильно отстали или убежали - прыжок
        else:
            self.play += err * min(1.0, 2 * dt)
        self.window = min(self.window, int(LIVE_SAMPLES - self.lag))
        self.view = ((self.play - self.window) * 1e3 / FS, self.play * 1e3 / FS)

    def selected_modulation(self):
        return MODULATIONS[self.mod_choice] if self.mod_choice else None

    def find(self):
        if self.receiver is not None and not self.paused:
            self.force_find = True    # live: поиск в фоновом потоке
            return
        self.result = find_packets(self.signal, self.amplitude,
                                   self.sps, self.win, self.margin, self.selected_modulation(),
                                   self.packet_samples)
        self.result["starts"] += self.offset
        symbols = self.result["symbols"]
        self.detected = detect_modulation(symbols) if len(symbols) else None
        self.errors = {}          # модуляция -> ошибки по пакетам

    def packet_errors(self, mod):
        # Декодирование при первой надобности, отдельно для каждой модуляции
        if mod not in self.errors:
            self.errors[mod] = bit_errors(self.result["symbols"], mod)
        return self.errors[mod]

    def set_view(self, center):
        # Окно ширины self.window вокруг отсчета center
        start = max(self.offset, center - self.window // 2)
        self.view = (start * 1e3 / FS, (start + self.window) * 1e3 / FS)

    def go_to_max(self):
        self.set_view(self.offset + int(np.argmax(self.amplitude)))

    def file_settings(self):
        if not section(fa.ICON_FA_FOLDER_OPEN, "Файл"):
            return
        w = half_width()
        for i, ch in enumerate(("down", "up")):
            if i:
                imgui.same_line()
            current = os.path.abspath(self.path) == channel_path(ch)
            if current:
                imgui.push_style_color(imgui.Col_.button, imgui.get_style_color_vec4(imgui.Col_.button_active))
            if wide_button(f"Канал {ch}", w):
                self.path = channel_path(ch)
                self.load()
            if current:
                imgui.pop_style_color()
            tooltip(channel_path(ch))
        imgui.set_next_item_width(-1)
        _, self.path = imgui.input_text_with_hint("##path", "путь к .pcm", self.path)
        enter = imgui.is_item_focused() and imgui.is_key_pressed(imgui.Key.enter)
        tooltip("Файл int16 I, Q, I, Q, ... Enter - загрузить")
        if wide_button(f"{fa.ICON_FA_DOWNLOAD}  Загрузить") or enter:
            self.load()

    def live_settings(self):
        r = self.receiver
        now = time.monotonic()
        if now - self.rate_t >= 1.0:
            self.rate = (r.received - self.rate_n) / (now - self.rate_t)
            self.rate_t, self.rate_n = now, r.received
        if not section(fa.ICON_FA_RSS, "Прием (live)"):
            return
        if self.paused:
            imgui.text_colored(WARN, f"{fa.ICON_FA_PAUSE}  Пауза")
        elif self.rate == 0:
            imgui.text_colored(BAD, f"{fa.ICON_FA_CIRCLE}  Нет данных")
            tooltip("Отсчеты не приходят. Запущен ли ./main rx?")
        else:
            imgui.text_colored(GOOD, f"{fa.ICON_FA_CIRCLE}  Идет прием")
        if wide_button(f"{fa.ICON_FA_PLAY}  Продолжить" if self.paused
                       else f"{fa.ICON_FA_PAUSE}  Пауза"):
            self.paused = not self.paused
        tooltip("Пробел. На паузе график можно двигать и масштабировать")
        if begin_props("live"):
            value("Порт", f"UDP {r.port}")
            value("Принято", f"{r.received / FS:.1f} с")
            value("Датаграмм", f"{r.datagrams}")
            value("Скорость", f"{self.rate / 1e3:.0f} тыс. отсч./с",
                  GOOD if self.rate > 0.95 * FS else WARN)
            lost = 100 * r.lost / max(1, r.samples)
            value("Потеряно", f"{r.lost} ({lost:.2f} %)", GOOD if r.lost == 0 else grade(lost, 1, 5),
                  "Отсчеты из потерянных датаграмм UDP, на их месте нули")
            value("Задержка графика", f"{self.lag * 1e3 / FS:.0f} мс",
                  help="Насколько правый край графика отстает от приема: запас на "
                  "неравномерный приход отсчетов и на поиск пакетов в новых отсчетах")
            imgui.end_table()

    def sdr_settings(self, role):
        # Настройки ./main rx или ./main tx этого канала, применяются во время работы
        c = self.controls[role]
        c.update()
        rx = role == "rx"
        if not section(fa.ICON_FA_SIGNAL if rx else fa.ICON_FA_WIFI,
                       "Приемник SDR" if rx else "Передатчик SDR"):
            return
        if not c.connected():
            channel = next(k for k, v in UDP_PORTS.items() if v == self.receiver.port)
            imgui.text_disabled(f"{fa.ICON_FA_CIRCLE}  Нет связи с ./main {role}")
            tooltip(f"Нет ответа на управляющий порт UDP {c.port}. "
                    f"Запустите ./main {role} <uri> {channel} (сборка с управлением)")
            return
        imgui.text_colored(GOOD, f"{fa.ICON_FA_CIRCLE}  ./main {role} на связи")
        tooltip("Изменения применяются сразу, без перезапуска")
        if not begin_props(role):
            return
        prop("Частота", "Частота несущей. Ввод - Enter; +/- меняют на 100 Гц, с Ctrl - на 10 кГц"
             + (". Подстройкой частоты приемника можно убрать сдвиг частоты между "
                "SDR, из-за которого созвездие - кольцо" if rx else ""))
        changed, f = imgui.input_double(f"##freq_{role}", c.get("freq"), 100, 10000, "%.0f Гц",
                                        imgui.InputTextFlags_.enter_returns_true)
        if changed:
            c.set("freq", float(round(f)))
        agc = False
        if rx:
            prop("АРУ", "Автоматическая регулировка усиления AD9361. "
                 "Пока включена, усиление приемник выбирает сам")
            changed, agc = imgui.checkbox("##agc", bool(c.get("agc", int)))
            if changed:
                c.set("agc", int(agc))
        prop("Усиление", "Усиление приемного тракта" if rx else
             "Драйвер переводит в ослабление передатчика: максимум - без ослабления")
        imgui.begin_disabled(agc)
        changed, g = imgui.slider_float(f"##gain_{role}", c.get("gain"),
                                        c.get("gain_min"), c.get("gain_max"), "%.0f дБ")
        if changed:
            c.set("gain", float(round(g)))
        imgui.end_disabled()
        if not rx:
            amp_max = c.get("amp_max", int)
            prop("Амплитуда", f"Уровень символа в отсчетах 12-битного ЦАП (до {amp_max}). "
                 "У QPSK по I и Q - амплитуда / sqrt(2), мощность та же")
            changed, a = imgui.slider_int("##amp", c.get("amp", int), 0, amp_max)
            if changed:
                c.set("amp", a)
            prop("Модуляция")
            mods = ("bpsk", "qpsk")
            mod = c.get("mod", str)
            changed, i = imgui.combo("##tx_mod", mods.index(mod) if mod in mods else 0,
                                     ("BPSK", "QPSK"))
            if changed:
                c.set("mod", mods[i])
        imgui.end_table()

    def view_settings(self):
        if not section(fa.ICON_FA_EYE, "Вид"):
            return
        if begin_props("view"):
            n = len(self.signal)
            value("Длительность", f"{n / FS:.2f} с ({n} отсч.)")
            value("Амплитуда", f"макс. {self.amplitude.max():.0f}, ср. {self.amplitude.mean():.1f}")
            max_window = 2000000 if self.receiver is None else int(LIVE_SAMPLES - self.lag)
            prop("Ширина окна", "Сколько отсчетов видно на графике амплитуды")
            _, self.window = imgui.slider_int("##window", self.window, 1000, max_window,
                                              "%d отсч.", imgui.SliderFlags_.logarithmic)
            imgui.end_table()
        w = half_width()
        if wide_button(f"{fa.ICON_FA_CROSSHAIRS}  К максимуму", w):
            self.go_to_max()
        imgui.same_line()
        if wide_button(f"{fa.ICON_FA_EXPAND}  " + ("Весь файл" if self.receiver is None
                                                   else "Весь буфер"), w):
            self.view = (self.offset * 1e3 / FS, (self.offset + len(self.signal)) * 1e3 / FS)
        _, self.show_marks = imgui.checkbox("Начала пакетов", self.show_marks)
        imgui.same_line()
        _, self.show_threshold = imgui.checkbox("Порог", self.show_threshold)
        tooltip("Порог детектора энергии: посередине между шумом и сигналом")

    def sync_settings(self):
        if not section(fa.ICON_FA_SLIDERS_H, "Поиск пакетов"):
            return
        if begin_props("sync"):
            prop("Отсч. на символ", "SPS: должно совпадать с передатчиком (include/packet.h)")
            _, self.sps = imgui.input_int("##sps", self.sps)
            prop("Окно огибающей", "Длина скользящего среднего амплитуды, отсчетов. "
                 "Сглаживает огибающую перед сравнением с порогом")
            _, self.win = imgui.input_int("##win", self.win)
            prop("Запас", "Сколько отсчетов до и после фронта пакета "
                 "просматривать при поиске преамбулы")
            _, self.margin = imgui.input_int("##margin", self.margin)
            imgui.end_table()
        self.sps = max(1, self.sps)
        self.win = max(1, self.win)
        self.margin = max(0, self.margin)
        if wide_button(f"{fa.ICON_FA_SEARCH}  Найти пакеты"):
            self.find()
        if self.receiver is not None:
            tooltip("В live поиск идет сам; кнопка запускает его заново по всему буферу")

    def modulation_settings(self):
        if not section(fa.ICON_FA_BULLSEYE, "Созвездие"):
            return
        if begin_props("modulation"):
            prop("Модуляция")
            changed, self.mod_choice = imgui.combo("##modulation", self.mod_choice, MODULATIONS)
            if changed and self.signal is not None:
                self.find()
            if self.detected:
                name, m2, m4 = self.detected
                value("Определена", name or "нет", ACCENT if name else WARN,
                      f"|E[s^2]| = {m2:.2f}, |E[s^4]| = {m4:.2f}\n"
                      "BPSK: |E[s^2]| ~ 1. QPSK: |E[s^2]| ~ 0, |E[s^4]| ~ 1. "
                      "Если созвездие вращается (кольцо), оба близки к 0")
            imgui.end_table()
        _, self.only_visible = imgui.checkbox("Только видимые пакеты", self.only_visible)
        tooltip("Рисовать символы только пакетов, видимых на графике амплитуды")

    def results(self):
        if self.result is None or not section(fa.ICON_FA_CHECK_CIRCLE, "Результат"):
            return
        starts = self.result["starts"]
        if len(starts) == 0:
            imgui.text_colored(WARN, "Пакеты не найдены")
            return
        mod = self.modulation()
        if begin_props("result"):
            value("Найдено пакетов", f"{len(starts)}")
            value("Порог", f"{self.result['threshold']:.1f}")
            if mod:
                symbols = self.result["symbols"]
                errors = self.packet_errors(mod)
                n_bits = symbols.shape[1] * (2 if mod == "QPSK" else 1)
                total = errors.size * max(0, n_bits - FRAME_BITS)
                e = evm(symbols.ravel(), mod)
                value("EVM", f"{e:.1f} %", grade(e, 15, 35),
                      "Среднеквадратичное отклонение символов от ближайшей идеальной точки")
                if total:
                    ber = errors.sum() / total
                    value("BER (PRBS-9)", f"{ber:.2e}", grade(ber, 1e-4, 1e-2),
                          f"Ошибок {errors.sum()} из {total} бит (эталон - PRBS-9)")
                    ok = np.count_nonzero(errors == 0)
                    value("PRBS без ошибок", f"{ok} из {errors.size} ({100 * ok / errors.size:.0f} %)",
                          grade(1 - ok / errors.size, 0.05, 0.5))
                value("Бит в пакете", f"{n_bits}")
            imgui.end_table()
        w = half_width()
        if wide_button(f"{fa.ICON_FA_CHEVRON_LEFT}  Пред. пакет", w):
            self.step_packet(-1)
        tooltip("Стрелка влево")
        imgui.same_line()
        if wide_button(f"След. пакет  {fa.ICON_FA_CHEVRON_RIGHT}", w):
            self.step_packet(+1)
        tooltip("Стрелка вправо")
        if not mod:
            imgui.text_wrapped("Для вывода битов выберите BPSK или QPSK.")
            return
        i = self.current_packet()
        bits = decode(self.result["symbols"][i:i + 1], mod)[0]
        message, error = read_message(bits)
        imgui.text(f"Пакет {i + 1} · {starts[i] * 1e3 / FS:.3f} мс")
        imgui.text_colored(BAD if error else ACCENT, error or "CRC-16 OK")
        if message is not None:
            imgui.text_colored(WARN if error else ACCENT, f"Сообщение: {message}")
        if imgui.collapsing_header("Принятые биты"):
            data = (bits + ord("0")).tobytes().decode("ascii")
            if len(bits) > FRAME_BITS:
                imgui.text(f"PRBS-9 · ошибок {self.packet_errors(mod)[i]} из {len(bits) - FRAME_BITS}")
            if wide_button("Копировать все биты"):
                imgui.set_clipboard_text(data)
            imgui.begin_child("bits", imgui.ImVec2(0, 160), CHILD_BORDERS)
            for pos in range(0, len(data), 24):
                imgui.text(" ".join(data[j:j + 8] for j in range(pos, pos + 24, 8)))
            imgui.end_child()

    def hints(self):
        if not imgui.collapsing_header(f"{fa.ICON_FA_KEYBOARD}  Управление"):
            return
        for line in ("Колесо мыши - масштаб",
                     "ЛКМ + перетаскивание - сдвиг",
                     "ПКМ + перетаскивание - увеличить область",
                     "Двойной клик - вписать все",
                     "Стрелки влево/вправо - соседний пакет",
                     "Пробел - пауза (live)"):
            imgui.bullet_text(line)

    def settings(self):
        if self.receiver is None:
            self.file_settings()
        else:
            self.live_settings()
            self.sdr_settings("rx")
            self.sdr_settings("tx")
        if self.error:
            imgui.text_colored(BAD, f"{fa.ICON_FA_EXCLAMATION_TRIANGLE}  {self.error}")
        if self.signal is not None:
            self.view_settings()
            self.sync_settings()
            self.modulation_settings()
            self.results()
        self.hints()

    def hotkeys(self):
        if imgui.get_io().want_text_input:
            return
        if self.result is not None and len(self.result["starts"]):
            if imgui.is_key_pressed(imgui.Key.left_arrow):
                self.step_packet(-1)
            if imgui.is_key_pressed(imgui.Key.right_arrow):
                self.step_packet(+1)
        if self.receiver is not None and imgui.is_key_pressed(imgui.Key.space, False):
            self.paused = not self.paused

    def current_packet(self):
        starts = self.result["starts"]
        if self.receiver is not None and not self.paused:
            return len(starts) - 1
        center = sum(self.view or self.cur) * FS / 2000
        return int(np.argmin(np.abs(starts - (center - self.packet_samples // 2))))

    def step_packet(self, direction):
        starts = self.result["starts"]
        i = int(np.clip(self.current_packet() + direction, 0, len(starts) - 1))
        if self.receiver is not None:
            self.paused = True
        # Разрешаем пустое поле слева, чтобы можно было выбрать и первый пакет.
        left = int(starts[i]) + self.packet_samples // 2 - self.window // 2
        self.view = (left * 1e3 / FS, (left + self.window) * 1e3 / FS)

    def amplitude_plot(self, height):
        n = len(self.signal)
        if not implot.begin_plot("Амплитуда", imgui.ImVec2(-1, height)):
            return
        live = self.receiver is not None
        # В live ось амплитуды фиксирована по всему буферу: подгонка по видимой
        # части меняла бы масштаб в каждом кадре
        implot.setup_axes("Время, мс", "|I + jQ|", 0,
                          0 if live else implot.AxisFlags_.auto_fit)
        implot.setup_legend(implot.Location_.north_east, implot.LegendFlags_.horizontal)
        if live and not self.paused and self.ymax > 0:
            implot.setup_axis_limits(implot.ImAxis_.y1, 0, self.ymax, imgui.Cond_.always)
        if self.view is not None:
            implot.setup_axis_limits(implot.ImAxis_.x1, *self.view, imgui.Cond_.always)
            self.view = None
        lim = implot.get_plot_limits().x
        self.cur = (lim.min, lim.max)
        # Рисуем только видимую часть сигнала; номера отсчетов считаются от self.offset
        i0 = int(np.clip(lim.min * FS / 1e3 - self.offset, 0, n))
        i1 = int(np.clip(lim.max * FS / 1e3 + 2 - self.offset, 0, n))
        if i1 > i0:
            implot.plot_line("|I + jQ|", *decimate(self.amplitude, i0, i1, self.offset),
                             **style(line_color=ACCENT))
        if self.result is not None:
            if self.show_threshold:
                implot.plot_inf_lines("Порог", np.array([self.result["threshold"]]),
                                      **style(line_color=BAD, line_weight=1.5,
                                              flags=implot.InfLinesFlags_.horizontal))
            starts = self.result["starts"]
            vis = starts[(starts >= self.offset + i0) & (starts < self.offset + i1)]
            if self.show_marks and 0 < len(vis) <= MAX_MARKS:
                implot.plot_inf_lines("Начало пакета", vis * 1e3 / FS,
                                      **style(line_color=MARK, line_weight=1.5))
        implot.end_plot()

    def constellation_plot(self):
        symbols = self.result["symbols"] if self.result else np.zeros((0, 0))
        if self.only_visible and len(symbols):
            # Пакеты, начало которых попало в окно графика амплитуды
            t = self.result["starts"] * 1e3 / FS
            symbols = symbols[(t >= self.cur[0]) & (t < self.cur[1])]
        symbols = symbols.ravel()
        step = max(1, len(symbols) // MAX_SYMBOLS)
        symbols = symbols[::step]

        # После ### - постоянный ID: иначе при каждом изменении числа символов
        # ImPlot создает новый график и сбрасывает масштаб
        if not implot.begin_plot(f"Созвездие ({len(symbols)} симв.)###constellation",
                                 imgui.ImVec2(-1, -1), implot.Flags_.equal):
            return
        implot.setup_axes("I", "Q")
        implot.setup_axes_limits(-1.6, 1.6, -1.6, 1.6, imgui.Cond_.once)
        implot.setup_legend(implot.Location_.north_east)
        # Оси - границы решений для BPSK (по I) и QPSK (по I и Q)
        implot.plot_inf_lines("##axes_x", np.array([0.0]), **style(line_color=GREY))
        implot.plot_inf_lines("##axes_y", np.array([0.0]),
                              **style(line_color=GREY,
                                      flags=implot.InfLinesFlags_.horizontal))
        if len(symbols):
            implot.plot_scatter("Символы", symbols.real.copy(), symbols.imag.copy(),
                                **style(marker=implot.Marker_.circle, marker_size=1.5,
                                        marker_fill_color=ACCENT, marker_line_color=ACCENT,
                                        fill_alpha=0.3))
        mod = self.modulation()
        if mod:
            ideal = IDEAL[mod]
            implot.plot_scatter(f"Идеальные точки {mod}", ideal.real.copy(), ideal.imag.copy(),
                                **style(marker=implot.Marker_.cross, marker_size=10,
                                        marker_line_color=IDEAL_COLOR, line_weight=2))
        implot.end_plot()

    def timing_plot(self, height):
        if not implot.begin_plot("Начальный сдвиг отсчёта", imgui.ImVec2(-1, height),
                                 implot.Flags_.no_legend):
            return
        implot.setup_axes("Сдвиг от начала пакета, отсч.", "Пакетов",
                          0, implot.AxisFlags_.auto_fit)
        # Все возможные сдвиги (SPS // 2 ... SPS // 2 + SPS - 1), деления по целым
        first = self.sps // 2
        implot.setup_axis_limits(implot.ImAxis_.x1, first - 0.7, first + self.sps - 0.3,
                                 imgui.Cond_.always)
        # подписи и keep_default передаем явно: в старых imgui-bundle они обязательны
        ticks = range(first, first + self.sps)
        implot.setup_axis_ticks(implot.ImAxis_.x1, [float(v) for v in ticks],
                                [str(v) for v in ticks], False)
        if self.result is not None and len(self.result["taus"]):
            values, counts = np.unique(self.result["taus"], return_counts=True)
            implot.plot_bars("Пакетов", values.astype(np.float64), counts.astype(np.float64),
                             0.6, **style(fill_color=ACCENT, line_color=ACCENT))
        implot.end_plot()

    def errors_plot(self):
        # Ошибки по времени начала пакетов: та же ось, что у графика амплитуды
        mod = self.modulation()
        has = self.result is not None and len(self.result["starts"]) and mod
        title = f"Ошибки PRBS-9 ({mod})" if has else "Ошибки в пакетах (модуляция не определена)"
        if not implot.begin_plot(f"{title}###errors", imgui.ImVec2(-1, -1),
                                 implot.Flags_.no_legend):
            return
        implot.setup_axes("Время, мс", "Ошибок, бит", implot.AxisFlags_.auto_fit, 0)
        if has:
            errors = self.packet_errors(mod)
            implot.setup_axis_limits(implot.ImAxis_.y1, 0, max(1, errors.max()) * 1.15,
                                     imgui.Cond_.always)
            t = self.result["starts"] * 1e3 / FS
            implot.plot_bars("Ошибок", t, errors.astype(np.float64), self.packet_samples * 1e3 / FS,
                             **style(fill_color=BAD, line_color=BAD))
            # Область, видимая на графике амплитуды
            implot.plot_inf_lines("Окно", np.array(self.cur), **style(line_color=GREY))
        implot.end_plot()

    def placeholder(self):
        # Пояснение посередине пустой области графиков
        if self.receiver is not None:
            lines = (f"{fa.ICON_FA_RSS}  Ожидание данных на UDP {self.receiver.port}",
                     "Запустите ./main rx")
        else:
            lines = (f"{fa.ICON_FA_FOLDER_OPEN}  Нет сигнала",
                     "Выберите канал или файл слева")
        avail = imgui.get_content_region_avail()
        h = imgui.get_text_line_height_with_spacing()
        imgui.set_cursor_pos_y(imgui.get_cursor_pos_y() + (avail.y - h * len(lines)) / 2)
        for i, line in enumerate(lines):
            imgui.set_cursor_pos_x((avail.x - imgui.calc_text_size(line).x) / 2)
            if i == 0:
                imgui.text(line)
            else:
                imgui.text_disabled(line)

    def plots(self):
        if self.signal is None:
            self.placeholder()
            return
        self.amplitude_plot(imgui.get_content_region_avail().y * 0.4)
        # Ниже: квадратное созвездие слева, статистика синхронизации справа
        avail = imgui.get_content_region_avail()
        side = min(avail.y, avail.x * 0.6)
        imgui.begin_child("constellation", imgui.ImVec2(side, avail.y))
        self.constellation_plot()
        imgui.end_child()
        imgui.same_line()
        imgui.begin_child("stats", imgui.ImVec2(0, avail.y))
        has_packets = self.result is not None and len(self.result["taus"]) > 0
        spacing = imgui.get_style().item_spacing.y
        line_height = imgui.get_text_line_height_with_spacing() if has_packets else 0
        self.timing_plot(max(1, (avail.y - spacing - line_height) / 2))
        if has_packets:
            shift = self.result["taus"][-1]
            correction = self.result["timing_corrections"][-1]
            imgui.text(f"Синхронизация · начальный сдвиг {shift} отсч. · к концу пакета {correction:+.2f} отсч.")
        self.errors_plot()
        imgui.end_child()

    def gui(self):
        if not self.styled:
            setup_style()
            self.styled = True
        if self.receiver is not None:
            self.update_live()
        self.hotkeys()
        imgui.begin_child("settings", imgui.ImVec2(340, 0),
                          CHILD_BORDERS | imgui.ChildFlags_.resize_x)
        self.settings()
        imgui.end_child()
        imgui.same_line()
        imgui.begin_child("plots")
        self.plots()
        imgui.end_child()


def load_fonts():
    """Шрифт по умолчанию hello_imgui, но со всеми символами, включая кириллицу."""
    font_params = hello_imgui.FontLoadingParams()
    font_params.use_full_glyph_range = True
    font_params.merge_font_awesome = True
    hello_imgui.load_font("fonts/DroidSans.ttf", 15.0, font_params)


def run(path, modulation, receiver, title, live, packet_samples=BUFFER):
    app = App(path, modulation, receiver, packet_samples)
    params = hello_imgui.RunnerParams()
    params.callbacks.show_gui = app.gui
    params.app_window_params.window_title = title
    params.app_window_params.window_geometry.size = (1400, 850)
    # В live кадры рисуются всегда: по умолчанию без движения мыши
    # окно переходит на 10 кадров/с, и прокрутка дергается
    params.fps_idling.fps_idle = 0 if live else 10
    if OLD_FONTS:
        params.callbacks.load_additional_fonts = load_fonts
    addons = immapp.AddOnsParams()
    addons.with_implot = True
    immapp.run(params, addons)
