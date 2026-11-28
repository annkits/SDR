import sys

if __package__:
    from .iq_viewer import gui
    from .iq_viewer.dsp import MODULATIONS, channel_path
    from .iq_viewer.live import UDP_PORTS, Receiver
else:
    from iq_viewer import gui
    from iq_viewer.dsp import MODULATIONS, channel_path
    from iq_viewer.live import UDP_PORTS, Receiver


def main():
    # Аргументы: [live] канал down/up (файл dev/build/rx_<канал>.pcm) или путь к файлу;
    # необязательно модуляция bpsk/qpsk, по умолчанию определяется автоматически.
    # live - прием от ./main rx по UDP вместо чтения файла
    args = sys.argv[1:]
    live = len(args) > 0 and args[0] == "live"
    if live:
        args = args[1:]
    arg = args[0] if args else "down"
    path = channel_path(arg) if arg in ("down", "up") else arg
    modulation = args[1].upper() if len(args) > 1 else "Авто"
    if modulation not in MODULATIONS:
        print(f"Неизвестная модуляция: {args[1]} (ожидается bpsk или qpsk)")
        return
    receiver = None
    title = "Приемник BPSK/QPSK"
    if live:
        if arg not in UDP_PORTS:
            print(f"Для live нужен канал down или up, а не {arg}")
            return
        try:
            receiver = Receiver(UDP_PORTS[arg])
        except OSError as e:
            print(f"Не удалось открыть UDP-порт {UDP_PORTS[arg]}: {e}")
            return
        title += f" (live, {arg})"
    gui.run(path, modulation, receiver, title, live)


if __name__ == "__main__":
    main()
