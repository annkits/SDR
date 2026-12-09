import argparse

if __package__:
    from .iq_viewer.dsp import MODULATIONS, channel_path
    from .iq_viewer.live import UDP_PORTS, Receiver
else:
    from iq_viewer.dsp import MODULATIONS, channel_path
    from iq_viewer.live import UDP_PORTS, Receiver


def main():
    # Аргументы: [live] канал down/up (файл dev/build/rx_<канал>.pcm) или путь к файлу;
    # необязательно модуляция bpsk/qpsk, по умолчанию определяется автоматически.
    # live - прием от ./main rx по UDP вместо чтения файла
    parser = argparse.ArgumentParser(description="Приёмник BPSK/QPSK для файла или UDP")
    parser.add_argument("source", nargs="*", metavar="ИСТОЧНИК",
                        help="[live] down|up или путь к PCM, затем bpsk|qpsk")
    options = parser.parse_args()
    args = options.source
    live = bool(args) and args[0] == "live"
    if live:
        args = args[1:]
    if len(args) > 2:
        parser.error("ожидается канал или файл и необязательная модуляция")
    arg = args[0] if args else "down"
    path = channel_path(arg) if arg in ("down", "up") else arg
    requested = args[1].casefold() if len(args) > 1 else "авто"
    modulation = next((name for name in MODULATIONS if name.casefold() == requested), None)
    if modulation is None:
        print(f"Неизвестная модуляция: {args[1]} (ожидается bpsk или qpsk)")
        return
    if __package__:
        from .iq_viewer import gui
    else:
        from iq_viewer import gui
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
