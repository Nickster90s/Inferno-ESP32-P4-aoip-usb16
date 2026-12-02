#!/usr/bin/env python3
"""Read the console without touching DTR/RTS.

On the Waveshare ESP32-P4-Pico the CH343's DTR/RTS lines drive the P4's EN and
boot straps, and anything that asserts them - `idf.py monitor`, `stty`, plain
`cat`, pyserial's own defaults on open - parks the chip in reset, so you get a
silent port and conclude the firmware is dead.  It usually is not.

    python3 tools/monitor.py [--port /dev/ttyACM0] [--baud 115200] [--seconds N]

Flashing still works normally with `idf.py flash`: esptool drives those same
lines deliberately, and correctly.
"""
import argparse
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("pyserial not found - source the ESP-IDF environment first "
             "(. ~/esp/esp-idf/export.sh)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--seconds", type=float, default=0, help="0 = until Ctrl-C")
    args = ap.parse_args()

    # Constructing Serial() with a port opens it and leaves the modem control
    # lines at the driver's defaults, which is what we want.  Assigning to
    # .dtr or .rts here would be the bug this script exists to avoid.
    s = serial.Serial(args.port, args.baud, timeout=0.2)
    end = time.time() + args.seconds if args.seconds else None
    try:
        while end is None or time.time() < end:
            data = s.read(8192)
            if data:
                sys.stdout.write(data.decode("utf-8", "replace").replace("\r", ""))
                sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    finally:
        s.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
