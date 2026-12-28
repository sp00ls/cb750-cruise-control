"""Record ESP32 serial output verbatim to a new capture file."""
import argparse
from pathlib import Path
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="ESP32 USB serial device")
    parser.add_argument("output", type=Path)
    parser.add_argument("--seconds", type=float, default=30)
    parser.add_argument("--baud", type=int, default=921600)
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error("--seconds must be positive")
    import serial

    args.output.parent.mkdir(parents=True, exist_ok=True)
    if args.output.exists():
        parser.error(f"output already exists: {args.output}")
    with serial.Serial(
        args.port, args.baud, timeout=0.2
    ) as port, args.output.open("xb") as output:
        end = time.monotonic() + args.seconds
        try:
            while time.monotonic() < end:
                data = port.read(port.in_waiting or 1)
                output.write(data)
        except KeyboardInterrupt:
            pass
    print(f"Saved {args.output} ({args.output.stat().st_size} bytes)")


if __name__ == "__main__":
    main()
