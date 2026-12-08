#!/usr/bin/env python3
"""Send a single '?' status query to BMduino; never send movement commands."""

import argparse
import codecs
import time

import serial


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyTHS1")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--seconds", type=float, default=5)
    args = parser.parse_args()
    if not 0 < args.seconds <= 60:
        parser.error("--seconds must be greater than 0 and at most 60")
    try:
        with serial.Serial(
            args.port, args.baud, bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE,
            timeout=0.1, write_timeout=1, xonxoff=False,
            rtscts=False, dsrdtr=False, exclusive=True,
        ) as port:
            port.reset_input_buffer()
            port.write(b"?")
            print(f"TX: '?' (0x3F), {args.port}, {args.baud} baud, 8N1", flush=True)
            print("RX:", flush=True)
            decoder = codecs.getincrementaldecoder("utf-8")(errors="backslashreplace")
            received = 0
            deadline = time.monotonic() + args.seconds
            while time.monotonic() < deadline:
                data = port.read(min(max(port.in_waiting, 1), 4096))
                received += len(data)
                print(decoder.decode(data), end="", flush=True)
            print(decoder.decode(b"", final=True), end="", flush=True)
            print(f"\nReceived {received} bytes.")
            if received:
                print("Check for the status report. Unrelated logs alone do not prove the query was handled.")
                return 0
            print("No reply. Check RX wiring and whether firmware calls handleSerial() in its current state.")
            return 1
    except (serial.SerialException, OSError) as exc:
        print(f"ERROR: {exc}")
        return 2
    except KeyboardInterrupt:
        print("\nStopped.")
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
