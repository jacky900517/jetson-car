#!/usr/bin/env python3
"""UART loopback or passive BMduino status test. Requires pyserial."""

import argparse
import secrets
import sys
import time

import serial


def valid_status(line):
    try:
        text = line.decode("ascii").strip()
        if not (text.startswith("<STA,") and text.endswith(">")):
            return False
        payload, checksum = text[1:-1].rsplit(",cs ", 1)
        if len(checksum) != 2 or any(c not in "0123456789abcdefABCDEF" for c in checksum):
            return False
        value = 0
        for byte in payload.encode("ascii"):
            value ^= byte
        return value == int(checksum, 16)
    except (UnicodeDecodeError, ValueError):
        return False


def loopback(port, seconds):
    port.reset_input_buffer()
    payload = ("JETSON_UART_TEST_" + secrets.token_hex(16) + "\n").encode("ascii")
    port.write(payload)
    received = bytearray()
    deadline = time.monotonic() + seconds
    while len(received) < len(payload) and time.monotonic() < deadline:
        received.extend(port.read(len(payload) - len(received)))
    print("TX:", repr(payload))
    print("RX:", repr(bytes(received)))
    if received == payload:
        print("PASS: Jetson TX -> RX loopback succeeded.")
        return 0
    print("FAIL: no exact echo. Check port, pinmux, wiring, and other serial users.")
    return 1


def listen(port, seconds):
    print("Listening only; no commands will be transmitted.", flush=True)
    deadline = time.monotonic() + seconds
    pending = bytearray()
    total = 0
    statuses = 0
    while time.monotonic() < deadline:
        chunk = port.read(min(max(port.in_waiting, 1), 4096))
        if not chunk:
            continue
        total += len(chunk)
        pending.extend(chunk)
        while b"\n" in pending:
            line, _, remainder = pending.partition(b"\n")
            pending = bytearray(remainder)
            good = valid_status(line)
            statuses += int(good)
            print("STA checksum OK:" if good else "RX (unverified):", repr(bytes(line)), flush=True)
        if len(pending) > 4096:
            print("RX without newline (unverified):", repr(bytes(pending)), flush=True)
            pending.clear()
    if pending:
        print("RX partial (unverified):", repr(bytes(pending)))
    print(f"Received {total} bytes; {statuses} valid STA packets.")
    if statuses:
        print("PASS: BMduino -> Jetson status reception works. Reverse direction not tested.")
        return 0
    if total:
        print("INCONCLUSIVE: bytes received, but no valid STA. Check baud and firmware protocol.")
    else:
        print("INCONCLUSIVE: no data. The peer may be silent; check its firmware and wiring.")
    return 1


def positive_seconds(value):
    value = float(value)
    if not 0 < value <= 3600:
        raise argparse.ArgumentTypeError("seconds must be greater than 0 and at most 3600")
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("loopback", "listen"))
    parser.add_argument("--port", default="/dev/ttyTHS1")
    parser.add_argument("--baud", type=int, default=460800)
    parser.add_argument("--seconds", type=positive_seconds, default=10)
    args = parser.parse_args()
    if args.mode == "loopback":
        print("Loopback requires external devices disconnected and physical pins 8 and 10 joined.", flush=True)
    try:
        with serial.Serial(
            args.port, args.baud, bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE,
            timeout=0.1, write_timeout=1, xonxoff=False,
            rtscts=False, dsrdtr=False, exclusive=True,
        ) as port:
            return loopback(port, args.seconds) if args.mode == "loopback" else listen(port, args.seconds)
    except (serial.SerialException, OSError, ValueError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        print("Check port permissions and stop other programs using this UART.", file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        print("\nStopped.")
        return 130


if __name__ == "__main__":
    sys.exit(main())
