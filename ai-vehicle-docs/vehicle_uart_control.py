#!/usr/bin/env python3
"""Bounded CMD/STA vehicle test; requires protocol firmware and pyserial."""

import argparse
import secrets
import time

import serial

from uart_test import valid_status


def build_cmd(seq, steer, speed):
    payload = f"CMD,seq {seq},fwa {steer},bwl {speed},bwr {speed}"
    checksum = 0
    for byte in payload.encode("ascii"):
        checksum ^= byte
    return f"<{payload},cs {checksum:02X}>\n".encode("ascii")


class Link:
    def __init__(self, port):
        self.port = port
        self.seq = secrets.randbelow(65536)
        self.pending = bytearray()
        self.rx_bytes = 0

    def send(self, steer, speed):
        seq = self.seq
        self.seq = (seq + 1) % 65536
        packet = build_cmd(seq, steer, speed)
        # Match the documented five-byte chunks and two-ms inter-chunk delay.
        for offset in range(0, len(packet), 5):
            self.port.write(packet[offset:offset + 5])
            if offset + 5 < len(packet):
                time.sleep(0.002)
        print("TX", packet.decode("ascii").strip(), flush=True)
        return seq

    def receive(self):
        chunk = self.port.read(min(max(self.port.in_waiting, 1), 4096))
        self.rx_bytes += len(chunk)
        self.pending.extend(chunk)
        acknowledgements = []
        while b"\n" in self.pending:
            line, _, rest = self.pending.partition(b"\n")
            self.pending = bytearray(rest)
            if valid_status(line):
                try:
                    fields = dict(part.split(" ", 1) for part in line.decode("ascii").strip()[1:-1].split(",")[1:])
                    acknowledgements.append(int(fields["ackseq"]))
                    print("RX", line.decode("ascii").strip(), flush=True)
                except (KeyError, ValueError):
                    print("RX invalid STA fields:", repr(bytes(line)), flush=True)
            else:
                print("RX unverified:", repr(line.decode("utf-8", errors="backslashreplace")), flush=True)
        if len(self.pending) > 4096:
            print("RX without newline:", repr(bytes(self.pending)), flush=True)
            self.pending.clear()
        return acknowledgements

    def stop(self):
        initial_bytes = self.rx_bytes
        sent = set()
        deadline = time.monotonic() + 1.5
        next_send = 0
        while time.monotonic() < deadline:
            if time.monotonic() >= next_send:
                sent.add(self.send(0, 0))
                next_send = time.monotonic() + 0.1
            if sent.intersection(self.receive()):
                print("Stop CMD acknowledged (physical stop is not verified).", flush=True)
                return True
        if self.pending:
            print("RX partial:", repr(bytes(self.pending)), flush=True)
        print(f"Received {self.rx_bytes - initial_bytes} bytes during stop check.", flush=True)
        print("WARNING: stop not acknowledged; use the physical emergency stop.", flush=True)
        return False


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("forward", "left", "right", "stop"))
    parser.add_argument("--port", default="/dev/ttyTHS1")
    parser.add_argument("--baud", type=int, default=460800)
    parser.add_argument("--speed", type=int, default=None, help="0..20; default 10 for forward, 0 for steering")
    parser.add_argument("--angle", type=int, default=10, help="steering magnitude, 1..20")
    parser.add_argument("--seconds", type=float, default=0.5, help="motion duration, greater than 0 and at most 2")
    args = parser.parse_args()
    speed = args.speed if args.speed is not None else (10 if args.action == "forward" else 0)
    if not 0 <= speed <= 20 or not 1 <= args.angle <= 20 or not 0 < args.seconds <= 2:
        parser.error("Require speed 0..20, angle 1..20, seconds >0 and <=2")
    steer = -args.angle if args.action == "left" else args.angle if args.action == "right" else 0
    try:
        print(f"Port: {args.port}; baud: {args.baud}; format: 8N1", flush=True)
        with serial.Serial(args.port, args.baud, timeout=0.01, write_timeout=0.2,
                           xonxoff=False, rtscts=False, dsrdtr=False, exclusive=True) as port:
            link = Link(port)
            port.reset_input_buffer()
            if not link.stop():
                print("Aborted: no valid matching STA; no movement CMD sent.")
                return 1
            if args.action == "stop":
                return 0
            try:
                deadline = time.monotonic() + args.seconds
                next_send = 0
                last_ack = time.monotonic()
                outstanding = set()
                while time.monotonic() < deadline:
                    now = time.monotonic()
                    if now - last_ack > 0.7:
                        raise RuntimeError("STA acknowledgement timeout")
                    if now >= next_send:
                        outstanding.add(link.send(steer, speed))
                        next_send = now + 0.1
                    for ack in link.receive():
                        if ack in outstanding:
                            outstanding.remove(ack)
                            last_ack = time.monotonic()
            finally:
                stopped = link.stop()
            return 0 if stopped else 1
    except KeyboardInterrupt:
        print("Interrupted; stop was attempted. Confirm the vehicle is stopped.")
        return 130
    except (serial.SerialException, OSError, RuntimeError) as exc:
        print(f"ERROR: {exc}. If moving, use the physical emergency stop.")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
