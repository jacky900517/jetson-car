#!/usr/bin/env python3
"""Mac/Linux UART terminal and verified round-trip tester (Python 3.8+)."""
import argparse
import glob
import json
import secrets
import select
import statistics
import sys
import time

import serial
from serial.tools import list_ports


class Lines:
    """Keep partial serial reads until newline; bound noise buffering."""
    def __init__(self, port):
        self.port = port
        self.buffer = bytearray()
        self.discard = False

    def read(self, deadline):
        while time.monotonic() < deadline:
            if b'\n' in self.buffer:
                line, _, rest = self.buffer.partition(b'\n')
                self.buffer = bytearray(rest)
                if self.discard:
                    self.discard = False
                    continue
                return bytes(line)
            if len(self.buffer) > 65536:
                self.buffer.clear()
                self.discard = True
            self.buffer.extend(self.port.read(min(self.port.in_waiting or 1, 4096)))
        return None


def send(port, packet):
    wire = json.dumps(packet, separators=(',', ':')).encode('ascii') + b'\n'
    if port.write(wire) != len(wire):
        raise serial.SerialTimeoutException('Incomplete serial write')


def decode(line):
    try:
        packet = json.loads(line)
        if isinstance(packet, dict) and packet.get('protocol') == 'uart-test-v1':
            return packet
    except (ValueError, UnicodeError):
        pass
    return None


def respond(port):
    reader = Lines(port)
    print('READY：等待測試封包，Ctrl+C 結束。', flush=True)
    total = 0
    while True:
        line = reader.read(time.monotonic() + 0.2)
        if line is None:
            continue
        packet = decode(line)
        if packet and packet.get('type') == 'ping':
            packet['type'] = 'pong'
            send(port, packet)
            total += 1
            print('回覆封包 #{}，累計 {}'.format(packet.get('seq'), total), flush=True)


def run_test(port, count, size, timeout, interval):
    reader = Lines(port)
    session = secrets.token_hex(16)
    latencies = []
    timeouts = corrupt = ignored = 0
    for seq in range(1, count + 1):
        packet = dict(protocol='uart-test-v1', type='ping', session=session,
                      seq=seq, payload=secrets.token_bytes(size).hex())
        expected = dict(packet, type='pong')
        start = time.monotonic()
        send(port, packet)
        deadline = start + timeout
        while True:
            line = reader.read(deadline)
            if line is None:
                timeouts += 1
                print('#{} TIMEOUT'.format(seq), flush=True)
                break
            reply = decode(line)
            if not reply or reply.get('session') != session or reply.get('seq') != seq or reply.get('type') != 'pong':
                ignored += 1
                continue
            if reply != expected:
                corrupt += 1
                print('#{} CORRUPT：回覆內容不一致'.format(seq), flush=True)
            else:
                elapsed = (time.monotonic() - start) * 1000
                latencies.append(elapsed)
                print('#{} PASS {:.2f} ms'.format(seq, elapsed), flush=True)
            break
        if seq < count:
            time.sleep(interval)
    print('結果：送出={} 通過={} 逾時={} 錯誤={} 忽略行數={}'.format(
        count, len(latencies), timeouts, corrupt, ignored))
    if latencies:
        print('RTT ms：min={:.2f} mean={:.2f} max={:.2f}'.format(
            min(latencies), statistics.mean(latencies), max(latencies)))
    return 0 if len(latencies) == count else 1


def terminal(port, newline, hex_rx):
    print('文字收發：輸入後按 Enter 傳送；/quit 或 Ctrl+C 結束。', flush=True)
    endings = {'lf': b'\n', 'crlf': b'\r\n', 'none': b''}
    while True:
        ready, _, _ = select.select([port, sys.stdin], [], [], 0.2)
        if port in ready:
            data = port.read(min(port.in_waiting or 1, 4096))
            if data:
                # repr keeps control codes safe and preserves arbitrary bytes.
                display = data.hex(' ') if hex_rx else repr(data)
                print('[RX] ' + display, flush=True)
        if sys.stdin in ready:
            line = sys.stdin.readline()
            if not line or line.rstrip('\r\n') == '/quit':
                return 0
            data = line.rstrip('\r\n').encode('utf-8') + endings[newline]
            if port.write(data) != len(data):
                raise serial.SerialTimeoutException('Incomplete serial write')
            print('[TX] ' + repr(data), flush=True)


def positive(value):
    number = int(value)
    if number <= 0:
        raise argparse.ArgumentTypeError('必須大於 0')
    return number


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='mode', required=True)
    commands.add_parser('ports', help='列出序列埠')
    for mode in ('terminal', 'respond', 'test'):
        sub = commands.add_parser(mode)
        sub.add_argument('--port', required=True, help='/dev/cu.usbserial-… 或 /dev/ttyTHS1')
        sub.add_argument('--baud', type=positive, default=115200)
        if mode == 'terminal':
            sub.add_argument('--newline', choices=['lf', 'crlf', 'none'], default='lf')
            sub.add_argument('--hex', action='store_true', help='以十六進位顯示接收資料')
        elif mode == 'test':
            sub.add_argument('--count', type=positive, default=100)
            sub.add_argument('--size', type=positive, default=64, help='原始隨機資料 bytes，傳輸時使用 hex 編碼；最大 4096')
            sub.add_argument('--timeout', type=float, default=2.0)
            sub.add_argument('--interval', type=float, default=0.05)
    args = parser.parse_args(argv)
    if args.mode == 'ports':
        ports = {p.device: p.description for p in list_ports.comports()}
        for pattern in ('/dev/cu.*', '/dev/ttyTHS*', '/dev/ttyUSB*', '/dev/ttyACM*'):
            for device in glob.glob(pattern):
                ports.setdefault(device, 'UART')
        for device, description in sorted(ports.items()):
            print('{}\t{}'.format(device, description))
        if not ports:
            print('未找到序列埠。')
        return 0
    if args.mode == 'test':
        import math
        if args.size > 4096 or not math.isfinite(args.timeout) or args.timeout <= 0 or not math.isfinite(args.interval) or args.interval < 0:
            parser.error('size 最大 4096；timeout 必須為有限正數；interval 必須為有限非負數')
        # JSON/hex doubles payload; leave room for the envelope and both directions.
        minimum = (args.size * 2 + 200) * 10 * 2 / args.baud
        if args.timeout < minimum:
            print('提醒：此封包的線上傳輸約需 {:.2f}s，請增加 --timeout。'.format(minimum), file=sys.stderr)
    try:
        with serial.Serial(args.port, args.baud, bytesize=8, parity='N', stopbits=1,
                           timeout=0.02, write_timeout=5, xonxoff=False,
                           rtscts=False, dsrdtr=False, exclusive=True) as port:
            print('已開啟 {}：{} baud / 8N1 / 無流量控制'.format(args.port, args.baud), flush=True)
            if args.mode == 'respond':
                respond(port)
            elif args.mode == 'test':
                return run_test(port, args.count, args.size, args.timeout, args.interval)
            else:
                return terminal(port, args.newline, args.hex)
    except KeyboardInterrupt:
        print('\n已中止。')
        return 130
    except (serial.SerialException, OSError) as error:
        print('UART 錯誤：{}\n請確認埠名、權限、接線，並關閉使用同一埠的程式。'.format(error), file=sys.stderr)
        return 2
    return 0


if __name__ == '__main__':
    sys.exit(main())
