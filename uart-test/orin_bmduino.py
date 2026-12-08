#!/usr/bin/env python3
"""Orin ↔ BMduino UART check/monitor; BM-UART-DIAG-1.1 and Serial5 diagnostics."""
import argparse
from dataclasses import dataclass
from datetime import datetime
import json
import math
import re
import secrets
import sys
import time

import serial

from uart_test import Lines, decode, send, terminal


def say(message):
    print('{} {}'.format(datetime.now().astimezone().isoformat(timespec='seconds'), message), flush=True)


@dataclass
class Totals:
    attempts: int = 0
    passed: int = 0
    timeouts: int = 0
    corrupt: int = 0
    io_errors: int = 0
    ignored: int = 0
    streak: int = 0
    rtt_sum: float = 0.0
    rtt_min: float = float('inf')
    rtt_max: float = 0.0

    def add(self, state, rtt, ignored):
        self.attempts += 1
        self.ignored += ignored
        if state == 'ONLINE':
            self.passed += 1
            self.streak = 0
            self.rtt_sum += rtt
            self.rtt_min = min(self.rtt_min, rtt)
            self.rtt_max = max(self.rtt_max, rtt)
        else:
            self.streak += 1
            if state == 'TIMEOUT':
                self.timeouts += 1
            elif state == 'CORRUPT':
                self.corrupt += 1
            else:
                self.io_errors += 1

    def summary(self):
        say('SUMMARY 送出嘗試={} 通過={} 逾時={} 內容錯誤={} I/O錯誤={} 忽略行數={}'.format(
            self.attempts, self.passed, self.timeouts, self.corrupt, self.io_errors, self.ignored))
        if self.passed:
            say('RTT ms min={:.2f} mean={:.2f} max={:.2f}'.format(
                self.rtt_min, self.rtt_sum / self.passed, self.rtt_max))


class Link:
    def __init__(self, port):
        self.port = port
        self.reader = Lines(port)
        self.session = secrets.token_hex(16)
        self.seq = 0
        self.version = None

    def identify_line(self, line):
        # Status is informational; ONLY a fresh matching JSON pong proves a round trip.
        match = re.match(
            rb'^(BM-UART-DIAG-[0-9.]+(?:-S5)?) '
            rb'(?:Serial D0/RX D1/TX |Serial5 D3/RX D2/TX rx_pull=none )uptime_ms=',
            line)
        if match:
            self.version = match.group(1).decode('ascii')
            return True
        return False

    def identify(self, timeout):
        wire = b'\n/status\n'
        if self.port.write(wire) != len(wire):
            raise serial.SerialTimeoutException('Incomplete status request')
        deadline = time.monotonic() + timeout
        while True:
            line = self.reader.read(deadline)
            if line is None:
                return None
            if self.identify_line(line):
                return self.version

    def probe(self, size, timeout):
        self.seq += 1
        packet = dict(protocol='uart-test-v1', type='ping', session=self.session,
                      seq=self.seq, payload=secrets.token_bytes(size).hex())
        expected = dict(packet, type='pong')
        # Terminate any incomplete frame remaining on the board after a lost byte.
        if self.port.write(b'\n') != 1:
            raise serial.SerialTimeoutException('Incomplete separator write')
        start = time.monotonic()
        send(self.port, packet)
        deadline = start + timeout
        ignored = 0
        while True:
            line = self.reader.read(deadline)
            if line is None:
                return 'TIMEOUT', None, ignored
            self.identify_line(line)
            reply = decode(line)
            if (not reply or reply.get('session') != self.session or
                    reply.get('seq') != self.seq or reply.get('type') != 'pong'):
                ignored += 1
                continue
            if reply != expected:
                return 'CORRUPT', None, ignored
            return 'ONLINE', (time.monotonic() - start) * 1000, ignored


def positive_int(value):
    result = int(value)
    if result < 1:
        raise argparse.ArgumentTypeError('必須為正整數')
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', nargs='?', choices=['check', 'monitor', 'terminal'], default='check')
    parser.add_argument('--port', default='/dev/ttyTHS1')
    parser.add_argument('--baud', type=positive_int, default=115200)
    parser.add_argument('--count', type=int, help='check 預設 100；monitor 預設 0（持續到 Ctrl+C）')
    parser.add_argument('--size', type=positive_int, default=64, help='隨機 payload bytes，最多 256')
    parser.add_argument('--timeout', type=float, default=1.0, help='每次封包往返期限（秒）')
    parser.add_argument('--interval', type=float, help='每次完成後間隔（秒）；check=0.05、monitor=1')
    parser.add_argument('--log', help='選用：附加寫入 JSONL 測試結果')
    args = parser.parse_args(argv)
    count = args.count if args.count is not None else (0 if args.mode == 'monitor' else 100)
    interval = args.interval if args.interval is not None else (1.0 if args.mode == 'monitor' else 0.05)
    if (count < 0 or (args.mode == 'check' and count == 0) or args.size > 256 or
            not math.isfinite(args.timeout) or args.timeout <= 0 or
            not math.isfinite(interval) or interval < 0):
        parser.error('count 必須非負（check 至少 1）；size 1..256；timeout 有限且 >0；interval 有限且 >=0')
    minimum = (args.size * 2 + 200) * 20 / args.baud
    if args.mode != 'terminal' and args.timeout < minimum:
        parser.error('此 baud/size 的往返至少預留約 {:.2f}s，請增加 --timeout'.format(minimum))

    totals = Totals()
    port = link = log = None
    last_success = None
    try:
        if args.log:
            log = open(args.log, 'a', encoding='utf-8')
        say('Orin ↔ BMduino | {} | {} baud / 8N1 | {}'.format(args.port, args.baud, args.mode))
        while count == 0 or totals.attempts < count:
            state, rtt, ignored, detail = 'IO_ERROR', None, 0, ''
            try:
                if port is None:
                    port = serial.Serial(args.port, args.baud, timeout=min(0.02, args.timeout),
                                         write_timeout=args.timeout, bytesize=8, parity='N', stopbits=1,
                                         xonxoff=False, rtscts=False, dsrdtr=False, exclusive=True)
                    if args.mode == 'terminal':
                        return terminal(port, 'lf', False)
                    link = Link(port)
                    version = link.identify(args.timeout)
                    say('BOARD {}'.format(version or '未讀到版本；繼續以隨機封包驗證往返'))
                state, rtt, ignored = link.probe(args.size, args.timeout)
            except (serial.SerialException, OSError) as error:
                detail = str(error)
                if port is not None:
                    port.close()
                    port = None
                if args.mode == 'terminal':
                    say('IO_ERROR ' + detail)
                    return 2
            previous_streak = totals.streak
            totals.add(state, rtt, ignored)
            if state == 'ONLINE':
                last_success = time.monotonic()
            age = None if last_success is None else round(time.monotonic() - last_success, 2)
            record = dict(time=datetime.now().astimezone().isoformat(timespec='seconds'),
                          attempt=totals.attempts, state=state, rtt_ms=rtt,
                          passed=totals.passed, failure_streak=totals.streak,
                          last_success_age_s=age, ignored=ignored,
                          firmware=link.version if link else None, detail=detail)
            display = state + (' RECOVERED' if state == 'ONLINE' and previous_streak else '')
            say('[{}] #{} pass={}/{}{} 連續失敗={}{}'.format(
                display, totals.attempts, totals.passed, totals.attempts,
                ' RTT={:.2f}ms'.format(rtt) if rtt is not None else '', totals.streak,
                ' ' + detail if detail else ''))
            if log:
                log.write(json.dumps(record, ensure_ascii=False) + '\n')
                log.flush()
            if state == 'IO_ERROR' and args.mode == 'check':
                break
            if count and totals.attempts >= count:
                break
            time.sleep(interval)
    except KeyboardInterrupt:
        say('已停止。')
        return 130
    except OSError as error:
        say('檔案或 I/O 錯誤：{}'.format(error))
        return 2
    finally:
        if port is not None:
            port.close()
        if log:
            log.close()
        if args.mode != 'terminal':
            totals.summary()
    if totals.io_errors:
        return 2
    return 0 if totals.attempts > 0 and totals.passed == totals.attempts else 1


if __name__ == '__main__':
    sys.exit(main())
