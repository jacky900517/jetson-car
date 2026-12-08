#!/usr/bin/env python3
"""Physical Orin UART loopback ONLY: disconnect BMduino TX/RX, short pin 8 to 10."""
import argparse
import json
import secrets
import sys
import time

import serial


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='/dev/ttyTHS1')
    parser.add_argument('--bauds', nargs='+', type=int, default=[9600, 38400, 115200])
    parser.add_argument('--log', help='Write JSON results to this file')
    args = parser.parse_args()
    if any(rate < 1200 or rate > 1000000 for rate in args.bauds):
        parser.error('baud must be between 1200 and 1000000')
    results = []
    print('排針自我回送測試：BMduino 訊號線應已拔開，Orin Pin 8 與 Pin 10 短接。', flush=True)
    try:
        with serial.Serial(args.port, 115200, timeout=0.02, write_timeout=1,
                           bytesize=8, parity='N', stopbits=1, exclusive=True,
                           xonxoff=False, rtscts=False, dsrdtr=False) as port:
            try:
                for baud in args.bauds:
                    port.baudrate = baud
                    time.sleep(0.1)
                    patterns = [b'\x55' * 8, b'\xaa' * 8,
                                b'UART-' + secrets.token_hex(8).encode() + b'\n']
                    for pattern in patterns:
                        port.reset_input_buffer()
                        if port.write(pattern) != len(pattern):
                            raise serial.SerialTimeoutException('Incomplete write')
                        received = bytearray()
                        # Includes wire time even at the lowest permitted baud.
                        end = time.monotonic() + max(0.4, len(pattern) * 10 / baud + 0.2)
                        while time.monotonic() < end:
                            received.extend(port.read(min(port.in_waiting or 1, 4096)))
                            if len(received) > 65536:
                                break
                        passed = bytes(received) == pattern
                        entry = dict(baud=baud, passed=passed, tx_hex=pattern.hex(),
                                     rx_hex=received.hex(), tx_bytes=len(pattern), rx_bytes=len(received))
                        results.append(entry)
                        print('{} baud {} TX={} RX={}'.format(
                            baud, 'PASS' if passed else 'FAIL', pattern.hex(' '),
                            received[:80].hex(' ') or '(none)'), flush=True)
            finally:
                port.baudrate = 115200
    except (serial.SerialException, OSError) as error:
        print('UART error: {}'.format(error), file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        print('\nStopped.')
        return 130
    if args.log:
        with open(args.log, 'w', encoding='utf-8') as output:
            json.dump(results, output, indent=2)
    passed = sum(result['passed'] for result in results)
    print('LOOPBACK: {}/{} PASS; port released, baud restored to 115200.'.format(passed, len(results)))
    return 0 if passed == len(results) else 1


if __name__ == '__main__':
    sys.exit(main())
