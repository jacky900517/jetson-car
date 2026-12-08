"""PTY integration checks for the Orin/BMduino checker; no hardware is opened."""
import json
import os
import pty
import select
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path


SCRIPT = str(Path(__file__).with_name('orin_bmduino.py'))
STATUS = (b'BM-UART-DIAG-1.1 Serial D0/RX D1/TX uptime_ms=2000 '
          b'rx_bytes=0 lines=0 pong=0 auto=0 last_rx=--\r\n')
STATUS_S5 = (b'BM-UART-DIAG-1.2-S5 Serial5 D3/RX D2/TX rx_pull=none uptime_ms=2000 '
             b'rx_bytes=0 lines=0 pong=0 auto=0 last_rx=--\r\n')


def pong(packet, **changes):
    reply = dict(packet, type='pong')
    reply.update(changes)
    return json.dumps(reply, separators=(',', ':')).encode('ascii') + b'\r\n'


class OrinBMduinoTests(unittest.TestCase):
    def exercise(self, respond, mode='check', count=2, status=STATUS):
        """Emulate status and packet responses through an actual OS serial PTY."""
        master, slave = pty.openpty()
        stop = threading.Event()
        failures = []
        requests = []

        def write(data):
            while data:
                written = os.write(master, data)
                data = data[written:]

        def peer():
            buffer = b''
            try:
                while not stop.is_set():
                    if not select.select([master], [], [], 0.01)[0]:
                        continue
                    buffer += os.read(master, 8192)
                    while b'\n' in buffer:
                        line, buffer = buffer.split(b'\n', 1)
                        if not line:
                            continue
                        if line == b'/status':
                            write(status)
                            continue
                        packet = json.loads(line)
                        requests.append(packet)
                        respond(packet, write)
            except Exception as error:
                if not stop.is_set():
                    failures.append(error)

        worker = threading.Thread(target=peer, daemon=True)
        worker.start()
        try:
            with tempfile.TemporaryDirectory() as directory:
                log = Path(directory) / 'results.jsonl'
                result = subprocess.run(
                    [sys.executable, SCRIPT, mode, '--port', os.ttyname(slave),
                     '--count', str(count), '--timeout', '0.2', '--interval', '0',
                     '--size', '1', '--log', str(log)],
                    capture_output=True, text=True, timeout=5)
                records = [json.loads(line) for line in log.read_text().splitlines()]
        finally:
            stop.set()
            worker.join(timeout=1)
            os.close(master)
            os.close(slave)
        self.assertFalse(worker.is_alive(), 'PTY emulator did not stop')
        self.assertEqual(failures, [], repr(failures))
        self.assertEqual(len(requests), count, result.stdout + result.stderr)
        self.assertEqual(len(records), count, result.stdout + result.stderr)
        return result, records, requests

    def test_serial5_version_does_not_replace_fresh_packet_validation(self):
        for reply_with_pong in (False, True):
            with self.subTest(reply_with_pong=reply_with_pong):
                def respond(packet, write):
                    write(STATUS_S5)
                    if reply_with_pong:
                        write(pong(packet))

                result, records, _ = self.exercise(respond, count=1, status=STATUS_S5)
                self.assertIn('BOARD BM-UART-DIAG-1.2-S5', result.stdout)
                self.assertEqual(records[0]['firmware'], 'BM-UART-DIAG-1.2-S5')
                self.assertEqual(records[0]['state'], 'ONLINE' if reply_with_pong else 'TIMEOUT')
                self.assertEqual(result.returncode, 0 if reply_with_pong else 1)

    def test_fragmented_fresh_replies_and_jsonl(self):
        def respond(packet, write):
            # A status message and plain PONG never substitute for the JSON reply.
            write(STATUS + b'PONG BM53A367A\r\n')
            wire = pong(packet)
            write(wire[:17])
            time.sleep(0.03)  # Split the JSON across multiple serial read timeouts.
            write(wire[17:])

        result, records, requests = self.exercise(respond)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn('通過=2', result.stdout)
        self.assertEqual([p['seq'] for p in requests], [1, 2])
        self.assertEqual(requests[0]['session'], requests[1]['session'])
        self.assertRegex(requests[0]['session'], r'^[0-9a-f]{32}$')
        for i, record in enumerate(records, start=1):
            self.assertEqual(record['attempt'], i)
            self.assertEqual(record['state'], 'ONLINE')
            self.assertEqual(record['passed'], i)
            self.assertEqual(record['failure_streak'], 0)
            self.assertEqual(record['firmware'], 'BM-UART-DIAG-1.1')
            self.assertGreater(record['rtt_ms'], 0)
            self.assertLess(record['rtt_ms'], 200)
            self.assertEqual(record['last_success_age_s'], 0)
            self.assertGreaterEqual(record['ignored'], 2)
            self.assertEqual(record['detail'], '')
            self.assertRegex(record['time'], r'^\d{4}-\d{2}-\d{2}T')

    def test_plain_pong_and_heartbeat_do_not_prove_round_trip(self):
        result, records, _ = self.exercise(
            lambda packet, write: write(b'PONG BM53A367A\r\n' + STATUS))
        self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
        self.assertEqual([r['state'] for r in records], ['TIMEOUT', 'TIMEOUT'])
        self.assertEqual([r['passed'] for r in records], [0, 0])
        self.assertTrue(all(r['last_success_age_s'] is None for r in records))
        self.assertTrue(all(r['ignored'] >= 2 for r in records))

    def test_loopback_echo_does_not_prove_round_trip(self):
        result, records, _ = self.exercise(
            lambda packet, write: write(json.dumps(packet).encode() + b'\n'))
        self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
        self.assertEqual([r['state'] for r in records], ['TIMEOUT', 'TIMEOUT'])
        self.assertEqual([r['failure_streak'] for r in records], [1, 2])

    def test_wrong_session_and_stale_sequence_do_not_pass(self):
        def respond(packet, write):
            wrong_session = ('0' if packet['session'][0] != '0' else '1') + packet['session'][1:]
            write(pong(packet, session=wrong_session))
            write(pong(packet, seq=packet['seq'] - 1))

        result, records, _ = self.exercise(respond)
        self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
        self.assertEqual([r['state'] for r in records], ['TIMEOUT', 'TIMEOUT'])
        self.assertTrue(all(r['ignored'] >= 2 for r in records))
        self.assertNotIn('[ONLINE]', result.stdout)

    def test_matching_reply_with_changed_payload_is_corrupt(self):
        def respond(packet, write):
            # Keep valid hex, but ensure the reply differs from the actual request.
            payload = '00' if packet['payload'] != '00' else 'ff'
            write(pong(packet, payload=payload))

        result, records, _ = self.exercise(respond)
        self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
        self.assertEqual([r['state'] for r in records], ['CORRUPT', 'CORRUPT'])
        self.assertTrue(all(r['rtt_ms'] is None for r in records))
        self.assertIn('內容錯誤=2', result.stdout)

    def test_monitor_timeout_then_fresh_reply_recovers(self):
        delayed = []

        def respond(packet, write):
            if packet['seq'] == 1:
                delayed.append(pong(packet))
                return
            if packet['seq'] == 2:
                # Old reply arriving now must not satisfy the second probe.
                write(delayed[0])
            write(pong(packet))

        result, records, _ = self.exercise(respond, mode='monitor', count=3)
        self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
        self.assertEqual([r['state'] for r in records], ['TIMEOUT', 'ONLINE', 'ONLINE'])
        self.assertEqual([r['failure_streak'] for r in records], [1, 0, 0])
        self.assertEqual([r['passed'] for r in records], [0, 1, 2])
        self.assertIsNone(records[0]['last_success_age_s'])
        self.assertGreaterEqual(records[1]['ignored'], 1)
        self.assertIn('[ONLINE RECOVERED] #2', result.stdout)
        self.assertIn('送出嘗試=3 通過=2 逾時=1', result.stdout)

    def test_monitor_lost_link_preserves_last_success_age(self):
        def respond(packet, write):
            if packet['seq'] != 2:
                write(pong(packet))

        result, records, _ = self.exercise(respond, mode='monitor', count=3)
        self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
        self.assertEqual([r['state'] for r in records], ['ONLINE', 'TIMEOUT', 'ONLINE'])
        self.assertGreaterEqual(records[1]['last_success_age_s'], 0.19)
        self.assertEqual(records[2]['last_success_age_s'], 0)
        self.assertIn('[ONLINE RECOVERED] #3', result.stdout)

    def test_monitor_reopens_replacement_device_with_fresh_session(self):
        first_master, first_slave = pty.openpty()
        next_master, next_slave = pty.openpty()
        stop = threading.Event()
        failures = []
        requests = [[], []]
        closed = set()
        workers = []
        try:
            with tempfile.TemporaryDirectory() as directory:
                device = Path(directory) / 'uart-device'
                replacement = Path(directory) / 'replacement-device'
                log = Path(directory) / 'results.jsonl'
                device.symlink_to(os.ttyname(first_slave))

                def peer(master, index):
                    buffer = b''
                    try:
                        while not stop.is_set():
                            if not select.select([master], [], [], 0.01)[0]:
                                continue
                            buffer += os.read(master, 8192)
                            while b'\n' in buffer:
                                line, buffer = buffer.split(b'\n', 1)
                                if not line:
                                    continue
                                if line == b'/status':
                                    os.write(master, STATUS)
                                    continue
                                packet = json.loads(line)
                                requests[index].append(packet)
                                if index == 0 and packet['seq'] == 2:
                                    # Atomically replace the path before dropping the
                                    # old device: the next open cannot race the swap.
                                    replacement.symlink_to(os.ttyname(next_slave))
                                    os.replace(replacement, device)
                                    os.close(master)
                                    closed.add(master)
                                    return
                                os.write(master, pong(packet))
                    except Exception as error:
                        if not stop.is_set():
                            failures.append(error)

                for index, master in enumerate((first_master, next_master)):
                    worker = threading.Thread(target=peer, args=(master, index), daemon=True)
                    workers.append(worker)
                    worker.start()
                result = subprocess.run(
                    [sys.executable, SCRIPT, 'monitor', '--port', str(device),
                     '--count', '3', '--timeout', '0.2', '--interval', '0',
                     '--size', '1', '--log', str(log)],
                    capture_output=True, text=True, timeout=5)
                records = [json.loads(line) for line in log.read_text().splitlines()]
        finally:
            stop.set()
            for worker in workers:
                worker.join(timeout=1)
            for descriptor in (first_master, first_slave, next_master, next_slave):
                if descriptor not in closed:
                    os.close(descriptor)

        self.assertTrue(all(not worker.is_alive() for worker in workers))
        self.assertEqual(failures, [], repr(failures))
        self.assertEqual(result.returncode, 2, result.stdout + result.stderr)
        self.assertEqual([r['state'] for r in records], ['ONLINE', 'IO_ERROR', 'ONLINE'])
        self.assertEqual([r['failure_streak'] for r in records], [0, 1, 0])
        self.assertTrue(records[1]['detail'])
        self.assertEqual(records[2]['firmware'], 'BM-UART-DIAG-1.1')
        self.assertEqual([p['seq'] for p in requests[0]], [1, 2])
        self.assertEqual([p['seq'] for p in requests[1]], [1])
        self.assertNotEqual(requests[0][0]['session'], requests[1][0]['session'])
        self.assertIn('[ONLINE RECOVERED] #3', result.stdout)
        self.assertIn('I/O錯誤=1', result.stdout)


if __name__ == '__main__':
    unittest.main()
