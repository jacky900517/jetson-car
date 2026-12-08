"""Real pseudo-terminal integration checks; no hardware port is opened."""
import json
import os
import pty
import select
import subprocess
import sys
import threading
import time
import unittest
from pathlib import Path

SCRIPT = str(Path(__file__).with_name('uart_test.py'))


class UARTTests(unittest.TestCase):
    def exercise(self, mode):
        master, slave = pty.openpty()
        stop = threading.Event()

        def peer():
            buffer = b''
            while not stop.is_set():
                if not select.select([master], [], [], 0.02)[0]:
                    continue
                buffer += os.read(master, 8192)
                while b'\n' in buffer:
                    line, buffer = buffer.split(b'\n', 1)
                    packet = json.loads(line)
                    if mode == 'silent':
                        continue
                    if mode != 'echo':
                        packet['type'] = 'pong'
                    if mode == 'corrupt':
                        packet['payload'] = 'bad'
                    wire = json.dumps(packet).encode() + b'\n'
                    # Deliberate noise and fragmented frames across read timeouts.
                    os.write(master, b'boot noise\n' + wire[:17])
                    time.sleep(0.04)
                    os.write(master, wire[17:])

        worker = threading.Thread(target=peer, daemon=True)
        worker.start()
        try:
            return subprocess.run([sys.executable, SCRIPT, 'test', '--port', os.ttyname(slave),
                                   '--count', '3', '--timeout', '0.3', '--interval', '0'],
                                  capture_output=True, text=True, timeout=5)
        finally:
            stop.set()
            worker.join(timeout=1)
            os.close(master)
            os.close(slave)

    def test_fragmented_success(self):
        result = self.exercise('good')
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn('通過=3', result.stdout)

    def test_corruption(self):
        result = self.exercise('corrupt')
        self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
        self.assertIn('錯誤=3', result.stdout)

    def test_timeout(self):
        result = self.exercise('silent')
        self.assertEqual(result.returncode, 1)
        self.assertIn('逾時=3', result.stdout)

    def test_local_echo_cannot_pass(self):
        result = self.exercise('echo')
        self.assertEqual(result.returncode, 1)
        self.assertIn('通過=0', result.stdout)

    def test_responder(self):
        master, slave = pty.openpty()
        process = subprocess.Popen([sys.executable, SCRIPT, 'respond', '--port', os.ttyname(slave)],
                                   stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        try:
            self.assertTrue(select.select([process.stdout], [], [], 3)[0])
            self.assertIn('已開啟', process.stdout.readline())
            packet = dict(protocol='uart-test-v1', type='ping', session='test', seq=1, payload='00ff')
            wire = json.dumps(packet).encode() + b'\n'
            os.write(master, wire[:10])
            time.sleep(0.05)
            os.write(master, wire[10:])
            received = b''
            deadline = time.monotonic() + 3
            while b'\n' not in received and time.monotonic() < deadline:
                if select.select([master], [], [], 0.1)[0]:
                    received += os.read(master, 8192)
            self.assertEqual(json.loads(received), dict(packet, type='pong'))
        finally:
            process.terminate()
            process.communicate(timeout=3)
            os.close(master)
            os.close(slave)


if __name__ == '__main__':
    unittest.main()
