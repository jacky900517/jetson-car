"""HTTP interlocks: static test images and unauthenticated browser origins."""
from http.server import ThreadingHTTPServer
import json
import threading
import unittest
import urllib.error
import urllib.request

from server import Handler, Preview
from vehicle import Vehicle


class HTTPInterlocks(unittest.TestCase):
    def setUp(self):
        preview = Preview({'image': 'test-image-only'})
        self.opens = []
        def open_serial(*args, **kwargs):
            self.opens.append(args)
            raise AssertionError('Image mode opened physical serial')
        self.http = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        self.http.preview = preview
        self.http.vehicle = Vehicle(preview.snapshot, serial_factory=open_serial)
        self.http.closing = threading.Event()
        self.thread = threading.Thread(target=self.http.serve_forever, daemon=True)
        self.thread.start()
        self.base = f'http://127.0.0.1:{self.http.server_port}'
        self.addCleanup(self.close)

    def close(self):
        self.http.shutdown()
        self.http.server_close()
        self.thread.join(2)

    def post(self, path, body, origin=None):
        headers = {'Content-Type': 'application/json'}
        if origin: headers['Origin'] = origin
        request = urllib.request.Request(self.base+path, data=json.dumps(body).encode(), headers=headers)
        try:
            with urllib.request.urlopen(request, timeout=3) as r:
                return r.status, json.load(r)
        except urllib.error.HTTPError as r:
            return r.code, json.load(r)

    def test_image_mode_never_connects_or_drives(self):
        self.assertEqual(self.post('/api/drive/connect', {})[0], 400)
        self.assertEqual(self.post('/api/drive/start', {'owner': '0123456789abcdef'})[0], 400)
        self.assertEqual(self.opens, [])
        self.assertFalse(self.http.vehicle.active)

    def test_cross_origin_and_bad_body(self):
        self.assertEqual(self.post('/api/drive/connect', {}, 'http://unrelated.example')[0], 403)
        self.assertEqual(self.post('/api/drive/start', [1, 2])[0], 400)
        self.assertEqual(self.opens, [])

    def test_stop_any_tab_and_active_settings_interlock(self):
        self.http.vehicle.active = True
        self.assertEqual(self.post('/api/settings', {'white_min': 220})[0], 400)
        self.assertEqual(self.post('/api/drive/settings', {'pwm': 80})[0], 400)
        code, body = self.post('/api/drive/stop', {})
        self.assertEqual(code, 200)
        self.assertFalse(body['drive']['active'])
        self.assertEqual(body['drive']['commanded']['pwm'], 0)


if __name__ == '__main__':
    unittest.main()
