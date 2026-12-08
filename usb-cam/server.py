#!/usr/bin/env python3
"""LAN USB camera recorder: timestamped MJPEG capture, then H.264 MP4."""
import argparse
import fcntl
import json
import os
import re
import shutil
import signal
import subprocess
import struct
import threading
import time
import uuid
import cv2
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit

ROOT = Path(__file__).resolve().parent
RECORDINGS = ROOT / 'recordings'
RUNTIME = ROOT / '.runtime/usr'
ENV = dict(os.environ, LD_LIBRARY_PATH=str(RUNTIME / 'lib/aarch64-linux-gnu'))
FFMPEG = str(RUNTIME / 'bin/ffmpeg') if (RUNTIME / 'bin/ffmpeg').exists() else 'ffmpeg'
FFPROBE = str(RUNTIME / 'bin/ffprobe') if (RUNTIME / 'bin/ffprobe').exists() else 'ffprobe'


def autofocus(device, enabled):
    fd = os.open(device, os.O_RDWR)
    try:
        data = bytearray(struct.pack('Ii', 0x009A090C, int(enabled)))
        fcntl.ioctl(fd, 0xC008561C, data)
        fcntl.ioctl(fd, 0xC008561B, data)
        if struct.unpack('Ii', data)[1] != int(enabled):
            raise RuntimeError('攝影機未接受自動對焦設定。')
    finally:
        os.close(fd)


def lock_focus(device, position):
    """Disable continuous autofocus and verify the fixed lens position via V4L2."""
    fd = os.open(device, os.O_RDWR)
    try:
        for control, value in ((0x009A090C, 0), (0x009A090A, position)):
            fcntl.ioctl(fd, 0xC008561C, bytearray(struct.pack('Ii', control, value)))
        for control, expected in ((0x009A090C, 0), (0x009A090A, position)):
            data = bytearray(struct.pack('Ii', control, 0))
            fcntl.ioctl(fd, 0xC008561B, data)
            if struct.unpack('Ii', data)[1] != expected:
                raise RuntimeError('攝影機未接受固定對焦設定。')
    except OSError as exc:
        raise RuntimeError('無法固定攝影機對焦，請確認裝置支援手動對焦。') from exc
    finally:
        os.close(fd)


class Recorder:
    def __init__(self, args):
        self.args = args
        self.lock = threading.RLock()
        self.state = 'idle'
        self.error = None
        self.started = 0
        self.process = None
        self.latest = None
        self.stop_requested = False
        self.focus_mode = 'manual' if args.focus is not None else 'auto'
        self.focus_position = args.focus
        self.focus_preview = None
        if args.focus is None and (ROOT / 'focus-settings.json').exists():
            saved = json.loads((ROOT / 'focus-settings.json').read_text())
            self.focus_mode = saved['mode']
            self.focus_position = saved.get('position')
            self.focus_preview = saved.get('preview')
        RECORDINGS.mkdir(exist_ok=True)

    def status(self):
        with self.lock:
            return dict(state=self.state, error=self.error, latest=self.latest,
                        elapsed=round(time.monotonic()-self.started, 1) if self.state in ('recording', 'stopping') else 0,
                        width=self.args.width, height=self.args.height, fps=self.args.fps,
                        focus_mode=self.focus_mode, focus_preview=self.focus_preview,
                        focus_position=self.focus_position,
                        max_seconds=600)

    def save_focus(self):
        temporary = ROOT / 'focus-settings.tmp'
        temporary.write_text(json.dumps(dict(mode=self.focus_mode,
            position=self.focus_position, preview=self.focus_preview)))
        temporary.replace(ROOT / 'focus-settings.json')

    def focus(self, calibrate):
        with self.lock:
            if self.state != 'idle':
                raise ValueError('請先停止錄影，並等待影片處理完成。')
            self.error = None
            if not calibrate:
                autofocus(self.args.device, True)
                self.focus_mode = 'auto'
                self.focus_position = None
                self.focus_preview = None
                self.save_focus()
                return self.status()
            self.state = 'focusing'
            threading.Thread(target=self.calibrate_focus, daemon=True).start()
            return self.status()

    def calibrate_focus(self):
        cap = None
        try:
            cap = cv2.VideoCapture(self.args.device, cv2.CAP_V4L2)
            if not cap.isOpened():
                raise RuntimeError('無法開啟攝影機進行對焦。')
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.args.width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.args.height)
            cap.set(cv2.CAP_PROP_FPS, self.args.fps)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            # Search actual lens positions; do not trust stale autofocus readback.
            def sample(position):
                lock_focus(self.args.device, position)
                for _ in range(4):
                    ok, frame = cap.read()
                    if not ok:
                        raise RuntimeError('對焦時無法讀取影像。')
                gray = cv2.cvtColor(cv2.resize(frame, (960, 540)), cv2.COLOR_BGR2GRAY)
                return cv2.Laplacian(gray, cv2.CV_64F).var()

            best_score, best_position = -1, 0
            for position in range(0, 1024, 64):
                score = sample(position)
                if score > best_score:
                    best_score, best_position = score, position
            coarse = best_position
            for position in range(max(0, coarse-48), min(1023, coarse+64)+1, 16):
                score = sample(position)
                if score > best_score:
                    best_score, best_position = score, position
            lock_focus(self.args.device, best_position)
            for _ in range(4):
                ok, frame = cap.read()
                if not ok:
                    raise RuntimeError('無法取得鎖定後的確認照片。')
            ok, jpeg = cv2.imencode('.jpg', frame)
            if not ok:
                raise RuntimeError('無法建立確認照片。')
            (ROOT / 'focus-preview.jpg').write_bytes(jpeg.tobytes())
            with self.lock:
                self.focus_mode = 'locked'
                self.focus_position = best_position
                self.focus_preview = str(time.time_ns())
                self.save_focus()
        except Exception as exc:
            with self.lock:
                self.error = str(exc)
                self.focus_mode = 'auto'
                self.focus_preview = None
            try:
                autofocus(self.args.device, True)
            except OSError:
                pass
        finally:
            if cap is not None:
                cap.release()
            with self.lock:
                self.state = 'idle'

    def start(self):
        with self.lock:
            if self.state != 'idle':
                raise ValueError('已有錄影或影片處理作業進行中。')
            if shutil.disk_usage(RECORDINGS).free < 2 * 1024**3:
                raise ValueError('磁碟剩餘空間不足 2 GB，請先釋放空間。')
            if self.focus_mode in ('manual', 'locked'):
                lock_focus(self.args.device, self.focus_position)
            else:
                autofocus(self.args.device, self.focus_mode == 'auto')
            name = datetime.now().astimezone().strftime('%Y%m%d-%H%M%S') + '-' + uuid.uuid4().hex[:6]
            raw = RECORDINGS / (name + '.mkv')
            log = open(RECORDINGS / (name + '.log'), 'wb')
            command = [FFMPEG, '-hide_banner', '-loglevel', 'warning', '-nostdin',
                       '-f', 'v4l2', '-input_format', 'mjpeg', '-video_size',
                       f'{self.args.width}x{self.args.height}', '-framerate', str(self.args.fps),
                       '-i', self.args.device, '-an', '-c:v', 'copy', '-t', '600', '-y', str(raw)]
            try:
                self.process = subprocess.Popen(command, env=ENV, stdin=subprocess.DEVNULL,
                                                stdout=subprocess.DEVNULL, stderr=log)
            except Exception:
                log.close()
                raise
            self.started = time.monotonic()
            self.state, self.error, self.stop_requested = 'recording', None, False
            threading.Thread(target=self.finish, args=(name, raw, log, self.process), daemon=True).start()
            return self.status()

    def stop(self):
        with self.lock:
            if self.state == 'recording':
                self.stop_requested = True
                self.state = 'stopping'
                if self.process.poll() is None:
                    self.process.send_signal(signal.SIGINT)
            return self.status()

    def finish(self, name, raw, log, process):
        try:
            while process.poll() is None:
                time.sleep(.5)
                if (shutil.disk_usage(RECORDINGS).free < 1024**3 or
                        time.monotonic() - self.started >= 600):
                    self.stop()
                with self.lock:
                    stopping = self.state == 'stopping'
                if stopping:
                    try:
                        process.wait(timeout=15)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        raise RuntimeError('攝影機未回應停止指令，原始資料已保留。')
            log.close()
            if process.returncode not in (0, 255):
                raise RuntimeError('錄影失敗，請確認攝影機連接且未被其他程式占用。')
            if not raw.exists() or raw.stat().st_size < 1024:
                raise RuntimeError('未取得有效影像，請稍候再停止錄影。')
            with self.lock:
                self.state = 'processing'
            temporary = RECORDINGS / (name + '.partial.mp4')
            final = RECORDINGS / (name + '.mp4')
            with open(RECORDINGS / (name + '.log'), 'ab') as output:
                result = subprocess.run([FFMPEG, '-hide_banner', '-loglevel', 'warning', '-nostdin',
                    '-i', str(raw), '-an', '-c:v', 'libx264', '-preset', 'veryfast', '-crf', '23',
                    '-threads', '2', '-pix_fmt', 'yuv420p', '-vsync', 'vfr',
                    '-movflags', '+faststart', '-y', str(temporary)], env=ENV,
                    stdout=subprocess.DEVNULL, stderr=output, timeout=3600)
            if result.returncode:
                raise RuntimeError('MP4 轉換失敗，原始錄影已保留。')
            probe = subprocess.run([FFPROBE, '-v', 'error', '-show_entries',
                'format=duration:stream=width,height,codec_name', '-of', 'json', str(temporary)],
                env=ENV, capture_output=True, text=True, check=True, timeout=20)
            info = json.loads(probe.stdout)
            meta = dict(name=final.name, duration=round(float(info['format']['duration']), 2),
                        width=info['streams'][0]['width'], height=info['streams'][0]['height'])
            temporary.replace(final)
            final.with_suffix('.json').write_text(json.dumps(meta))
            raw.unlink()  # Only discard intermediate data after successful MP4 validation.
            with self.lock:
                self.latest = final.name
                self.state = 'idle'
        except Exception as exc:
            with self.lock:
                self.error, self.state = str(exc), 'idle'
        finally:
            log.close()


def recordings():
    results = []
    for path in sorted(RECORDINGS.glob('*.mp4'), reverse=True):
        if path.name.endswith('.partial.mp4'):
            continue
        try:
            meta = json.loads(path.with_suffix('.json').read_text())
        except (OSError, ValueError):
            meta = dict(name=path.name, duration=None)
        results.append(dict(meta, bytes=path.stat().st_size,
                            created=datetime.fromtimestamp(path.stat().st_mtime).astimezone().isoformat()))
    return results


class Handler(BaseHTTPRequestHandler):
    def respond(self, code, content_type, body):
        self.send_response(code)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def json(self, code, value):
        self.respond(code, 'application/json', json.dumps(value).encode())

    def do_GET(self):
        path = urlsplit(self.path).path
        if path == '/':
            self.respond(200, 'text/html; charset=utf-8', (ROOT / 'index.html').read_bytes())
        elif path == '/api/status':
            self.json(200, self.server.recorder.status())
        elif path == '/api/recordings':
            self.json(200, recordings())
        elif path == '/focus-preview.jpg' and (ROOT / 'focus-preview.jpg').is_file():
            self.respond(200, 'image/jpeg', (ROOT / 'focus-preview.jpg').read_bytes())
        elif path.startswith('/recordings/'):
            self.video(path.removeprefix('/recordings/'))
        else:
            self.json(404, {'error': 'Not found'})

    def do_POST(self):
        origin = self.headers.get('Origin')
        if ((origin and urlsplit(origin).netloc != self.headers.get('Host')) or
                self.headers.get('Sec-Fetch-Site') == 'cross-site' or
                self.headers.get('X-Recorder-Request') != '1'):
            self.json(403, {'error': '請從錄影網頁操作。'})
            return
        try:
            if self.path == '/api/start':
                result = self.server.recorder.start()
            elif self.path == '/api/stop':
                result = self.server.recorder.stop()
            elif self.path == '/api/focus/auto':
                result = self.server.recorder.focus(False)
            elif self.path == '/api/focus/lock':
                result = self.server.recorder.focus(True)
            else:
                self.json(404, {'error': 'Not found'})
                return
            self.json(200, result)
        except ValueError as exc:
            self.json(409, {'error': str(exc)})
        except Exception as exc:
            self.json(500, {'error': str(exc)})

    def video(self, name):
        if not re.fullmatch(r'\d{8}-\d{6}-[a-f0-9]{6}\.mp4', name):
            self.json(404, {'error': 'Not found'})
            return
        path = RECORDINGS / name
        if not path.is_file():
            self.json(404, {'error': 'Not found'})
            return
        size = path.stat().st_size
        start, end, code = 0, size-1, 200
        header = self.headers.get('Range')
        if header:
            match = re.fullmatch(r'bytes=(\d*)-(\d*)', header)
            if match and any(match.groups()):
                left, right = match.groups()
                if left:
                    start = int(left)
                    end = min(int(right), size-1) if right else size-1
                else:
                    start = max(0, size-int(right))
                code = 206
            else:
                start = size
            if start > end or start >= size:
                self.send_response(416)
                self.send_header('Content-Range', f'bytes */{size}')
                self.send_header('Content-Length', '0')
                self.end_headers()
                return
        self.send_response(code)
        self.send_header('Content-Type', 'video/mp4')
        self.send_header('Content-Length', str(end-start+1))
        self.send_header('Accept-Ranges', 'bytes')
        self.send_header('Content-Disposition', f'inline; filename="{name}"')
        if code == 206:
            self.send_header('Content-Range', f'bytes {start}-{end}/{size}')
        self.end_headers()
        self.connection.settimeout(30)
        try:
            with path.open('rb') as video:
                video.seek(start)
                remaining = end-start+1
                while remaining:
                    chunk = video.read(min(256*1024, remaining))
                    if not chunk:
                        break
                    self.wfile.write(chunk)
                    remaining -= len(chunk)
        except (BrokenPipeError, ConnectionResetError, TimeoutError):
            pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='0.0.0.0')
    parser.add_argument('--port', type=int, default=8080)
    parser.add_argument('--device', default='/dev/video0')
    parser.add_argument('--width', type=int, default=1920)
    parser.add_argument('--height', type=int, default=1080)
    parser.add_argument('--fps', type=int, default=30)
    parser.add_argument('--focus', type=int, default=None,
                        help='Fixed V4L2 focus position; this camera supports 0–1023.')
    args = parser.parse_args()
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    server.recorder = Recorder(args)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        server.recorder.stop()
    finally:
        server.server_close()


if __name__ == '__main__':
    main()
