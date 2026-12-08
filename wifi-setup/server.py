#!/usr/bin/python3
"""Temporary Tailscale-only credential form; no credential logging or storage."""
import json
import os
from pathlib import Path
import queue
import secrets
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

ROOT = Path(__file__).resolve().parent
HOST, PORT = '100.101.163.127', 8083
ORIGIN = f'http://{HOST}:{PORT}'
TOKEN = secrets.token_urlsafe(32)
PREFIX = '/'+TOKEN
LOCK = threading.RLock()
CURRENT = dict(state='idle', message='請填入校園無線網路帳號、Wi-Fi 密碼，以及 Orin 的系統密碼。')
BUSY = False
PROCESS = None


def update(state, message, **extra):
    with LOCK:
        CURRENT.clear()
        CURRENT.update(state=state, message=message, **extra)


def connect(credentials):
    global PROCESS, BUSY
    proc = None
    try:
        proc = subprocess.Popen(['/usr/bin/sudo', '-S', '-k', '-p', '', '--',
                                 '/usr/bin/python3', str(ROOT/'connect_ttuwifi.py')],
                                stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                text=True, bufsize=1, env={**os.environ, 'LC_ALL': 'C'})
        with LOCK:
            PROCESS = proc
        events = queue.Queue()
        def read_output():
            for line in proc.stdout:
                try:
                    events.put(json.loads(line))
                except ValueError:
                    pass
            events.put(None)
        def read_errors():
            for line in proc.stderr:
                if 'try again' in line or 'not allowed' in line or 'not in the sudoers' in line:
                    events.put({'auth_error': True})
                # Discard diagnostics; never copy the privileged process output into logs.
        threading.Thread(target=read_output, daemon=True).start()
        threading.Thread(target=read_errors, daemon=True).start()
        proc.stdin.write(credentials.pop('system_password')+'\n'); proc.stdin.flush()
        event = events.get(timeout=12)
        if not event or event.get('state') != 'auth_ready':
            raise PermissionError('Orin 系統密碼不正確，或目前帳號沒有管理員權限。網路未切換。')
        proc.stdin.write(json.dumps(credentials)+'\n'); proc.stdin.flush()
        credentials.clear()
        while True:
            event = events.get(timeout=155)
            if event is None:
                break
            if event.get('state') in ('scanning', 'connecting', 'confirm', 'done', 'error', 'restoring'):
                update(**event)
        proc.wait(timeout=5)
        with LOCK:
            if CURRENT['state'] == 'restoring':
                update('error', CURRENT['message']+' 此次嘗試已結束，可重試。')
            elif CURRENT['state'] not in ('done', 'error'):
                update('error', '連線程序已結束；如切換中斷，系統會依時限恢復原網路。')
    except PermissionError as exc:
        update('error', str(exc))
    except Exception:
        update('error', '此次設定未完成。如已開始切換，約 2 分鐘內會恢復原網路。')
    finally:
        credentials.clear()
        if proc:
            try:
                proc.stdin.close()
            except OSError:
                pass
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                # Terminating sudo before authentication is harmless; an authenticated
                # helper still has an independent NetworkManager rollback deadline.
                proc.terminate()
        with LOCK:
            PROCESS = None
            BUSY = False


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *_):
        pass  # URL tokens, POST bodies and credentials must never enter access logs.

    def reply(self, code, payload, kind='application/json; charset=utf-8'):
        if isinstance(payload, dict):
            payload = json.dumps(payload, ensure_ascii=False).encode()
        self.send_response(code)
        self.send_header('Content-Type', kind)
        self.send_header('Content-Length', str(len(payload)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Referrer-Policy', 'no-referrer')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Content-Security-Policy', "default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; connect-src 'self'; form-action 'self'; frame-ancestors 'none'; base-uri 'none'")
        self.end_headers()
        self.wfile.write(payload)

    def allowed(self):
        return self.headers.get('Host') == f'{HOST}:{PORT}' and self.path in (
            PREFIX+'/', PREFIX+'/status', PREFIX+'/connect', PREFIX+'/confirm', PREFIX+'/cancel')

    def do_GET(self):
        if not self.allowed():
            self.reply(404, {'error': '此設定頁不存在或已失效。'})
            return
        if self.path == PREFIX+'/':
            self.reply(200, (ROOT/'index.html').read_bytes(), 'text/html; charset=utf-8')
        elif self.path == PREFIX+'/status':
            with LOCK:
                self.reply(200, dict(CURRENT, busy=BUSY))
        else:
            self.reply(404, {'error': '不存在的頁面。'})

    def do_POST(self):
        global BUSY
        self.connection.settimeout(10)
        if (not self.allowed() or self.headers.get('Origin') != ORIGIN or
                self.headers.get('X-Setup-Token') != TOKEN or
                self.headers.get('Content-Type') != 'application/json'):
            self.reply(403, {'error': '請從原設定頁操作。'})
            return
        try:
            size = int(self.headers.get('Content-Length', '0'))
            if not 1 <= size <= 4096:
                raise ValueError('表單大小不正確。')
            data = json.loads(self.rfile.read(size))
            if not isinstance(data, dict):
                raise ValueError('表單格式不正確。')
            with LOCK:
                if self.path == PREFIX+'/connect':
                    if BUSY:
                        raise ValueError('連線嘗試進行中，請稍候。')
                    if set(data) != {'identity', 'password', 'system_password'}:
                        raise ValueError('請填入三個欄位。')
                    for value in data.values():
                        if not isinstance(value, str) or not value or len(value) > 256 or any(c in value for c in '\0\r\n'):
                            raise ValueError('欄位不可空白或包含換行。')
                    BUSY = True
                    update('auth', '正在驗證 Orin 系統管理員權限…')
                    threading.Thread(target=connect, args=(data,), daemon=True).start()
                elif self.path in (PREFIX+'/confirm', PREFIX+'/cancel'):
                    if CURRENT['state'] != 'confirm' or not PROCESS:
                        raise ValueError('目前沒有等待確認的連線。')
                    PROCESS.stdin.write(json.dumps({'confirm': self.path.endswith('/confirm')})+'\n')
                    PROCESS.stdin.flush()
                    update('saving' if self.path.endswith('/confirm') else 'restoring',
                           '正在儲存連線…' if self.path.endswith('/confirm') else '正在恢復原網路…')
                else:
                    raise ValueError('不支援的操作。')
                self.reply(200, dict(CURRENT, busy=BUSY))
        except (ValueError, TypeError):
            self.reply(400, {'error': '表單不完整，或目前狀態不允許此操作。'})
        except Exception:
            self.reply(500, {'error': '操作未完成，請稍候查看連線狀態。'})


if __name__ == '__main__':
    http = ThreadingHTTPServer((HOST, PORT), Handler)
    http.daemon_threads = True
    access = ROOT/'access.json'
    fd = os.open(access, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, 'w') as handle:
        json.dump({'url': ORIGIN+PREFIX+'/', 'expires_after_minutes': 30}, handle)
    print('Temporary Wi-Fi setup service ready on Tailscale; access logging disabled.', flush=True)
    try:
        http.serve_forever(poll_interval=.2)
    finally:
        http.server_close()
