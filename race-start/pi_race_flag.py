#!/usr/bin/env python3
"""圈數賽起跑旗標伺服器（Raspberry Pi 端，只用 Python 內建功能）。

    python3 pi_race_flag.py                      # http://<Pi IP>:8090

提供：
  GET  /                 三盞燈倒數頁面（手機、大螢幕都可開，所有人看到同一狀態）
  GET  /go               純文字旗標："1" = 綠燈已亮（正式比賽），"0" = 其他
  GET  /go?practice=1    燈號練習的綠燈也算 1（車端測試用）
  GET  /api/state        JSON：phase、red、go、race、go_at、practice、now
  POST /api/start        開始倒數（body 或 query 帶 practice=1 為燈號練習）
  POST /api/stop         停止／重置，旗標回 0

倒數：按開始後第 0、1、2 秒紅燈亮 1、2、3 顆，第 3 秒三盞燈同時熄滅＝綠燈，
/go 變 1，直到按停止／重置。練習倒數不會讓 /go 變 1（除非車端帶 practice=1）。

車端一行：
    urlopen("http://<Pi IP>:8090/go", timeout=0.2).read() == b"1"
"""

import argparse
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

GO_DELAY_MS = 3000          # 按開始到綠燈
RED_STEP_MS = 1000          # 每顆紅燈間隔


class Race:
    def __init__(self):
        self.lock = threading.Lock()
        self.generation = 0
        self.phase = "idle"       # idle / countdown / go
        self.red = 0
        self.race = None
        self.go_at = None
        self.practice = False

    @staticmethod
    def now_ms():
        return int(time.time() * 1000)

    def snapshot(self):
        with self.lock:
            return self.snapshot_locked()

    def flag(self, allow_practice=False):
        with self.lock:
            if self.phase != "go":
                return 0
            return int(allow_practice or not self.practice)

    def start(self, practice=False):
        with self.lock:
            if self.phase == "countdown":
                return self.snapshot_locked()
            self.generation += 1
            generation = self.generation
            self.race = self.go_at = self.now_ms() + GO_DELAY_MS
            self.practice = bool(practice)
            self.phase = "countdown"
            self.red = 0
        threading.Thread(target=self._countdown, args=(generation,), daemon=True).start()
        return self.snapshot()

    def snapshot_locked(self):
        return {
            "phase": self.phase, "red": self.red,
            "go": int(self.phase == "go" and not self.practice),
            "go_any": int(self.phase == "go"),
            "race": self.race, "go_at": self.go_at,
            "practice": self.practice, "now": self.now_ms(),
        }

    def stop(self):
        with self.lock:
            self.generation += 1
            self.phase = "idle"
            self.red = 0
        return self.snapshot()

    def _countdown(self, generation):
        base_ms = self.go_at - GO_DELAY_MS
        for red in (1, 2, 3):
            self._sleep_until(base_ms + (red - 1) * RED_STEP_MS)
            with self.lock:
                if self.generation != generation:
                    return
                self.red = red
        self._sleep_until(self.go_at)
        with self.lock:
            if self.generation != generation:
                return
            self.phase = "go"
            self.red = 0

    @staticmethod
    def _sleep_until(target_ms):
        while True:
            remaining = target_ms / 1000 - time.time()
            if remaining <= 0:
                return
            time.sleep(min(remaining, 0.05) if remaining > 0.01 else remaining)


PAGE = r"""<!doctype html>
<html lang="zh-Hant">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>圈數賽起跑燈</title>
<style>
  :root { color-scheme: dark; }
  * { box-sizing: border-box; }
  body { margin: 0; min-height: 100vh; background: #0b0d10; color: #e8eaed;
         font-family: -apple-system, "PingFang TC", "Noto Sans TC", sans-serif;
         display: flex; flex-direction: column; align-items: center; justify-content: center; gap: 28px; padding: 24px 16px; }
  .lights { display: flex; gap: 6vw; padding: 4vw 6vw; background: #15181d; border-radius: 24px;
            box-shadow: 0 0 0 2px #23272e inset; }
  .light { width: min(22vw, 180px); height: min(22vw, 180px); border-radius: 50%;
           background: #2a1012; box-shadow: inset 0 0 24px #000; transition: background .12s, box-shadow .12s; }
  .light.on { background: #ff2b2b; box-shadow: 0 0 40px 10px rgba(255, 43, 43, .55), inset 0 0 18px rgba(255,255,255,.25); }
  body.go .light { background: #101214; box-shadow: inset 0 0 24px #000; }
  .status { font-size: clamp(40px, 10vw, 96px); font-weight: 800; letter-spacing: .04em; min-height: 1.2em; line-height: 1.2; }
  body.go .status { color: #37d67a; text-shadow: 0 0 30px rgba(55, 214, 122, .7); }
  body.countdown .status { color: #ff5c5c; }
  .practice-tag { font-size: 16px; color: #f5c542; min-height: 20px; }
  .flag { font-family: ui-monospace, Menlo, monospace; font-size: 18px; color: #9aa3ad; text-align: center; line-height: 1.6; }
  .flag b { color: #e8eaed; font-size: 26px; }
  .buttons { display: flex; flex-wrap: wrap; gap: 12px; justify-content: center; }
  button { font: inherit; font-size: 18px; font-weight: 700; padding: 14px 26px; border-radius: 14px; border: 0; cursor: pointer; color: #fff; }
  .start { background: #2f6fed; }
  .prac  { background: #6b4fbb; }
  .stop  { background: #c93838; }
  button:disabled { opacity: .45; cursor: default; }
  .offline { color: #ff7a7a; }
</style>
</head>
<body>
  <div class="lights"><div class="light" id="l1"></div><div class="light" id="l2"></div><div class="light" id="l3"></div></div>
  <div class="status" id="status">待命</div>
  <div class="practice-tag" id="ptag"></div>
  <div class="flag">旗標 <span id="url"></span> ＝ <b id="flag">0</b><br><span id="detail"></span></div>
  <div class="buttons">
    <button class="start" id="btnStart">開始比賽</button>
    <button class="prac" id="btnPrac">燈號練習</button>
    <button class="stop" id="btnStop">停止／重置</button>
  </div>
<script>
const urlEl = document.getElementById('url');
urlEl.textContent = location.origin + '/go';
const lights = [1,2,3].map(i => document.getElementById('l' + i));
const statusEl = document.getElementById('status');
const flagEl = document.getElementById('flag');
const detailEl = document.getElementById('detail');
const ptag = document.getElementById('ptag');
const btnStart = document.getElementById('btnStart'), btnPrac = document.getElementById('btnPrac');
let offset = 0, last = null;

function render(s) {
  document.body.className = s.phase;
  lights.forEach((el, i) => el.classList.toggle('on', s.phase === 'countdown' && s.red > i));
  statusEl.textContent = s.phase === 'go' ? 'GO' : s.phase === 'countdown' ? (s.red ? '紅燈 ' + s.red : '準備') : '待命';
  ptag.textContent = s.practice && s.phase !== 'idle' ? '燈號練習（正式旗標維持 0）' : '';
  flagEl.textContent = s.go;
  const t = s.go_at ? new Date(s.go_at).toLocaleTimeString('zh-TW', {hour12: false}) + '.' + String(s.go_at % 1000).padStart(3, '0') : '—';
  detailEl.textContent = '場次 ' + (s.race || '—') + '　綠燈時間 ' + t;
  btnStart.disabled = btnPrac.disabled = s.phase === 'countdown';
}
async function poll() {
  try {
    const r = await fetch('/api/state', {cache: 'no-store'});
    const s = await r.json();
    render(s); last = s; detailEl.classList.remove('offline');
  } catch (e) {
    detailEl.textContent = '連線中斷'; detailEl.classList.add('offline');
  }
  setTimeout(poll, 100);
}
async function post(path) {
  try { render(await (await fetch(path, {method: 'POST'})).json()); } catch (e) {}
}
btnStart.onclick = () => post('/api/start');
btnPrac.onclick = () => post('/api/start?practice=1');
document.getElementById('btnStop').onclick = () => post('/api/stop');
poll();
</script>
</body>
</html>
"""


def make_handler(race):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def _send(self, body, ctype="text/plain; charset=utf-8", status=200):
            if isinstance(body, str):
                body = body.encode()
            self.send_response(status)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            self.wfile.write(body)

        def _json(self, obj):
            self._send(json.dumps(obj), "application/json")

        def do_GET(self):
            url = urlparse(self.path)
            query = parse_qs(url.query)
            if url.path == "/go":
                self._send(str(race.flag(query.get("practice", ["0"])[0] in ("1", "true"))))
            elif url.path == "/api/state":
                self._json(race.snapshot())
            elif url.path in ("/", "/index.html"):
                self._send(PAGE, "text/html; charset=utf-8")
            else:
                self._send("not found", status=404)

        def do_POST(self):
            url = urlparse(self.path)
            query = parse_qs(url.query)
            length = int(self.headers.get("Content-Length") or 0)
            body = {}
            if length:
                try:
                    body = json.loads(self.rfile.read(length).decode() or "{}")
                except ValueError:
                    body = {}
            practice = body.get("practice") or query.get("practice", ["0"])[0] in ("1", "true")
            if url.path == "/api/start":
                self._json(race.start(practice))
            elif url.path == "/api/stop":
                self._json(race.stop())
            else:
                self._send("not found", status=404)

        def log_message(self, fmt, *args):
            if args and str(args[0]).startswith("POST"):
                BaseHTTPRequestHandler.log_message(self, fmt, *args)

    return Handler


def main():
    parser = argparse.ArgumentParser(description="圈數賽起跑旗標伺服器")
    parser.add_argument("--port", type=int, default=8090, help="HTTP 埠（預設 8090）")
    parser.add_argument("--bind", default="", help="綁定位址（預設所有介面）")
    args = parser.parse_args()
    race = Race()
    server = ThreadingHTTPServer((args.bind, args.port), make_handler(race))
    server.daemon_threads = True
    print("起跑旗標伺服器：http://0.0.0.0:%d/  旗標 /go" % args.port, flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
