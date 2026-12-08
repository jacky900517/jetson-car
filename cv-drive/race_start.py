"""起跑模式：輪詢 Pi 中控台的 HTTP 旗標（/go），綠燈時在伺服器內直接起跑。

一次性：開啟後每 INTERVAL 秒讀一次旗標，先看到 "0"、之後變成 "1" 就呼叫 vehicle.start_auto 並關閉
起跑模式；下一場比賽要再開一次。開啟時旗標若已是 1（上一場還沒重置）不會起跑，等它歸零。
沒開啟時完全不碰網路。
stop_on_zero 開啟時，起跑後繼續讀旗標，變回 "0"（裁判按停止／重置）就停車。
"""

import json
import secrets
import threading
import time
from urllib.error import URLError
from urllib.request import urlopen

# kind: "lap" = the usual start; "sprint" = SPRINT (development_drive): full PWM down the start straight past the sensor
DEFAULTS = dict(url="http://192.168.0.149:8080/go", practice=False, stop_on_zero=False, kind="lap")
INTERVAL = .02  # 2026-11-24 (was .05): ~10 ms average from the flag turning 1 to the start, not ~25
TIMEOUT = .2


class RaceStart:
    def __init__(self, vehicle, settings_file=None):
        self.vehicle = vehicle
        self.settings_file = settings_file
        self.config = dict(DEFAULTS)
        self.lock = threading.Lock()
        self.generation = 0
        self.phase = "off"          # off / armed / watching
        self.saw_zero = False       # armed 後是否已看過 0（只在 0→1 起跑）
        self.flag = None            # 最近讀到的旗標值（0/1），None = 尚未讀到
        self.online = False
        self.error = ""
        self.message = ""
        self.polled_at = None
        self.started_at = None      # time.time()
        self.thread = None
        if settings_file and settings_file.exists():
            try:
                self.configure(json.loads(settings_file.read_text()), save=False)
            except (ValueError, TypeError, OSError):
                pass

    @staticmethod
    def validate(values, current):
        result = dict(current)
        if "url" in values:
            url = str(values["url"]).strip()
            if not url.startswith(("http://", "https://")) or len(url) > 300:
                raise ValueError("旗標網址須以 http:// 開頭。")
            result["url"] = url
        for key in ("practice", "stop_on_zero"):
            if key in values:
                result[key] = bool(values[key])
        if "kind" in values:
            if values["kind"] not in ("lap", "sprint"):
                raise ValueError("起跑方式須為 lap 或 sprint。")
            result["kind"] = values["kind"]
        return result

    def configure(self, values, save=True):
        with self.lock:
            self.config = self.validate(values, self.config)
            config = dict(self.config)
        if save and self.settings_file:
            temporary = self.settings_file.with_suffix(".tmp")
            temporary.write_text(json.dumps(config, ensure_ascii=False, indent=2)+"\n")
            temporary.replace(self.settings_file)

    def request_url(self):
        url = self.config["url"]
        if self.config["practice"]:
            url += ("&" if "?" in url else "?") + "practice=1"
        return url

    def arm(self, values=None):
        if values:
            self.configure(values)
        with self.vehicle.lock:
            if self.vehicle.active:
                raise ValueError("車輛已在行駛，無法開啟起跑模式。")
            if not self.vehicle._ready(self.vehicle.clock()):
                raise ValueError("請先連接 UART 並等待車端就緒，再開啟起跑模式。")
        with self.lock:
            self.generation += 1
            self.phase, self.flag, self.online, self.error = "armed", None, False, ""
            self.saw_zero = False
            self.message, self.started_at = ("起跑模式已開啟（直線衝刺），等待綠燈。" if self.config.get("kind") == "sprint"
                                             else "起跑模式已開啟，等待綠燈。"), None
            thread = threading.Thread(target=self._run, args=(self.generation,), daemon=True)
            self.thread = thread
        thread.start()

    def disarm(self, message="起跑模式已關閉。"):
        with self.lock:
            if self.phase == "off":
                return
            self.generation += 1
            self.phase, self.message = "off", message

    def _read(self):
        with urlopen(self.request_url(), timeout=TIMEOUT) as response:
            return response.read(16).decode(errors="replace").strip()

    def _run(self, generation):
        owner = "race-start-" + secrets.token_hex(12)
        while True:
            with self.lock:
                if self.generation != generation:
                    return
                phase = self.phase
            try:
                text = self._read()
                value = 1 if text == "1" else 0 if text == "0" else None
                if value is None:
                    raise ValueError("旗標回應不是 0 或 1：%r" % text[:16])
                with self.lock:
                    self.flag, self.online, self.error, self.polled_at = value, True, "", time.time()
            except (URLError, OSError, ValueError) as exc:
                with self.lock:
                    self.online, self.error, self.polled_at = False, str(exc), time.time()
                value = None
            if phase == "armed" and value == 0 and not self.saw_zero:
                with self.lock:
                    self.saw_zero, self.message = True, ("起跑模式已開啟（直線衝刺），等待綠燈。"
                                                        if self.config.get("kind") == "sprint" else "起跑模式已開啟，等待綠燈。")
            elif phase == "armed" and value == 1 and not self.saw_zero:
                with self.lock:
                    self.message = "旗標已經是 1（上一場尚未重置），等中控台歸零後的下一次綠燈才起跑。"
            elif phase == "armed" and value == 1:
                try:
                    with self.vehicle.lock:
                        if self.config.get("kind") == "sprint":
                            self.vehicle.start_auto(owner, self.vehicle.stop_epoch, sprint=True)
                        else:
                            self.vehicle.start_auto(owner, self.vehicle.stop_epoch)
                except Exception as exc:  # noqa: BLE001  (any start failure must not kill the thread)
                    self.disarm("綠燈時起跑失敗，起跑模式已關閉：%s" % exc)
                    return
                with self.lock:
                    if self.generation != generation:
                        return
                    self.started_at = time.time()
                    if self.config["stop_on_zero"]:
                        self.phase, self.message = "watching", "綠燈！已起跑；旗標回 0 時停車。"
                    else:
                        self.generation += 1
                        self.phase, self.message = "off", "綠燈！已起跑，起跑模式已自動關閉。"
                        return
            elif phase == "watching":
                with self.vehicle.lock:
                    running = self.vehicle.active
                if not running:
                    self.disarm("車輛已停止，起跑模式已關閉。")
                    return
                if value == 0:
                    self.vehicle.stop("起跑旗標回到 0（比賽停止），已停止。")
                    self.disarm("旗標回到 0，已停車並關閉起跑模式。")
                    return
            time.sleep(INTERVAL)

    def snapshot(self):
        with self.lock:
            return dict(config=dict(self.config), phase=self.phase, flag=self.flag, online=self.online,
                        error=self.error, message=self.message, started_at=self.started_at,
                        request_url=self.request_url(), saw_zero=self.saw_zero,
                        polled_ms_ago=None if self.polled_at is None else round((time.time()-self.polled_at)*1000))
