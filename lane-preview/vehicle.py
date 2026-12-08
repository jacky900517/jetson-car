"""Wired C2-UART/1 transport and fail-closed lane-following coordinator."""
import binascii
from collections import deque
import math
import secrets
import threading
import time

import serial

STATE_NAMES = {0: '已鎖定', 1: '等待中立指令', 2: '已就緒'}
REASONS = {0: '上電鎖定', 1: '正常', 3: '遠端停止', 4: '連線中斷',
           5: 'UART 指令逾時', 6: '控制連線已變更', 7: '主迴圈逾時', 8: '硬體故障'}
IDENTITY = b'CAR2-UART,1,2.3.0-DUAL'
# 2.4.0-DUAL (2026-11-05, firmware/car2_dual_motor_v2_4_0_nofault_uart): same protocol, right steering limit
# 124° instead of 115°, no left/right differential while reversing. Either one connects; `firmware` records which.
IDENTITIES = (IDENTITY, b'CAR2-UART,1,2.4.0-DUAL')
# 2.4.0-DUAL can steer right to 124° (59/127° per unit of the steering byte's right half; 2.3.0: 115°, 50/127°). The
# host decides how far: right commands are scaled so that +127 reaches RIGHT_LIMIT_DEG (2026-11-05: at 124° the user
# heard the motors clicking in turns and judged it too far; back to 2.3.0's 115°, so the learned trim and every
# steering gain are as before). Left of the centre (65°) both versions are the same.
FIRMWARE_RIGHT_DEG = {'2.4.0-DUAL': 124.}
SERVO_CENTER_DEG = 65.
RIGHT_LIMIT_DEG = 115.
FIRMWARE = 'car2_dual_motor_v2_1_0_uart'


def frame(body):
    raw = body.encode('ascii')
    return b'@' + raw + b'*%04X\n' % binascii.crc_hqx(raw, 0xffff)


def command(kind, session, seq=0, throttle=128, steer=128, diff=None):
    # Optional 8th field (M only): left/right wheel differential percentage, 0-100.
    tail = '' if diff is None else f',{diff}'
    return frame(f'C2,1,{kind},{session},{seq},{throttle},{steer}{tail}')


def status(line):
    """Reject corruption, overflow, extra fields and incompatible protocol versions."""
    if len(line) > 127 or not line.startswith(b'@S2,1,'):
        return None
    try:
        body, check = line[1:].rstrip(b'\n').split(b'*')
        if len(check) != 4 or any(c not in b'0123456789ABCDEF' for c in check):
            return None
        if binascii.crc_hqx(body, 0xffff) != int(check, 16):
            return None
        parts = body.decode('ascii').split(',')
        if len(parts) != 12:
            return None
        if any(not x or (not x.isdecimal() and x != '-1') for x in parts[2:]):
            return None
        sid, seq, state, reason, flags, direction, pwm, angle, enc_a, enc_b = map(int, parts[2:])
        if not (0 <= sid <= 0xffffffff and 0 <= seq <= 65535 and state in STATE_NAMES and
                reason in REASONS and 0 <= flags <= 63 and direction in (-1, 0, 1) and
                0 <= pwm <= 255 and -1 <= angle <= 180 and
                0 <= enc_a <= 0xffffffff and 0 <= enc_b <= 0xffffffff):
            return None
        return dict(session=sid, seq=seq, state=state, state_name=STATE_NAMES[state],
                    reason=reason, reason_name=REASONS[reason], flags=flags,
                    direction=direction, pwm=pwm, servo_angle=angle, encoder_a=enc_a, encoder_b=enc_b)
    except (ValueError, UnicodeError):
        return None


class Vehicle:
    """All UART writes are serialized. Web calls cannot command arbitrary motion."""
    def __init__(self, vision, port='/dev/ttyTHS1', serial_factory=serial.Serial, clock=time.monotonic):
        self.vision, self.port, self.serial_factory, self.clock = vision, port, serial_factory, clock
        self.lock = threading.RLock()
        self.quit = threading.Event()
        self.thread = None
        self.serial = None
        self.link, self.message = 'disconnected', '尚未連接 UART；請先燒錄新版韌體。'
        self.session = self.seq = 0
        self.received = None
        self.last_status = self.last_ack = self.last_tx = self.opened = self.last_probe = 0
        self.identified = False
        self.firmware = None  # version part of the identity, e.g. '2.4.0-DUAL'
        self.rx = bytearray()
        self.pending = deque()
        self.active = False
        self.owner = None
        self.lease_until = 0
        self.need_lock_ack = False
        self.good_since = None
        self.last_frame = None
        self.previous_error = self.previous_time = None
        self.filtered_derivative = 0.
        self.commanded = dict(pwm=0, turn=0)
        self.config = dict(pwm=40, gain=1.2, damping=.06, max_turn=90, min_quality=35, invert_steering=False, diff=0,
                           encoder_hold='off', climb_speed=0, climb_pwm=220,
                           shortcut='off', shortcut_turn=-127, shortcut_ticks=4000, shortcut_row=.35,
                           descent_speed=0, descent_ticks=12000, descent_start=0, slope_deg=5, uphill_pwm=0, brake_pwm=90,
                           map_speed=0, map_corner=1., map_decel=2000, shortcut_angle=0, steer_ref=0)

    def start_thread(self):
        self.thread = threading.Thread(target=self._run, daemon=True, name='uart-control')
        self.thread.start()

    def connect(self):
        with self.lock:
            if self.serial:
                return
            if self.vision().get('source_mode') == 'image':
                raise ValueError('圖片測試模式禁止連接車輛。')
            self.serial = self.serial_factory(self.port, 115200, timeout=0, write_timeout=.03, exclusive=True)
            self.serial.reset_input_buffer()
            self.session = secrets.randbelow(0xffffffff) + 1
            self.seq = 0
            self.received = None
            self.rx.clear()
            self.pending.clear()
            self.opened = self.clock()
            self.last_probe = self.last_tx = self.last_status = self.last_ack = 0
            self.identified = self.need_lock_ack = self.active = False
            self.firmware = None
            self.owner = None
            self.good_since = None
            self.link, self.message = 'probing', '確認 UART 韌體版本中…'

    def _write(self, data):
        if self.serial.out_waiting > 128:
            raise IOError('UART 發送佇列累積，已停止控制。')
        if self.serial.write(data) != len(data):
            raise IOError('UART 封包未完整送出。')

    def _halt(self, reason):
        self.active, self.owner = False, None
        self.commanded = dict(pwm=0, turn=0)
        self.previous_error = self.previous_time = None
        self.filtered_derivative = 0.
        self.good_since = None
        self.message = reason
        self.need_lock_ack = True
        if self.serial and self.identified:
            # A neutral M packet ramps down; ! immediately disables motor PWM.
            self._write(b'!')

    def stop(self, reason='已停止；請中斷再連接 UART，等待就緒後重新開始自走。'):
        with self.lock:
            try:
                self._halt(reason)
            except (OSError, serial.SerialException) as exc:
                self._close('error', str(exc))

    def _close(self, state, message):
        self.active, self.owner = False, None
        self.commanded = dict(pwm=0, turn=0)
        if self.serial:
            try:
                self.serial.close()
            finally:
                self.serial = None
        self.link, self.message = state, message
        self.good_since = None

    def disconnect(self):
        with self.lock:
            self.stop('UART 已中斷。')
            release_sent = False
            try:
                if self.serial and self.identified:
                    self._write(command('D', self.session))
                    release_sent = True
            except (OSError, serial.SerialException):
                pass
            message = ('UART 已中斷，已要求釋放控制權。' if release_sent else
                       'UART 已中斷；未確認遠端釋放，請等待通訊逾時。')
            self._close('disconnected', message)

    def configure(self, values):
        with self.lock:
            if self.active:
                raise ValueError('請先停止自走，再調整行車參數。')
            if not isinstance(values, dict) or set(values) - set(self.config):
                raise ValueError('不支援的行車設定。')
            new = dict(self.config, **values)
            for key, lo, hi in [('pwm', 30, 255), ('gain', .2, 3.), ('damping', 0., .3),
                                ('max_turn', 20, 127), ('min_quality', 20, 90), ('diff', 0, 100),
                                ('climb_speed', 0, 6000), ('climb_pwm', 30, 255),
                                ('shortcut_turn', -127, 127), ('shortcut_ticks', 500, 40000),
                                ('shortcut_row', .1, .95), ('descent_speed', 0, 6000), ('descent_ticks', 1000, 60000), ('descent_start', 0, 60000),
                                ('slope_deg', 0, 30), ('uphill_pwm', 0, 255), ('brake_pwm', 0, 255),
                                ('map_speed', 0, 6000), ('map_corner', .5, 2.), ('map_decel', 300, 10000),
                                ('shortcut_angle', 0, 180), ('steer_ref', 0, 6000)]:
                value = new[key]
                if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not lo <= value <= hi:
                    raise ValueError(f'{key} 須介於 {lo}–{hi}。')
            if type(new['invert_steering']) is not bool:
                raise ValueError('反向設定須為布林值。')
            if new['encoder_hold'] not in ('off', 'a_left', 'a_right'):
                raise ValueError('路口直行設定須為 off、a_left 或 a_right。')
            if new['shortcut'] not in ('off', 'ramp', 'dash', 'start'):
                raise ValueError('捷徑設定須為 off、ramp、dash 或 start。')
            self.config = new
            self.good_since = None

    def _vision_ok(self, v):
        error = v.get('correction')
        return (v.get('source_mode') == 'camera' and v.get('camera_state') == 'running' and
                v.get('state') == 'both' and v.get('frame_age_ms') is not None and
                0 <= v['frame_age_ms'] <= 300 and v.get('confidence', 0) >= self.config['min_quality'] and
                isinstance(error, (int, float)) and math.isfinite(error))

    def _vision_action(self, vision, now):
        """Default remains immediate lane-loss halt; subclasses may pause motion."""
        return ("drive" if self._vision_ok(vision) else "stop",
                '道路辨識不足或影像超過 300 毫秒未更新，已停止。')

    def _steer_scale(self, error=0.):
        return 1.

    def _damping_scale(self):
        """Extra weight on the derivative term only (subclasses may vary it by track position)."""
        return 1.

    def _steer_trim(self):
        return 0.

    def _yaw_damp(self, error=0.):
        return 0.

    def _shape_turn(self, turn):
        """Last say over the vision steering (servo units, trim included). Subclasses only."""
        return turn

    def _drive_pwm(self, vision, turn):
        return max(28, round(self.config['pwm']*(1-.3*abs(turn)/self.config['max_turn'])))

    def _turn_override(self, vision, now):
        """A turn that replaces the vision PD this cycle, or None. Subclasses only."""
        return None

    def _ready(self, now):
        r = self.received
        return (self.link == 'connected' and r and now-self.last_status < .35 and
                now-self.last_ack < .3 and r['state'] == 2 and r['flags'] & 1 and r['flags'] & 4 and
                not r['flags'] & 2 and not self.need_lock_ack)

    def start_auto(self, owner):
        if not isinstance(owner, str) or not 16 <= len(owner) <= 128:
            raise ValueError('缺少網頁控制識別碼。')
        with self.lock:
            if self.active:
                raise ValueError('已有自走操作進行中。')
            now = self.clock()
            if not self._ready(now):
                raise ValueError('請連接 v2.3.0-DUAL 或 v2.4.0-DUAL 韌體並等待「已就緒」；若已鎖定，請中斷再連接 UART。')
            if not self._vision_ok(self.vision()) or self.good_since is None or now-self.good_since < .6:
                raise ValueError('需連續 0.6 秒辨識到可靠雙線，並保持相機更新。')
            self.active, self.owner, self.lease_until = True, owner, now+1.5
            self.previous_error = self.previous_time = None
            self.last_frame = None
            self.filtered_derivative = 0.
            self.message = '自走中：Jetson 以 UART 傳送前進與轉向。'

    def heartbeat(self, owner):
        with self.lock:
            if self.active and isinstance(owner, str) and owner == self.owner:
                self.lease_until = self.clock()+1.5

    def snapshot(self):
        with self.lock:
            now = self.clock()
            return dict(link=self.link, port=self.port, baud=115200, message=self.message, firmware=self.firmware,
                        active=self.active, config=dict(self.config), vehicle=self.received,
                        status_age_ms=round((now-self.last_status)*1000) if self.received else None,
                        commanded=dict(self.commanded),
                        can_start=bool(self._ready(now) and self.good_since is not None and
                                       now-self.good_since >= .6 and self._vision_ok(self.vision()) and not self.active))

    def _receive(self, now):
        data = self.serial.read(min(self.serial.in_waiting, 512))
        self.rx.extend(data)
        while b'\n' in self.rx:
            raw, _, rest = self.rx.partition(b'\n')
            self.rx = bytearray(rest)
            if raw in IDENTITIES and self.link == 'probing':
                self.identified, self.firmware = True, raw.decode('ascii').rsplit(',', 1)[-1]
                self.link = 'handshake'
                self.last_probe = 0
                self.message = 'UART 版本正確；建立控制連線…'
                continue
            r = status(raw)
            if r is None or not self.identified:
                continue
            if r['session'] != self.session:
                if self.link == 'connected':
                    raise IOError('車輛重新啟動或控制連線已改變，請重新連接。')
                continue
            if self.link == 'handshake':
                if r['seq'] != 0:
                    continue
                self.link = 'connected'
                self.last_ack = now
                self.message = 'UART 已連接；連續中立指令確認後就緒，行駛按「開始」或「繼續」。'
            if self.link != 'connected':
                continue
            # ACK must match an actually transmitted sequence. Queries/status alone
            # cannot mask a broken Jetson TX wire.
            if r['seq'] in [item[0] for item in self.pending]:
                while self.pending:
                    seq, sent = self.pending.popleft()
                    if seq == r['seq']:
                        self.last_ack = sent
                        break
            self.received, self.last_status = r, now
            if self.need_lock_ack and r['state'] == 0:
                self.need_lock_ack = False
            if self.active and (r['state'] != 2 or r['flags'] & 2 or not r['flags'] & 4 or not r['flags'] & 1):
                self._halt('車輛已鎖定：'+r['reason_name'])
        if len(self.rx) > 256:
            self.rx.clear()

    def step(self, now=None):
        """One bounded iteration, also used against the firmware simulator in tests."""
        with self.lock:
            now = self.clock() if now is None else now
            v = self.vision()
            vision_action, vision_reason = self._vision_action(v, now)
            if vision_action == 'drive':
                if self.good_since is None:
                    self.good_since = now
            else:
                self.good_since = None
                if self.active and vision_action != 'wait':
                    self._halt(vision_reason)
            if not self.serial:
                return
            self._receive(now)
            if self.link in ('probing', 'handshake'):
                if now-self.opened > 3:
                    raise IOError('未收到 v2.3.0-DUAL 或 v2.4.0-DUAL 回覆；請確認韌體、接線與 115200 baud。')
                if now-self.last_probe >= .3:
                    self._write(b'?' if not self.identified else command('H', self.session))
                    self.last_probe = now
                return
            if self.link != 'connected':
                return
            if now-self.last_status > .35 or now-self.last_ack > .3:
                raise IOError('UART 回報或指令確認逾時，已停止。')
            if self.active and now >= self.lease_until:
                self._halt('操作網頁失去連線或不在前景，已停止。')
            # A newly requested pause must neutralize the previous moving
            # command immediately, rather than waiting for the regular slot.
            immediate_neutral = self.active and vision_action == 'wait' and any(self.commanded.values())
            if now-self.last_tx < .05 and not immediate_neutral:
                return
            throttle, steer = 128, 128
            if self.active:
                if not self._ready(now):
                    self._halt('車輛未維持就緒狀態，已停止。')
                elif vision_action == 'wait':
                    # Neutral M decelerates in firmware; it is NOT an instant ! stop.
                    self.commanded = dict(pwm=0, turn=0)
                else:
                    error = float(v['correction'])
                    turn = self.commanded['turn']
                    frame_key = (v.get('captured_at'), v.get('seq'))
                    override = self._turn_override(v, now)
                    if override is not None:
                        turn = -override if self.config['invert_steering'] else override
                        # Vision steering resumes afterwards without a derivative kick.
                        self.previous_error = self.previous_time = None
                        self.filtered_derivative = 0.
                        self.last_frame = frame_key
                    elif frame_key != self.last_frame:
                        stamp = v.get('captured_at', now)
                        derivative = 0.
                        if self.previous_time is not None and .02 <= stamp-self.previous_time <= .3:
                            derivative = (error-self.previous_error)/(stamp-self.previous_time)
                        self.filtered_derivative = .7*self.filtered_derivative+.3*derivative
                        turn = self._steer_scale(error)*(self.config['gain']*error+self.config['damping']*self._damping_scale()*self.filtered_derivative)
                        if abs(error) <= v.get('settings', {}).get('deadband', 3):
                            turn = 0
                        turn -= self._yaw_damp(error)  # gyro damping, also inside the deadband
                        turn = max(-self.config['max_turn'], min(self.config['max_turn'], turn))
                        if self.config['invert_steering']:
                            turn = -turn
                        # servo trim (servo units): the command that drives straight with no correction
                        turn = max(-self.config['max_turn'], min(self.config['max_turn'], turn+self._steer_trim()))
                        turn = self._shape_turn(turn)
                        self.previous_error, self.previous_time, self.last_frame = error, stamp, frame_key
                    # Duty request, not metres/second. Slow further on tight corrections.
                    pwm = self._drive_pwm(v, turn)
                    throttle = 128+round(pwm*127/255)
                    steer = 128+round(self._servo_turn(turn))
                    self.commanded = dict(pwm=(throttle-128)*255//127, turn=round(turn))
            self.seq = (self.seq+1) & 0xffff
            diff = round(self.config['diff']) if self.active else 0
            self._write(command('M', self.session, self.seq, throttle, steer, diff))
            self.pending.append((self.seq, now))
            if len(self.pending) > 32:
                raise IOError('UART 指令未獲確認。')
            self.last_tx = now

    def _servo_turn(self, turn):
        """Steering byte offset for the connected firmware: right of centre at most RIGHT_LIMIT_DEG."""
        right = FIRMWARE_RIGHT_DEG.get(self.firmware)
        if turn <= 0 or right is None:
            return turn
        return turn*min(1., (RIGHT_LIMIT_DEG-SERVO_CENTER_DEG)/(right-SERVO_CENTER_DEG))

    def _run(self):
        previous = self.clock()
        while not self.quit.is_set():
            try:
                now = self.clock()
                with self.lock:
                    if now-previous > .2 and self.active:
                        self._halt('Jetson 控制迴圈延遲，已停止。')
                    previous = now
                    self.step(now)
            except Exception as exc:
                with self.lock:
                    try:
                        self._halt(str(exc))
                    except Exception:
                        pass
                    self._close('error', str(exc))
            self.quit.wait(.01)

    def close(self):
        self.quit.set()
        self.disconnect()
        if self.thread:
            self.thread.join(timeout=2)
