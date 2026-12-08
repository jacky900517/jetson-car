"""MPU6050 pitch for ramps: header pins 3/5 (/dev/i2c-7), address 0x68, 3.3 V.

Pitch is a complementary filter of the accelerometer tilt (absolute, but the car's own
acceleration and vibration disturb it) and the gyro rate (smooth, but drifts). Mounting is
learned from two still poses saved in imu.json (device-specific, not synchronised):
flat (gravity direction and gyro bias) and nose up (which way is forward). Accelerometer
and gyro share axes (right-handed), so the nose-up rotation axis is forward × up.
"""
from collections import deque
import fcntl
import json
import math
import os
from pathlib import Path
import struct
import threading
import time

I2C_SLAVE = 0x0703
RATE = 100          # samples per second
ALPHA = .995        # gyro weight per sample: accelerometer time constant ~2 s
# The accelerometer cannot tell the car's own acceleration from tilt: braking down the
# slope reads as nose up. A long time constant lets the gyro carry real pitch changes
# (crest, foot of the slope); samples whose magnitude is off 1 g are not used at all.
ACCEL_GATE = .08    # g
RATE_MAX = 150.     # °/s about the pitch axis; the car's own pitch never changes faster
STILL_SPREAD = .15  # g; a calibration pose must be held still (at rest the z axis spreads ~±0.075)
MIN_NOSE_UP = 8.    # degrees the nose must be lifted for the forward axis to be reliable
HISTORY = 10*RATE   # samples kept so the nose-up calibration can see the lift itself
# The gyro's sign is measured, not assumed: on this module the right-handed assumption
# was wrong, and over the crest of the downhill the fused pitch climbed to +18° while the
# car tipped down, so uphill PWM was applied on the way down (2026-10-30 run12 log).
# The nose-up calibration integrates the gyro over the lift it just saw and compares the
# sign with the accelerometer tilt; imu.json keeps it as gyro_sign.


def _dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def _unit(a):
    n = math.sqrt(_dot(a, a))
    return [x/n for x in a]


def _cross(a, b):
    return [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]


class Imu:
    def __init__(self, path, bus=7, address=0x68, clock=time.monotonic):
        self.path, self.bus, self.address, self.clock = Path(path), bus, address, clock
        self.lock = threading.Lock()
        self.recent = deque(maxlen=RATE//2)  # last 0.5 s of (accel g, gyro deg/s) for calibration
        self.history = deque(maxlen=HISTORY)  # (dt, accel, gyro) for the gyro-sign check
        self.cal = {}
        if self.path.exists():
            try:
                self.cal = json.loads(self.path.read_text())
            except (OSError, ValueError):
                self.cal = {}
        self.pitch = self.rate = None
        # Yaw about the calibrated up axis (left turn positive if gyro_sign holds for all axes;
        # the run log is used to confirm the sign) and its integral, for mapping a lap.
        self.yaw_rate, self.heading = None, 0.
        self.updated = 0.
        self.stats = self._new_stats()  # raw-reading summary for the run log (take_stats)
        self.error = ""
        self.quit = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True, name="imu")

    def start(self):
        self.thread.start()

    def close(self):
        self.quit.set()

    def _open(self):
        fd = os.open(f"/dev/i2c-{self.bus}", os.O_RDWR)
        try:
            fcntl.ioctl(fd, I2C_SLAVE, self.address)
            os.write(fd, bytes([0x75]))
            if os.read(fd, 1)[0] != 0x68:
                raise IOError("I2C 0x68 不是 MPU6050。")
            # wake; 21 Hz low-pass against motor vibration; ±250 °/s; ±2 g
            for reg, value in ((0x6B, 0), (0x1A, 4), (0x1B, 0), (0x1C, 0)):
                os.write(fd, bytes([reg, value]))
            return fd
        except BaseException:
            os.close(fd)
            raise

    def _read(self, fd):
        os.write(fd, bytes([0x3B]))
        v = struct.unpack(">7h", os.read(fd, 14))
        return [x/16384 for x in v[:3]], [x/131 for x in v[4:]]

    def _run(self):
        fd, last = None, None
        while not self.quit.is_set():
            try:
                if fd is None:
                    fd = self._open()
                accel, gyro = self._read(fd)
            except OSError as exc:
                if fd is not None:
                    os.close(fd)
                fd, last = None, None
                with self.lock:
                    self.error, self.pitch = f"陀螺儀讀取失敗：{exc}", None
                    self.stats["errors"] += 1
                time.sleep(1)
                continue
            now = self.clock()
            with self.lock:
                self.error = ""
                self.recent.append((accel, gyro))
                self.history.append((None if last is None else now-last, accel, gyro))
                self._update(accel, gyro, None if last is None else now-last)
                self.updated = now
            last = now
            time.sleep(1/RATE)

    def _update(self, accel, gyro, dt):
        up, forward = self.cal.get("up"), self.cal.get("forward")
        if not up or not forward:
            self.pitch = self.rate = self.yaw_rate = None
            return
        bias = self.cal.get("gyro_bias", [0., 0., 0.])
        self.rate = self.cal.get("gyro_sign", 1)*_dot([g-b for g, b in zip(gyro, bias)], _cross(forward, up))
        self.yaw_rate = self.cal.get("gyro_sign", 1)*_dot([g-b for g, b in zip(gyro, bias)], up)
        if dt is not None and 0 < dt < .2:
            self.heading += self.yaw_rate*dt
        magnitude = math.sqrt(_dot(accel, accel))
        a = _unit(accel) if magnitude > .05 else None
        tilt = None if a is None else math.degrees(math.atan2(-_dot(a, forward), _dot(a, up)))
        st = self.stats
        st["n"], st["rate"], st["tilt"] = st["n"]+1, max(st["rate"], abs(self.rate)), tilt
        st["gmin"], st["gmax"], st["dt"] = min(st["gmin"], magnitude), max(st["gmax"], magnitude), max(st["dt"], dt or 0.)
        if self.pitch is not None and abs(self.rate) > RATE_MAX:
            # A garbled read (2026-11-03: the pitch jumped 1.8° → 35° in 0.5 s on the flat). Skip the sample.
            st["skip"] += 1
            return
        # Over the downhill's crest the car is nearly weightless (0.54-0.6 g) and lands at up to 2.1 g
        # (2026-11-04 IMU log). A sample under 0.5 g used to clear the pitch and the next restarted it from
        # that landing's accelerometer tilt: +35…+48° twice, kept all the way down, the downhill never
        # detected (13:19 crash); 0.5-1.5 g samples were skipped, gyro and all. Now the gyro carries the
        # pitch through them (gated below), and only a steady accelerometer (near 1 g) may start it.
        if self.pitch is None:
            if tilt is None or abs(magnitude-1) > ACCEL_GATE:
                return
            st["restart"] += 1
            self.pitch = tilt
        elif dt is None or not 0 < dt < .2:
            # A stalled read (Orin busy) used to restart from this one accelerometer sample: at
            # 3000 tick/s the vibration made it 48° on the flat floor (2026-11-03, 22.6 s) and
            # the gated filter took 8 s to come back. Keep the pitch; the next sample goes on.
            st["stall"] += 1
        elif abs(math.sqrt(_dot(accel, accel))-1) > ACCEL_GATE:
            st["gated"] += 1
            self.pitch += self.rate*dt
        else:
            self.pitch = ALPHA*(self.pitch+self.rate*dt)+(1-ALPHA)*tilt

    @staticmethod
    def _new_stats():
        return dict(n=0, rate=0., tilt=None, gmin=9., gmax=0., dt=0., skip=0, restart=0, stall=0, gated=0, errors=0)

    def take_stats(self):
        """What the readings were since the last call (for the run log), then start over. 2026-11-03/04 the
        pitch read +35…+48° at the downhill's crest twice and stayed positive all the way down: n samples,
        largest |pitch rate| °/s (RATE_MAX drops faster ones), last accelerometer-only tilt °, accel
        magnitude range g, longest gap s, and how many samples were skipped as garbled, restarted the pitch
        from the accelerometer, were stalled reads, or were gyro-only (ACCEL_GATE), and I2C errors."""
        with self.lock:
            st, self.stats = self.stats, self._new_stats()
        if not st["n"]:
            return dict(n=0, errors=st["errors"])
        return dict(n=st["n"], rate=round(st["rate"]), tilt=None if st["tilt"] is None else round(st["tilt"], 1),
                    g=[round(st["gmin"], 2), round(st["gmax"], 2)], dt=round(st["dt"], 3), skip=st["skip"],
                    restart=st["restart"], stall=st["stall"], gated=st["gated"], errors=st["errors"])

    def _still(self):
        if len(self.recent) < self.recent.maxlen:
            raise ValueError("陀螺儀資料不足，請稍候再校正。")
        accels = [a for a, _ in self.recent]
        mean = [sum(c)/len(accels) for c in zip(*accels)]
        if max(math.sqrt(sum((x-m)**2 for x, m in zip(a, mean))) for a in accels) > STILL_SPREAD:
            raise ValueError("車子沒有靜止，請放穩後再校正。")
        gyros = [g for _, g in self.recent]
        return mean, [sum(c)/len(gyros) for c in zip(*gyros)]

    def _save(self):
        temporary = self.path.with_suffix(".tmp")
        temporary.write_text(json.dumps(self.cal, indent=2)+"\n")
        temporary.replace(self.path)

    def calibrate_flat(self):
        """Car still on level ground: gravity direction and gyro bias."""
        with self.lock:
            accel, gyro = self._still()
            up = _unit(accel)
            self.cal = dict(self.cal, up=up, gyro_bias=gyro)
            if self.cal.get("forward"):  # keep forward perpendicular to the new up
                f = self.cal["forward"]
                self.cal["forward"] = _unit([x-_dot(f, up)*u for x, u in zip(f, up)])
            self.pitch = None
            self._save()

    def calibrate_nose_up(self):
        """Car held still with its nose lifted: forward is where gravity tipped away from."""
        with self.lock:
            if not self.cal.get("up"):
                raise ValueError("請先做平地校正。")
            accel, _ = self._still()
            a, up = _unit(accel), self.cal["up"]
            side = [x-_dot(a, up)*u for x, u in zip(a, up)]
            angle = math.degrees(math.asin(min(1., math.sqrt(_dot(side, side)))))
            if angle < MIN_NOSE_UP:
                raise ValueError(f"車頭只抬起 {angle:.0f}°，請抬到 15° 以上再校正。")
            forward = [-x for x in _unit(side)]
            self.cal = dict(self.cal, forward=forward)
            sign = self._gyro_sign(forward, up)
            if sign:
                self.cal["gyro_sign"] = sign
            self.pitch = None
            self._save()
            if not sign:
                raise ValueError(f"車頭方向已存（{angle:.0f}°），但沒看到抬起的過程，無法確認陀螺儀方向："
                                 "請先放平，10 秒內抬起車頭並拿穩，再按一次。")
            return angle

    def _gyro_sign(self, forward, up):
        """+1 / -1 from the lift in the history (flat → now), or 0 if no lift was seen."""
        axis, bias = _cross(forward, up), self.cal.get("gyro_bias", [0., 0., 0.])
        samples = list(self.history)
        tilts = []
        for _, accel, _ in samples:
            a = _unit(accel) if _dot(accel, accel) > .25 else up
            tilts.append(math.degrees(math.atan2(-_dot(a, forward), _dot(a, up))))
        flat = max((i for i, t in enumerate(tilts) if abs(t) < 3), default=None)
        if flat is None:
            return 0
        turned = sum(dt*_dot([g-b for g, b in zip(gyro, bias)], axis)
                     for dt, _, gyro in samples[flat+1:] if dt and dt < .2)
        if abs(turned) < .4*abs(tilts[-1]) or abs(turned) < 5:
            return 0
        return 1 if (turned > 0) == (tilts[-1] > 0) else -1

    def snapshot(self):
        with self.lock:
            age = self.clock()-self.updated if self.updated else None
            fresh = age is not None and age < .3
            return dict(ok=fresh and self.pitch is not None, error=self.error,
                        pitch=None if self.pitch is None or not fresh else round(self.pitch, 1),
                        rate=None if self.rate is None or not fresh else round(self.rate, 1),
                        flat=bool(self.cal.get("up")), forward=bool(self.cal.get("forward")),
                        gyro_sign=self.cal.get("gyro_sign"),
                        age_ms=None if age is None else round(age*1000))

    def current_yaw(self):
        """(deg/s, accumulated deg) about the up axis; None if uncalibrated or stale."""
        with self.lock:
            if self.yaw_rate is None or not self.updated or self.clock()-self.updated > .3:
                return None
            return self.yaw_rate, self.heading

    def current_pitch(self):
        """Degrees, nose up positive; None if uncalibrated or stale."""
        with self.lock:
            if self.pitch is None or not self.updated or self.clock()-self.updated > .3:
                return None
            return self.pitch
