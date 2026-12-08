"""Read back USB focus controls without opening a second video stream."""
import fcntl
import os
import struct
import threading
import time

FOCUS = 0x009A090A
AUTOFOCUS = 0x009A090C


def get_control(fd, ident):
    data = bytearray(struct.pack("Ii", ident, 0))
    fcntl.ioctl(fd, 0xC008561B, data)
    return struct.unpack_from("i", data, 4)[0]


def set_control(fd, ident, value):
    data = bytearray(struct.pack("Ii", ident, value))
    fcntl.ioctl(fd, 0xC008561C, data)
    if get_control(fd, ident) != value:
        raise RuntimeError("相機未接受對焦設定，請重試並確認畫面。")


class Focus:
    def __init__(self, device):
        self.device = device
        self.lock = threading.RLock()
        self.cached, self.updated = {}, 0

    @staticmethod
    def read(fd):
        query = bytearray(68)
        struct.pack_into("I", query, 0, FOCUS)
        fcntl.ioctl(fd, 0xC0445624, query)
        minimum, maximum, step, _, flags = struct.unpack_from("iiiiI", query, 40)
        if flags & 1:
            raise RuntimeError("相機未提供手動對焦。")
        return dict(available=True, auto=bool(get_control(fd, AUTOFOCUS)),
                    position=get_control(fd, FOCUS), minimum=minimum, maximum=maximum,
                    step=step, error="")

    def status(self, force=False):
        with self.lock:
            if not force and self.cached and time.monotonic() - self.updated < 1:
                return dict(self.cached)
            try:
                fd = os.open(self.device, os.O_RDWR)
                try:
                    self.cached = self.read(fd)
                finally:
                    os.close(fd)
            except (OSError, RuntimeError) as exc:
                self.cached = dict(available=False, error="無法讀取相機對焦：" + str(exc))
            self.updated = time.monotonic()
            return dict(self.cached)

    def configure(self, mode, position=None):
        if mode not in ("auto", "manual", "lock"):
            raise ValueError("對焦模式必須為 auto、manual 或 lock。")
        with self.lock:
            fd = os.open(self.device, os.O_RDWR)
            try:
                before = self.read(fd)
                if mode == "manual" and (type(position) is not int or
                        not before["minimum"] <= position <= before["maximum"] or
                        (position - before["minimum"]) % before["step"]):
                    raise ValueError("焦距數值超出相機支援範圍或不符合步進。")
                try:
                    set_control(fd, AUTOFOCUS, int(mode == "auto"))
                    # Lock disables continuous AF only: its position readback may be stale.
                    if mode == "manual":
                        set_control(fd, FOCUS, position)
                    self.cached = self.read(fd)
                    self.updated = time.monotonic()
                except (OSError, RuntimeError):
                    self.cached = {}
                    try:
                        if not before["auto"]:
                            set_control(fd, FOCUS, before["position"])
                        set_control(fd, AUTOFOCUS, int(before["auto"]))
                    except (OSError, RuntimeError):
                        pass
                    raise
                return dict(self.cached)
            finally:
                os.close(fd)
