import struct
import unittest
from unittest.mock import patch

from camera_controls import AUTOFOCUS, FOCUS, Focus


class FocusTests(unittest.TestCase):
    def setUp(self):
        self.values = {AUTOFOCUS: 1, FOCUS: 290}
        self.writes = []
        self.reject_position = None
        self.controller = Focus("/dev/test-camera")
        self.patches = [patch("camera_controls.os.open", return_value=42),
                        patch("camera_controls.os.close"),
                        patch("camera_controls.fcntl.ioctl", side_effect=self.ioctl)]
        for item in self.patches:
            item.start()
            self.addCleanup(item.stop)

    def ioctl(self, fd, command, data):
        ident = struct.unpack_from("I", data)[0]
        if command == 0xC0445624:
            struct.pack_into("iiiiI", data, 40, 0, 1023, 1, 0, 0)
        elif command == 0xC008561B:
            struct.pack_into("i", data, 4, self.values[ident])
        elif command == 0xC008561C:
            value = struct.unpack_from("i", data, 4)[0]
            self.writes.append((ident, value))
            if ident != FOCUS or value != self.reject_position:
                self.values[ident] = value

    def test_manual_auto_and_lock_read_back_hardware(self):
        result = self.controller.configure("manual", 321)
        self.assertEqual(self.writes, [(AUTOFOCUS, 0), (FOCUS, 321)])
        self.assertEqual(result["position"], 321)
        self.assertFalse(result["auto"])
        self.assertTrue(self.controller.configure("auto")["auto"])
        self.writes.clear()
        self.assertFalse(self.controller.configure("lock")["auto"])
        self.assertEqual(self.writes, [(AUTOFOCUS, 0)], "Lock must not jump to stale AF position")

    def test_invalid_positions_never_change_camera(self):
        for value in (-1, 1024, True, 2.5, "300", None):
            with self.assertRaises(ValueError):
                self.controller.configure("manual", value)
        with self.assertRaises(ValueError):
            self.controller.configure("invalid")
        self.assertEqual(self.writes, [])

    def test_rejected_position_restores_auto_and_does_not_claim_success(self):
        self.reject_position = 400
        with self.assertRaises(RuntimeError):
            self.controller.configure("manual", 400)
        result = self.controller.status(force=True)
        self.assertTrue(result["auto"])
        self.assertEqual(result["position"], 290)

    def test_missing_camera_is_reported_as_unavailable(self):
        with patch("camera_controls.os.open", side_effect=OSError("unplugged")):
            result = self.controller.status()
        self.assertFalse(result["available"])
        self.assertIn("unplugged", result["error"])


if __name__ == "__main__":
    unittest.main()
