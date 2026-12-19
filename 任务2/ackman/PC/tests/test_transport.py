import importlib.util
from pathlib import Path
import unittest

spec = importlib.util.spec_from_file_location("bt_control", Path(__file__).resolve().parents[1] / "bt_control.py")
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)

class Port:
    def __init__(self): self.packets = []
    def write(self, data):
        self.packets.append(data)
        return len(data)

class TransportTests(unittest.TestCase):
    def app(self, mode):
        app = m.App.__new__(m.App)
        app.connection_mode = mode
        app.ser = Port()
        app.logs = []
        app._append_log = app.logs.append
        return app

    def test_usb_speed_has_no_bluetooth_prefix(self):
        app = self.app("USB")
        app.send("V 0.2")
        self.assertEqual(app.ser.packets, [b"V 0.2\r\n"])
        self.assertIn(">> V 0.2", app.logs)

    def test_usb_keyboard_has_no_bluetooth_prefix(self):
        app = self.app("USB")
        app._keys = {"w", "a"}
        app._joy_send()
        self.assertEqual(app.ser.packets, [b"J 0.300 1.000\r\n"])

    def test_usb_directions_are_commands_not_raw_bytes(self):
        expected = {0x41: "0.300 0.000", 0x42: "-0.300 0.000",
                    0x43: "0.180 1.000", 0x44: "0.180 -1.000",
                    0x45: "0.300 1.000", 0x46: "0.300 -1.000",
                    0x47: "-0.180 1.000", 0x48: "-0.180 -1.000"}
        for code, target in expected.items():
            with self.subTest(code=code):
                app = self.app("USB")
                app.send_raw(code)
                self.assertEqual(app.ser.packets, [("J " + target + "\r\n").encode("ascii")])
        app = self.app("USB")
        app.send_raw(0x5A)
        self.assertEqual(app.ser.packets, [b"S\r\n"])

    def test_bluetooth_protocol_preserved(self):
        app = self.app("Bluetooth")
        app.send("V 0.2")
        app.send_silent("J 0.3 0")
        app.send_raw(0x41)
        self.assertEqual(app.ser.packets, [b"!V 0.2\r\n", b"!J 0.3 0\r\n", b"A"])

    def test_profiles_match_firmware(self):
        self.assertEqual(m.CONNECTION_BAUD, {"USB": 115200, "Bluetooth": 9600})

    def test_usb_rejects_bluetooth_telemetry(self):
        app = self.app("USB")
        app.toggle_telemetry()
        self.assertEqual(app.ser.packets, [])
        self.assertTrue(any("USART1" in text for text in app.logs))

if __name__ == "__main__": unittest.main()
