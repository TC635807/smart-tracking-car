import importlib.util
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch
import unittest
spec=importlib.util.spec_from_file_location("controls",Path(__file__).resolve().parents[1]/"bt_control.py")
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
class Value:
    def __init__(self,v):self.v=v
    def get(self):return self.v
    def set(self,v):self.v=v
class ControlsTests(unittest.TestCase):
    def app(self):
        a=m.App.__new__(m.App);a.root=Mock();a.root.focus_get.return_value=a.root
        a._keys=set();a._joy_after=None;a._repeat_after=None;a._repeat_code=None
        a.ser=None;a.connection_mode="Bluetooth";a.keyboard_label=Mock();a._append_log=Mock();a.send=Mock();a.send_silent=Mock()
        return a
    def test_capital_w_and_arrow_keys(self):
        a=self.app();a._on_key_press(SimpleNamespace(keysym="W",keycode=87))
        self.assertEqual(a._keys,{"w"})
        a._on_key_press(SimpleNamespace(keysym="Left",keycode=37))
        self.assertEqual(a._keys,{"w","a"});a._joy_send()
        a.send_silent.assert_called_with("J 0.300 1.000")
        a._on_key_release(SimpleNamespace(keysym="W",keycode=87));self.assertEqual(a._keys,{"a"})
    def test_take_keyboard_clears_entry_focus(self):
        a=self.app();a.take_keyboard();a.root.focus_set.assert_called_once()
    def test_focus_loss_stops(self):
        a=self.app();a._keys={"w"};a.root.focus_get.return_value=None
        a._check_keyboard_focus();self.assertFalse(a._keys);a.send.assert_called_with("S")
    def test_editing_entry_does_not_move(self):
        a=self.app();entry=Mock(spec=m.ttk.Entry);a.root.focus_get.return_value=entry
        a._on_key_press(SimpleNamespace(keysym="w",keycode=87));self.assertFalse(a._keys)
    def test_pid_send_and_readback(self):
        a=self.app();a.pid_vars={"L":[Value("2"),Value("0.1"),Value("0.02")],"R":[Value("") for _ in range(3)]};a.pid_status=Mock()
        a.send_pid("L");a.send.assert_called_once_with("K L 2 0.1 0.02")
        a._handle_text_line("[PIDCFG R] kp=1.5 ki=0.05 kd=0.01")
        self.assertEqual([v.get() for v in a.pid_vars["R"]],["1.5","0.05","0.01"])
    def test_pid_mode_send_and_readback(self):
        a=self.app();a.pid_mode=Value("incremental");a.pid_status=Mock()
        a.pid_vars={"R":[Value("unsent") for _ in range(3)]}
        a.send_pid_mode();a.send.assert_called_once_with("M incremental")
        a._handle_text_line("[PIDMODE] position")
        self.assertEqual(a.pid_mode.get(),"position")
        self.assertEqual([v.get() for v in a.pid_vars["R"]],["unsent"]*3)

    def test_invalid_pid_never_sent(self):
        a=self.app();a.pid_vars={"L":[Value("nan"),Value("0"),Value("0")]};a.pid_status=Mock()
        with patch.object(m.messagebox,"showerror") as error:a.send_pid("L");error.assert_called_once()
        a.send.assert_not_called()
    def test_parser_emits_complete_text_without_next_packet(self):
        texts=[];parser=m.FrameParser(lambda f:None,texts.append)
        parser.feed(b"[PIDCFG L] kp=1 ki=0 kd=0\r\n")
        self.assertEqual(b"".join(texts),b"[PIDCFG L] kp=1 ki=0 kd=0\r\n")
    def test_q_d_fragmented_replies_reach_log(self):
        import queue
        a=self.app();a.rx_queue=queue.Queue();a._text_pending="";a._draw_plot=Mock()
        parser=m.FrameParser(lambda f:None,a._bg_text)
        payload=b"CHS v=0.000 w=0.000\r\n[PID0] kp=1 ki=0 kd=0\r\n[PID1] kp=1 ki=0 kd=0\r\n"
        for offset in range(0,len(payload),7):parser.feed(payload[offset:offset+7])
        a._poll()
        for line in payload.decode().splitlines():a._append_log.assert_any_call(line)
        self.assertEqual(a._text_pending,"")

    def test_split_newline_is_not_dropped_by_background_callback(self):
        import queue
        a=m.App.__new__(m.App);a.rx_queue=queue.Queue()
        parser=m.FrameParser(lambda f:None,a._bg_text)
        parser.feed(b"[PIDCFG L] kp=1 ki=0 kd=0")
        parser.feed(b"\r\n")
        received=""
        while not a.rx_queue.empty(): received+=a.rx_queue.get_nowait()[1]
        self.assertEqual(received,"[PIDCFG L] kp=1 ki=0 kd=0\r\n")

    def test_parser_keeps_split_binary_header(self):
        texts=[];frames=[];parser=m.FrameParser(frames.append,texts.append)
        parser.feed(b"OK\r\n\xaa");parser.feed(b"\x55\x01\x00\x01")
        self.assertEqual(b"".join(texts),b"OK\r\n");self.assertEqual(frames,[b"\xaa\x55\x01\x00\x01"])
if __name__=="__main__":unittest.main()
