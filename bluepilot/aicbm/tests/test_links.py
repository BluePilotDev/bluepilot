"""The USB CAN adapter: frames, buttons, and reading it."""
from __future__ import annotations

import os
import pty
import unittest
from bluepilot.aicbm.buttons import ADDR_083
from bluepilot.aicbm.links import (
    SLCAN_MAX_BUF_BYTES,
    SlcanDisconnectedError,
    SlcanHs2Link,
    build_083_tx_payload,
    detect_physical_buttons,
    format_slcan_tx,
    parse_slcan_line,
)


class TestMaverick083Encoding(unittest.TestCase):
    def test_verified_2025_maverick_button_frames(self) -> None:
        idle = bytes.fromhex("00e0000002980000")
        self.assertEqual(detect_physical_buttons(idle), [])
        expected = {
            "set_inc":    "00e0000802980000",
            "set_dec":    "00e0001002980000",
            "res":        "00e0000202980000",
            "cancel":     "00e1000002980000",
            "gap_toggle": "00e0000003980000",
            "btn_on_off": "00e0000042980000",
            "tja_toggle": "00e0000002990000",
        }
        for name, hex_str in expected.items():
            built = build_083_tx_payload(idle, name)
            self.assertEqual(built.hex(), hex_str, name)
            self.assertIn(name, detect_physical_buttons(built))
            wire = format_slcan_tx(ADDR_083, built)
            self.assertEqual(parse_slcan_line(wire.strip()), (ADDR_083, built))


class TestAdapterReads(unittest.TestCase):
    def test_slcan_poll_drains_frames_caps_buffer_and_raises_on_eof(self):
        r_fd, w_fd = os.pipe()
        os.set_blocking(r_fd, False)
        link = SlcanHs2Link("/dev/null", dry_run=True)
        link.fd = r_fd
        try:
            idle = bytes.fromhex("00e0000002980000")
            set_inc = build_083_tx_payload(idle, "set_inc")
            os.write(w_fd, format_slcan_tx(ADDR_083, idle) + format_slcan_tx(ADDR_083, set_inc))
            hits = link.poll(timeout_s=0.05)
            self.assertEqual(link.rx_083_count, 2)
            self.assertEqual(link.last_083, idle)
            self.assertEqual(hits, ["set_inc"])

            # Unbounded garbage without CR/LF is capped at SLCAN_MAX_BUF_BYTES
            os.write(w_fd, b"X" * (SLCAN_MAX_BUF_BYTES + 4096))
            link.poll(timeout_s=0.05)
            self.assertLessEqual(len(link._buf), SLCAN_MAX_BUF_BYTES)

            # Writer closes -> EOF raises SlcanDisconnectedError instead of busy-spinning
            os.close(w_fd)
            w_fd = -1
            with self.assertRaises(SlcanDisconnectedError):
                link.poll(timeout_s=0.05)
        finally:
            if w_fd != -1:
                os.close(w_fd)
            os.close(r_fd)
            link.fd = None

    def test_slcan_poll_handles_real_pty_vmin0_without_false_eof(self):
        import termios
        master_fd, slave_fd = pty.openpty()
        os.set_blocking(slave_fd, False)
        attrs = termios.tcgetattr(slave_fd)
        attrs[3] = 0
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(slave_fd, termios.TCSANOW, attrs)
        link = SlcanHs2Link("/dev/null", dry_run=True)
        link.fd = slave_fd
        try:
            idle = bytes.fromhex("00e0000002980000")
            os.write(master_fd, format_slcan_tx(ADDR_083, idle))
            hits = link.poll(timeout_s=0.1)
            self.assertEqual(hits, [])
            self.assertEqual(link.rx_083_count, 1)
            self.assertEqual(link.last_083, idle)
        finally:
            os.close(master_fd)
            os.close(slave_fd)
            link.fd = None


if __name__ == "__main__":
    unittest.main()
