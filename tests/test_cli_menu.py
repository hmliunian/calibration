from __future__ import annotations

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from airbot_calib.cli.menu import _format_host_prompt, _normalize_host_input


class HostInputTest(unittest.TestCase):
    def test_ipv4_default_accepts_last_octet(self) -> None:
        self.assertIn("可只输入最后三位如 203", _format_host_prompt("192.168.25.203"))
        self.assertEqual(_normalize_host_input("203", "192.168.25.203"), "192.168.25.203")
        self.assertEqual(_normalize_host_input(" 204 ", "192.168.25.203"), "192.168.25.204")
        self.assertEqual(
            _normalize_host_input("192.168.25.205", "192.168.25.203"),
            "192.168.25.205",
        )

    def test_invalid_last_octet_is_rejected(self) -> None:
        with self.assertRaises(ValueError):
            _normalize_host_input("300", "192.168.25.203")

    def test_non_ipv4_default_keeps_original_input(self) -> None:
        self.assertEqual(_format_host_prompt("localhost"), "  host/IP (默认 localhost): ")
        self.assertEqual(_normalize_host_input("203", "localhost"), "203")


if __name__ == "__main__":
    unittest.main()
