"""The shell refuse list (stage-336): Device.shell() refuses the I-40, G-330
and I-90 lines before any byte goes to the unit, for the library and the CLI.

A Device on a small fake link that records every byte written (the
test_calbackup.py pattern, no C shim, so it also runs on Windows)."""
from __future__ import annotations

import io
import os
import sys
import unittest
from contextlib import redirect_stderr, redirect_stdout
from unittest import mock

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from openscope import cli  # noqa: E402
from openscope.device import (Device, DeviceError, SHELL_REFUSED,  # noqa: E402
                              ShellRefused, shell_refusal)

REFUSED = ("cal restore", "mem write 0x20000000 0", "MEM  Write 0x20000000 0", "fpga configbb",
           "fpga reinit 0 100 600 c9", "mem read 0x08006000 65")
ALLOWED = ("mem read 0x08006000 64", "fpga reinit", "fpga reinit 0 100 600 f1", "version")
LINK_LOSS_WORDS = ("port lost", "reconnect")    # GUI worker.py link_lost() reads these


class FakeClock:
    """Replaces `time` in device.py: each look moves it 20 ms (no real waits)."""

    def __init__(self):
        self.t = 1000.0

    def monotonic(self):
        self.t += 0.02
        return self.t

    def sleep(self, s):
        self.t += s


class RecordingLink:
    """Link stand-in: keeps every byte written, answers a shell line with its
    echo, one line of text and the prompt. No binary protocol reply."""

    port = "FAKE9"
    is_open = True

    def __init__(self):
        self.written = bytearray()
        self.lines = []
        self.rx = bytearray()
        self._line = bytearray()

    def write(self, data):
        self.written += data
        for b in data:
            if b == 0x0D:
                line = self._line.decode()
                self._line.clear()
                self.lines.append(line)
                self.rx += line.encode() + b"\r\nok " + line.encode() + b"\r\n> "
            else:
                self._line.append(b)

    def read(self, n=4096):
        out = bytes(self.rx[:n])
        del self.rx[:n]
        return out

    def drain(self, quiet=0.15, max_wait=1.5):
        return self.read(1 << 24)

    def discard_input(self):
        self.rx.clear()

    def reopen(self):
        pass

    def close(self):
        pass


class Base(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        p = mock.patch("openscope.device.time", self.clock)
        p.start()
        self.addCleanup(p.stop)
        self.link = RecordingLink()
        self.dev = Device(self.link, timeout=0.3, sleep=self.clock.sleep)


class TestRefusal(Base):
    def test_refused_lines_send_nothing(self):
        for line in REFUSED:
            with self.subTest(line=line):
                before = len(self.link.written)
                with self.assertRaises(ShellRefused) as cm:
                    self.dev.shell(line)
                msg = str(cm.exception)
                self.assertIn(f"refused: '{line}' is never sent to the unit", msg)
                self.assertTrue(msg.endswith("nothing was sent"), msg)
                self.assertEqual(len(self.link.written) - before, 0, line)
        print(f"\n  {len(REFUSED)} refused lines, {len(self.link.written)} bytes to the link")
        self.assertEqual(self.link.written, b"")

    def test_refused_before_the_version_check(self):
        """An unverified Device (after a reconnect) would send STATUS first: a
        refused line must not even cause that."""
        self.dev._verified = False
        for line in REFUSED:
            with self.assertRaises(ShellRefused):
                self.dev.shell(line)
        self.assertEqual(self.link.written, b"")

    def test_refusal_is_a_device_error_without_link_loss_words(self):
        for line in REFUSED:
            with self.assertRaises(DeviceError) as cm:
                self.dev.shell(line)
            low = str(cm.exception).lower()
            for w in LINK_LOSS_WORDS:
                self.assertNotIn(w, low, line)

    def test_allowed_lines_reach_the_link(self):
        for line in ALLOWED:
            with self.subTest(line=line):
                self.assertEqual(self.dev.shell(line), "ok " + line)
        self.assertEqual(self.link.lines, list(ALLOWED))


class TestRule(unittest.TestCase):
    def test_list(self):
        self.assertEqual(SHELL_REFUSED, ("cal restore", "mem write", "fpga configbb"))

    def test_matching_is_wide(self):
        for line in ("cal restore", "CAL RESTORE a CONFIRM", "  cal\trestore  ", "mem write",
                     "Mem Write 0x08006000 0", "fpga configbb 3", "FPGA  ConfigBB",
                     "fpga reinit a1", "fpga reinit 0 100 600 E15", "fpga reinit 2 f c9 k",
                     "mem read 0x20000000 65", "mem read 0x20000000 0x41", "mem read 0x0 1000",
                     "mem read 0x20000000 -1"):
            self.assertIsNotNone(shell_refusal(line), line)

    def test_neighbours_stay_allowed(self):
        for line in ("cal status", "cal backup", "cal restorex", "mem writes", "mem read",
                     "mem read 0x08006000", "mem read 0x08006000 64", "mem read 0x08006000 0x40",
                     "mem read 0x08006000 four", "fpga reinit", "fpga reinit 7 0 0",
                     "fpga reinit 0 100 600 f1 u1 k s2 tc pe rl", "fpga reinit 0 100 600 a",
                     "fpga configbbx", "fpga config", "fwstat", "fwload 1 2", "version", ""):
            self.assertIsNone(shell_refusal(line), line)


class TestCli(Base):
    def test_cli_shell_refusal_is_exit_2(self):
        err, out = io.StringIO(), io.StringIO()
        with mock.patch.object(cli.Device, "open", return_value=self.dev), \
                redirect_stderr(err), redirect_stdout(out):
            rc = cli.main(["shell", "mem", "write", "0x20000000", "0"])
        self.assertEqual(rc, cli.EXIT_DEVICE_ERROR)
        self.assertEqual(rc, 2)
        self.assertIn("refused: 'mem write 0x20000000 0' is never sent to the unit", err.getvalue())
        self.assertEqual(self.link.written, b"")


if __name__ == "__main__":
    unittest.main(verbosity=2)
