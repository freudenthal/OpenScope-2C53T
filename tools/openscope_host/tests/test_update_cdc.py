"""Stage-320: update path D (fwload + fwapply over the USB port) without
hardware: a fake fw_loader on the fake unit of test_update.py, which talks
the shell text of usb_debug.c (cmd_fwload, fwl_print_status, cmd_fwapply)."""
from __future__ import annotations

import io
import json
import os
import shutil
import sys
import tempfile
import unittest
import zlib
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path
from unittest import mock

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from openscope import calbackup as cb  # noqa: E402
from openscope import cli, fwload, proto  # noqa: E402
from openscope import update as up  # noqa: E402
from openscope.device import Cancelled, Device, Timeout  # noqa: E402
from openscope.link import NoDevice  # noqa: E402

import test_calbackup as tcb  # noqa: E402
import test_update as tu  # noqa: E402

COMPLETED = "completed (code 170), page 0x080A9800, flash sts 0x0000"
NO_RECORD = "no record since power-up (none, or the board lost power)"
# What unit #1 printed for `fwstat` on 2026-11-27 (stage-320 step 6).
REAL_FWSTAT = ("fwload: IDLE slot=a 0/0 crc=00000000 err=none\r\n"
               "cache:  A=569460/81D537E4 B=556120/E275235E\r\n"
               "last install: no record since power-up (none, or the board lost power)\r\n")


class CdcUnit(tu.UpdUnit):
    """UpdUnit plus fw_loader: slot checks, raw intake, verdict, fwstat,
    fwapply. A slot in `refuse` is refused like stage-167's blank check."""

    def __init__(self, **kw):
        super().__init__(**kw)
        self.ident = proto.Identity(tcb.UID, 5, "guest-coldtrace", "9fa1d98", proto.ID_FLAG_SAFE_INSTALLER)
        self.refuse = set()
        self.intake = None                  # [slot, size, crc, bytearray]
        self.state, self.slot, self.got, self.exp, self.crc, self.err = "IDLE", "a", 0, 0, 0, "none"
        self.cache = {"a": (0, 0), "b": (556120, 0xE275235E)}
        self.staged = {}                    # slot -> bytes
        self.last = NO_RECORD
        self.applied = []                   # the slot each fwapply installed
        self.corrupt_byte = None            # flip this offset of the intake (a bad CRC)
        self.stop_after = None              # the loader errors after this many bytes
        self.refuse_apply = False
        self.verdict = None                 # the status block after the last byte, sent late:
        self.verdict_reads = 0              # the unit checks the slot CRC at rest first (~1.5 s)

    def status_block(self) -> str:
        return ("fwload: %s slot=%s %d/%d crc=%08X err=%s\r\ncache:  A=%d/%08X B=%d/%08X\r\n"
                "last install: %s\r\n" % (self.state, self.slot, self.got, self.exp, self.crc, self.err,
                                          *self.cache["a"], *self.cache["b"], self.last))

    def _reply(self, line):
        p = line.split()
        if p[:1] == ["fwload"] and len(p) == 4:
            size, crc, slot = int(p[1]), int(p[2], 16), p[3]
            if slot in self.refuse:
                base = fwload.SLOT_ADDR[slot]
                return ("fwload: REFUSED slot %s (W25Q 0x%06X): byte at offset 0x8A000 (0x%06X) is not "
                        "0xFF and the slot has no FWC1/FWCP manifest; nothing erased\r\n"
                        % (slot, base, base + 0x8A000) + self.status_block()).encode()
            self.intake = [slot, size, crc, bytearray()]
            self.state, self.slot, self.got, self.exp, self.crc, self.err = "RECEIVING", slot, 0, size, crc, "none"
            return b"GO %d bytes to slot %s, crc %08X expected\r\n" % (size, slot.encode(), crc)
        if line == "fwstat":
            return self.status_block().encode()
        if line == "fwapply":
            if self.state != "STAGED" or self.refuse_apply:
                return ("nothing staged — fwload first (or fwswap a|b)\r\n" + self.status_block()).encode()
            self.applied.append(self.slot)
            return (b"applying: erase+program+verify from RAM, then SYSTEM RESET\r\ninto the new image "
                    b"(a clean boot, not a jump). this port\r\ndrops now. keep USB attached \xe2\x80\x94 it "
                    b"carries the rail through\r\nthe reset. recovery = hold MENU through a pinhole reset\r\n"
                    b"(IAP), not MENU+Power.\r\n")
        return super()._reply(line)

    def _answer_frame(self, cmd):
        if not self.binary:                 # a shell-only image (release v0.4.1)
            self.frames.append(cmd)
            return
        super()._answer_frame(cmd)

    def read(self, n=4096):
        if self.verdict is not None and not self.rx:
            if self.verdict_reads:
                self.verdict_reads -= 1
            else:
                self.rx += self.verdict
                self.verdict = None
        return super().read(n)

    def write(self, data):
        if self.intake is None:
            return super().write(data)
        slot, size, crc, buf = self.intake
        buf += data
        self.got = len(buf)
        if self.stop_after is not None and len(buf) >= self.stop_after:
            self.intake, self.state, self.err = None, "ERROR", "spi"
            self.rx += self.status_block().encode()
            return
        if len(buf) >= size:
            img = bytearray(buf[:size])
            if self.corrupt_byte is not None:
                img[self.corrupt_byte] ^= 0xFF
            self.intake = None
            if zlib.crc32(bytes(img)) & 0xFFFFFFFF != crc:
                self.state, self.err = "ERROR", "crc"
            else:
                self.state = "STAGED"
                self.staged[slot] = bytes(img)
                self.cache[slot] = (size, crc)
            self.verdict, self.verdict_reads = self.status_block().encode(), 3
        elif (len(buf) >> 16) != ((len(buf) - len(data)) >> 16):
            self.rx += b"..%dK\r\n" % (len(buf) >> 10)


class CdcBench(tu.Bench):
    """After fwapply the port stays listed for `stay` polls (the install),
    is gone for `gone` polls (the reset), then comes back with the new
    image and the breadcrumb `completed`."""

    def __init__(self, tmp, unit, clock):
        super().__init__(tmp, unit, clock)
        self.user_enters = False
        self.new_ident = proto.Identity(tcb.UID, 5, "guest-coldtrace", tu.NEW_REV, 1)
        self.stay, self.gone = 2, 3
        self.never_gone = False
        self.never_back = False
        self.breadcrumb = COMPLETED
        self._polls = 0
        self._seen = 0

    def open_backup(self, port):
        """calbackup.open_for_backup(): the shell-only fallback."""
        try:
            return self.open_device(port)
        except (Timeout, proto.ProtocolError):
            return Device(self.unit, timeout=0.3, sleep=self.clock.sleep)

    def hooks(self):
        h = super().hooks()
        h.open_backup = self.open_backup
        return h

    def ports(self):
        if len(self.unit.applied) > self._seen:
            self._polls += 1
            if self.never_gone or self._polls <= self.stay:
                return [("FAKE7", tu.SERIAL)]
            if self.never_back or self._polls <= self.stay + self.gone:
                return []
            self._seen = len(self.unit.applied)
            self._polls = 0
            u = self.unit                           # the reset into the new image
            u.fw, u.ident = self.new_fw, self.new_ident
            u.state, u.got, u.exp, u.crc, u.err = "IDLE", 0, 0, 0, "none"
            u.last = self.breadcrumb
        return super().ports()


class CdcCase(unittest.TestCase):
    def setUp(self):
        self.clock = tcb.FakeClock()
        for target in ("openscope.device.time", "openscope.fwload.time"):
            p = mock.patch(target, self.clock)
            p.start()
            self.addCleanup(p.stop)
        self.tmp = Path(tempfile.mkdtemp(prefix="update-cdc-"))
        self.addCleanup(shutil.rmtree, self.tmp, True)
        self.unit = CdcUnit()
        self.bench = CdcBench(self.tmp, self.unit, self.clock)
        self.img = tu.make_image(size=70000)            # > one 64 KB progress step
        self.m = tu.manifest_for(self.img, api_level=5)
        self.root = self.tmp / "backups"

    def run_update(self, **kw):
        kw.setdefault("backup_root", self.root)
        return up.run_update(kw.pop("data", self.img), kw.pop("manifest", self.m),
                             kw.pop("name", "guest-coldtrace-abc1234.bin"),
                             report=self.bench.report, hooks=self.bench.hooks(), **kw)

    def fw_lines(self):
        return [line for line in self.unit.lines if line.split()[:1] in (["fwload"], ["fwapply"], ["fwswap"])]

    def assert_only_allowed_lines(self):
        """Read-only backup lines, fwstat, one fwload per slot tried, fwapply:
        never `cal restore`, `mem write` or `fwswap` (I-40)."""
        for line in self.unit.lines:
            ok = (any(line == c or line.startswith(c + " ") for c in cb.ALLOWED)
                  or line in ("fwstat", "fwapply") or line.startswith("fwload "))
            self.assertTrue(ok, line)


class TestPathD(CdcCase):
    def test_happy_path_over_usb(self):
        r = self.run_update()
        self.assertTrue(r.ok, r.problems)
        self.assertEqual((r.path, r.slot), ("D", "b"))
        self.assertEqual(self.unit.staged["b"], self.img)
        self.assertEqual(self.unit.applied, ["b"])
        self.assertFalse(self.bench.copied())                       # the IAP drive was not used
        log = json.loads(r.log.read_text())
        self.assertEqual([s["step"] for s in log["steps"]], list(up.PATH_STEPS["D"]))
        self.assertEqual(log["path"], "D")
        self.assertEqual(log["path_choice"]["chosen"], "D")
        self.assertEqual(log["stage"]["crc32"], "%08X" % (zlib.crc32(self.img) & 0xFFFFFFFF))
        self.assertEqual(log["breadcrumb"], COMPLETED)
        self.assertTrue(log["compare"]["block_equal"])
        self.assertEqual(r.before_backup.parent, r.after_backup.parent)
        self.assertEqual(self.fw_lines(), [f"fwload {len(self.img)} %08X b" % (zlib.crc32(self.img) & 0xFFFFFFFF),
                                           "fwapply"])
        self.assert_only_allowed_lines()
        prog = [e for e in self.bench.events if e.kind == "progress" and e.step == "stage"]
        self.assertEqual((prog[0].done, prog[-1].done, prog[-1].total), (0, len(self.img), len(self.img)))
        self.assertEqual([e.step for e in self.bench.events if e.kind == "wait"], ["apply"])

    def test_backup_comes_before_any_fwload(self):
        """The backup gate of stages 195/200 applies to path D too."""
        self.unit.status_crc = 0x12345678           # backup fails its `cal status` check
        with self.assertRaisesRegex(up.Refused, "backup failed"):
            self.run_update()
        self.assertEqual(self.fw_lines(), [])

    def test_no_usb_power_refused_before_fwload(self):
        self.unit.flags, self.unit.pct = 0, 20
        with self.assertRaisesRegex(up.Refused, "no USB power"):
            self.run_update()
        self.assertEqual(self.fw_lines(), [])

    def test_refused_slot_b_then_slot_a(self):
        """G-450: the unit refuses slot B (nothing erased); slot A is used."""
        self.unit.refuse = {"b"}
        r = self.run_update()
        self.assertTrue(r.ok, r.problems)
        self.assertEqual(r.slot, "a")
        self.assertEqual(self.unit.applied, ["a"])
        self.assertEqual([line.split()[-1] for line in self.fw_lines() if line.startswith("fwload")], ["b", "a"])
        info = [e.text for e in self.bench.events if e.kind == "info"]
        self.assertTrue(any("slot b refused, nothing erased" in t and "0xE8A000" in t for t in info), info)

    def test_both_slots_refused(self):
        self.unit.refuse = {"a", "b"}
        with self.assertRaisesRegex(up.Refused, "no W25Q slot is free") as c:
            self.run_update()
        self.assertFalse(c.exception.copied)
        self.assertNotIn("fwapply", self.fw_lines())
        self.assertIn("--path iap", str(c.exception))
        self.assertIsNotNone(c.exception.log)

    def test_bad_crc_is_not_applied(self):
        self.unit.corrupt_byte = 100
        with self.assertRaisesRegex(up.UpdateError, "staging into slot b failed") as c:
            self.run_update()
        self.assertFalse(c.exception.copied)
        self.assertNotIn("fwapply", self.fw_lines())
        self.assertEqual(self.unit.applied, [])

    def test_loader_error_mid_stream_stops_the_stream(self):
        self.unit.stop_after = 8192
        with self.assertRaisesRegex(up.UpdateError, "stopped the transfer") as c:
            self.run_update()
        self.assertFalse(c.exception.copied)
        self.assertNotIn("fwapply", self.fw_lines())

    def test_cancel_while_staging(self):
        calls = {"n": 0}

        def cancel():
            calls["n"] += 1
            return calls["n"] > 20                  # some way into the stream
        with self.assertRaises(Cancelled):
            self.run_update(cancel=cancel)
        self.assertNotIn("fwapply", self.fw_lines())
        self.assertEqual(self.unit.applied, [])

    def test_fwapply_refused_by_the_unit(self):
        self.unit.refuse_apply = True
        with self.assertRaisesRegex(up.UpdateError, "nothing staged") as c:
            self.run_update()
        self.assertFalse(c.exception.copied)

    def test_port_never_goes(self):
        self.bench.never_gone = True
        with self.assertRaisesRegex(up.UpdateError, "did not go") as c:
            self.run_update()
        self.assertTrue(c.exception.copied)
        self.assertIn("pinhole", str(c.exception))

    def test_port_never_comes_back(self):
        self.bench.never_back = True
        with self.assertRaisesRegex(up.UpdateError, "no OpenScope port") as c:
            self.run_update()
        self.assertTrue(c.exception.copied)

    def test_breadcrumb_not_completed_is_a_problem(self):
        self.bench.breadcrumb = "started, no exit recorded (code 1), page 0x08007000, flash sts 0x0000"
        r = self.run_update()
        self.assertFalse(r.ok)
        self.assertTrue(any("not 'completed'" in p for p in r.problems), r.problems)

    def test_wrong_build_after_install_is_a_problem(self):
        self.bench.new_fw = tu.OLD_FW.encode()      # the unit came back on the old image
        r = self.run_update()
        self.assertFalse(r.ok)
        self.assertTrue(any("firmware text" in p for p in r.problems), r.problems)

    def test_no_manifest_compares_the_image_text(self):
        r = self.run_update(manifest=None, allow_unlisted=True)
        self.assertTrue(r.ok, r.problems)
        self.bench.new_fw = b"OpenScope Nov 26 2026 10:00:00 other00"
        self.unit.fw, self.unit.ident = tu.OLD_FW.encode(), proto.Identity(tcb.UID, 5, "guest-coldtrace",
                                                                           "9fa1d98", 1)
        r = self.run_update(manifest=None, allow_unlisted=True)
        self.assertFalse(r.ok)
        self.assertTrue(any("is not the image's" in p for p in r.problems), r.problems)

    def test_odd_image_is_padded(self):
        img = tu.make_image(size=4097)
        r = self.run_update(data=img, manifest=None, allow_unlisted=True)
        self.assertTrue(r.ok, r.problems)
        self.assertEqual(self.unit.staged["b"], img + b"\xff")


class TestPathChoice(CdcCase):
    def test_auto_without_the_flag_uses_the_iap_drive(self):
        for flags in (None, 0):
            with self.subTest(flags=flags):
                self.setUp()
                self.unit.ident = proto.Identity(tcb.UID, 4, "guest-coldtrace", "a97a9ae", flags)
                self.bench.user_enters = True
                r = self.run_update()
                self.assertTrue(r.ok, r.problems)
                self.assertEqual(r.path, "A")
                self.assertTrue(self.bench.copied())
                self.assertEqual(self.fw_lines(), [])
                log = json.loads(r.log.read_text())
                self.assertEqual(log["path_choice"]["chosen"], "A")

    def test_cdc_without_the_flag_is_refused_before_the_backup(self):
        self.unit.ident = proto.Identity(tcb.UID, 4, "guest-coldtrace", "a97a9ae")
        with self.assertRaisesRegex(up.Refused, "no update over USB.*--path iap"):
            self.run_update(path="cdc")
        self.assertEqual(self.fw_lines(), [])
        self.assertFalse(self.root.exists() and any(self.root.iterdir()))   # no backup was made
        self.assertFalse(self.bench.copied())

    def test_cdc_on_a_shell_only_image_is_refused(self):
        self.unit.binary = False
        with self.assertRaisesRegex(up.Refused, "shell only"):
            self.run_update(path="cdc")
        self.assertEqual(self.fw_lines(), [])

    def test_iap_with_the_flag_uses_the_iap_drive(self):
        self.bench.user_enters = True
        r = self.run_update(path="iap")
        self.assertTrue(r.ok, r.problems)
        self.assertEqual(r.path, "A")
        self.assertEqual(self.fw_lines(), [])

    def test_cdc_with_no_port(self):
        self.bench.state = "off"
        with self.assertRaisesRegex(NoDevice, "--path iap"):
            self.run_update(path="cdc")

    def test_bad_path_name(self):
        with self.assertRaises(ValueError):
            self.run_update(path="usb")

    def test_cli_path_option(self):
        p = cli.build_parser()
        self.assertEqual(p.parse_args(["update", "--image", "x.bin"]).path, "auto")
        self.assertEqual(p.parse_args(["update", "--image", "x.bin", "--path", "cdc"]).path, "cdc")
        with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            p.parse_args(["update", "--image", "x.bin", "--path", "usb"])

    def test_cli_passes_the_path(self):
        img = self.tmp / "guest-coldtrace-abc1234.bin"
        img.write_bytes(self.img)
        seen = {}

        def fake_run(data, m, name, **kw):
            seen.update(kw)
            raise up.Refused("stop here")
        out, err = io.StringIO(), io.StringIO()
        with mock.patch.object(up, "run_update", fake_run), redirect_stdout(out), redirect_stderr(err):
            rc = cli.main(["update", "--image", str(img), "--allow-unlisted", "--path", "cdc"])
        self.assertNotEqual(rc, 0)
        self.assertEqual(seen["path"], "cdc")


class TestFwstatParse(unittest.TestCase):
    def test_real_unit_text(self):
        st = fwload.parse_fwstat(REAL_FWSTAT)
        self.assertEqual((st.state, st.slot, st.received, st.expected, st.error), ("IDLE", "a", 0, 0, "none"))
        self.assertEqual(st.cache, {"a": (569460, 0x81D537E4), "b": (556120, 0xE275235E)})
        self.assertIsNone(st.last_install)
        self.assertFalse(st.install_completed)

    def test_staged_and_completed(self):
        text = ("fwload: STAGED slot=b 667232/667232 crc=B204B50D err=none\r\n"
                "cache:  A=0/00000000 B=667232/B204B50D\r\n"
                "last install: " + COMPLETED + "\r\n")
        st = fwload.parse_fwstat(text)
        self.assertEqual((st.state, st.slot, st.crc), ("STAGED", "b", 0xB204B50D))
        self.assertTrue(st.install_completed)
        self.assertEqual(st.last_install, COMPLETED)

    def test_garbage_raises(self):
        with self.assertRaises(fwload.LoadError):
            fwload.parse_fwstat("Unknown command\r\n")

    def test_size_limit_and_slot_name(self):
        with self.assertRaises(ValueError):
            fwload.stage(None, b"\x00" * (fwload.MAX_IMAGE + 2), "b")
        with self.assertRaises(ValueError):
            fwload.stage(None, b"\x00" * 16, "c")
        self.assertEqual(fwload.MAX_IMAGE, 0x100000 - 0x1000)

    def test_firmware_texts_match(self):
        """The strings this module keys on are in usb_debug.c."""
        src = (Path(__file__).resolve().parents[3] / "firmware" / "src" / "drivers" / "usb_debug.c"
               ).read_text(encoding="utf-8")
        for needle in ('"fwload: %s slot=%c %lu/%lu crc=%08lX err=%s\\r\\n"',
                       '"cache:  A=%lu/%08lX B=%lu/%08lX\\r\\n"',
                       '"last install: %s (code %u)%s, page 0x%08lX, flash sts 0x%04X\\r\\n"',
                       '"GO %lu bytes to slot %c, crc %08lX expected\\r\\n"',
                       '"fwload: REFUSED slot %c (W25Q 0x%06lX): byte at offset "',
                       '"nothing staged',
                       '"(IAP), not MENU+Power.\\r\\n"'):
            self.assertIn(needle, src)


if __name__ == "__main__":
    unittest.main()
