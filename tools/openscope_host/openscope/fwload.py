"""Host half of the firmware's fw_loader (stage-320, update path D).

The shell commands (firmware/src/drivers/usb_debug.c, fw_loader.c):

  fwload <size> <crc32 hex> a|b
      The unit checks the slot first (stage-167): each byte of the span that
      it would erase must be 0xFF or inside an earlier staging of ours (FWC1
      or FWCP marker). Else "fwload: REFUSED slot b (W25Q 0xE00000): ..." and
      nothing is erased. Accepted: "GO <size> bytes to slot b, crc ... expected",
      then exactly <size> raw bytes. The unit erases sector by sector as data
      arrives, checks the CRC of the slot at rest, writes the manifest last and
      prints the status block: "fwload: STAGED ..." (or "fwload: ERROR ...").
      3 s with no data ends the transfer with an error.
  fwstat
      Read only: the status block (state, slot, bytes, CRC, error, both cache
      slots, the breadcrumb of the last install since power-up).
  fwapply
      Installs the staged slot with the RAM installer of the RUNNING image and
      resets. The port drops. Only an image whose DESCRIPTION section 7 flags
      bit 0 is set may get this command (update.py checks it).

Slots: A = W25Q 0xD00000, B = 0xE00000, 1 MB each, inside the stock FAT
volume "2:". This module writes nothing but these three commands and the
image bytes.
"""
from __future__ import annotations

import re
import time
import zlib
from dataclasses import dataclass, field
from typing import Callable, Dict, Optional, Tuple

from .device import Cancelled, Device, DeviceError

SLOT_ADDR = {"a": 0xD00000, "b": 0xE00000}
SLOT_BYTES = 0x100000
MANIFEST_BYTES = 0x1000            # the first sector of a slot holds the FWC1 manifest
MAX_IMAGE = SLOT_BYTES - MANIFEST_BYTES
DEFAULT_SLOTS = ("b", "a")         # B first ("the other firmware"); A when B is refused (G-450)
CHUNK = 2048                       # cdc_flash.py's chunk; the unit's RX buffer takes it
GO_TIMEOUT = 10.0                  # the slot check reads the erase span (stage-167: 0.5-1.5 s)
VERDICT_TIMEOUT = 30.0             # last byte -> STAGED (stage-167: 1.5 s; the at-rest CRC pass)
APPLY_TEXT_TIMEOUT = 5.0

_STATUS = re.compile(r"fwload: (IDLE|RECEIVING|STAGED|ERROR) slot=([ab]) (\d+)/(\d+) "
                     r"crc=([0-9A-Fa-f]{8}) err=(\S+)")
_CACHE = re.compile(r"cache:\s+A=(\d+)/([0-9A-Fa-f]{8}) B=(\d+)/([0-9A-Fa-f]{8})")
_LAST = re.compile(r"last install: ([^\r\n]*)")
_REFUSED = re.compile(r"fwload: REFUSED[^\r\n]*")
_GO = re.compile(rb"GO (\d+) bytes to slot ([ab])")


class LoadError(DeviceError):
    """The unit refused or failed the transfer. .text is what it said."""

    def __init__(self, msg: str, text: str = ""):
        super().__init__(msg)
        self.text = text


class SlotRefused(LoadError):
    """`fwload` refused the slot before any erase (stage-167 blank check)."""

    def __init__(self, slot: str, text: str):
        super().__init__(f"slot {slot} refused: {text.strip()}", text)
        self.slot = slot


@dataclass(frozen=True)
class FwStat:
    state: str                          # IDLE, RECEIVING, STAGED, ERROR
    slot: str                           # "a" or "b"
    received: int
    expected: int
    crc: int
    error: str                          # "none", ...
    cache: Dict[str, Tuple[int, int]] = field(default_factory=dict)    # slot -> (size, crc)
    last_install: Optional[str] = None  # "completed (code 170), page ...", or None = no record
    text: str = ""

    @property
    def install_completed(self) -> bool:
        return bool(self.last_install) and self.last_install.startswith("completed")


def parse_fwstat(text: str) -> FwStat:
    m = _STATUS.search(text)
    if not m:
        raise LoadError(f"no fwload status in the reply: {text.strip()[-120:]!r}", text)
    cache = {}
    c = _CACHE.search(text)
    if c:
        cache = {"a": (int(c.group(1)), int(c.group(2), 16)), "b": (int(c.group(3)), int(c.group(4), 16))}
    last = None
    lm = _LAST.search(text)
    if lm and not lm.group(1).startswith("no record"):
        last = lm.group(1).strip()
    return FwStat(m.group(1), m.group(2), int(m.group(3)), int(m.group(4)), int(m.group(5), 16),
                  m.group(6), cache, last, text)


def padded(data: bytes) -> bytes:
    """The loader programs half-words: an odd image gets one 0xFF (cdc_flash.py)."""
    return data + b"\xff" if len(data) % 2 else data


def crc32(data: bytes) -> int:
    return zlib.crc32(data) & 0xFFFFFFFF


def fwstat(dev: Device) -> FwStat:
    return parse_fwstat(dev.shell("fwstat"))


def _read_for(dev: Device, until: Callable[[bytes], bool], timeout: float, buf: bytearray) -> bool:
    """Read into buf until until(buf) or the timeout. True = until() held."""
    t0 = time.monotonic()
    while True:
        if until(buf):
            return True
        if time.monotonic() - t0 > timeout:
            return False
        chunk = dev.link.read()
        if chunk:
            buf += chunk
        else:
            time.sleep(0.01)


def _block_done(buf: bytes) -> bool:
    """The status block ends with the "last install:" line."""
    i = buf.rfind(b"last install:")
    return i >= 0 and b"\n" in buf[i:]


def stage(dev: Device, data: bytes, slot: str,
          progress: Optional[Callable[[int, int], None]] = None,
          cancel: Optional[Callable[[], bool]] = None) -> FwStat:
    """Stage `data` into `slot` ("a" or "b"). Returns the STAGED status.
    Raises SlotRefused (nothing erased), LoadError (the unit stopped the
    transfer; the slot holds a partial staging of ours, which the next
    `fwload` may erase), Cancelled (the host stopped streaming: the unit
    ends the transfer after 3 s of silence)."""
    if slot not in SLOT_ADDR:
        raise ValueError(f"slot {slot!r}: must be 'a' or 'b'")
    data = padded(data)
    if not 8 <= len(data) <= MAX_IMAGE:
        raise ValueError(f"image of {len(data)} B does not fit a slot (at most {MAX_IMAGE} B)")
    crc = crc32(data)
    dev._ensure_verified()
    dev.link.drain(quiet=0.05, max_wait=0.3)
    dev._write(f"fwload {len(data)} {crc:08X} {slot}\r".encode("ascii"))
    buf = bytearray()
    _read_for(dev, lambda b: _GO.search(b) is not None or b"fwload: " in b or b"usage" in b,
              GO_TIMEOUT, buf)
    go = _GO.search(buf)
    if go is None:
        _read_for(dev, _block_done, 1.0, buf)
        text = buf.decode("utf-8", "replace")
        r = _REFUSED.search(text)
        if r:
            raise SlotRefused(slot, r.group(0))
        raise LoadError(f"the unit did not accept fwload: {text.strip()[-160:]!r}", text)
    if int(go.group(1)) != len(data) or go.group(2).decode() != slot:
        raise LoadError(f"the unit accepted another transfer than the one sent: {go.group(0)!r}",
                        buf.decode("utf-8", "replace"))
    seen = bytearray(buf[go.end():])
    total = len(data)
    if progress:
        progress(0, total)
    for off in range(0, total, CHUNK):
        if cancel is not None and cancel():
            raise Cancelled("cancelled while staging: nothing was installed (the unit stops "
                            "the transfer after 3 s)")
        dev._write(data[off:off + CHUNK])
        chunk = dev.link.read()
        if chunk:
            seen += chunk
            if b"fwload: ERROR" in seen:
                _read_for(dev, _block_done, 1.0, seen)
                text = seen.decode("utf-8", "replace")
                raise LoadError("the unit stopped the transfer: " + _first_status(text), text)
            del seen[:-8192]
        if progress:
            progress(min(off + CHUNK, total), total)
    if not _read_for(dev, lambda b: _STATUS.search(b.decode("utf-8", "replace")) is not None
                     and _block_done(b), VERDICT_TIMEOUT, seen):
        raise LoadError(f"no verdict within {VERDICT_TIMEOUT:.0f} s after the last byte",
                        seen.decode("utf-8", "replace"))
    st = parse_fwstat(seen.decode("utf-8", "replace"))
    if st.state != "STAGED":
        raise LoadError("staging did not verify: " + _first_status(st.text), st.text)
    if (st.slot, st.received, st.expected, st.crc) != (slot, total, total, crc):
        raise LoadError(f"the unit staged slot {st.slot} {st.received}/{st.expected} B crc "
                        f"{st.crc:08X}; sent slot {slot} {total} B crc {crc:08X}", st.text)
    return st


def _first_status(text: str) -> str:
    m = _STATUS.search(text)
    return m.group(0) if m else text.strip()[-120:]


def apply(dev: Device) -> str:
    """Send `fwapply`. Returns the unit's goodbye text. The port drops after
    it (the unit installs, then resets). Raises LoadError when the unit says
    that nothing is staged (it then installs nothing)."""
    dev._ensure_verified()
    dev.link.drain(quiet=0.05, max_wait=0.3)
    dev._write(b"fwapply\r")
    buf = bytearray()
    try:
        _read_for(dev, lambda b: b"recovery" in b or b"nothing staged" in b, APPLY_TEXT_TIMEOUT, buf)
    except OSError:
        pass                            # the port went: the reset came first
    text = buf.decode("utf-8", "replace")
    if "nothing staged" in text:
        raise LoadError("fwapply refused: nothing staged", text)
    return text
