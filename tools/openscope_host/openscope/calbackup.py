"""Calibration backup: a checked copy of a unit's calibration. Read only.

The MCU page 0x08006000 (4096 B) holds the unit's calibration. A lost page
cannot be made again, so a backup comes before every firmware update. This
module reads the page through the ASCII shell (it works on images that have
no binary protocol, e.g. release v0.4.1), reads it two times, and saves it
with checksums. It can also save the W25Q regions that OpenScope writes.

Stable API (the firmware update and the GUI call these; keep the names and
the return values):

    open_for_backup(port=None) -> Device
        Opens with the protocol check; with no binary reply it opens shell
        only. has_binary_protocol(dev) tells which.
    make_backup(dev, root=None, w25q=False, progress=None, cancel=None) -> Path
        Returns the new folder <root>/<UID hex>/<YYYY-MM-DD_HHMMSS>/ with
        cal_0x08006000.bin, backup.json and (w25q=True) w25q_0xD00000.bin.
        progress(stage, done, total): stage is "cal" or "w25q", bytes.
        cancel() -> True stops (device.Cancelled). Never overwrites: an
        existing folder or file is a BackupError. A BackupError raised after
        the folder was made has the path in its .folder attribute.
    verify_backup(folder) -> VerifyResult(ok, problems, notes)
        Sizes, CRC32 and SHA-256 of every file against backup.json.
    compare_cal(a, b) -> CalCompare(block_equal, page_equal, block_blank,
                                    block_ranges, other_ranges, warnings)
        a, b: 4096 bytes, a .bin file, or a backup folder. block_equal is the
        cal block 0x025-0x12E byte for byte; other_ranges are the changed
        (first, last) offsets outside it (the stock settings bytes change
        with every flash: block equal + other ranges changed is normal).
        .ok = block equal and not blank. A change of byte 0x12F is a warning.
    decode_cal_page(page) -> CalPageDecode(status, valid, offset_code(),
                                           gain(), counts_per_div(), lines())
        The stock calibration table on the page (stage-330): offset codes per
        channel, bank and range, and the gain of each channel. Never raises on
        a bad page; .status says why it is not valid. Opens no port.

Only four shell commands are ever sent: ALLOWED. Every line goes through
guard() first. `cal backup`, `cal restore` and `mem write` cannot be sent.
"""
from __future__ import annotations

import hashlib
import json
import os
import re
import struct
import time
import zlib
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Callable, List, Optional, Tuple, Union

from . import __version__, proto
from .device import Cancelled, Device, DeviceError, Nak, Timeout
from .link import NoDevice

ALLOWED = ("version", "mem read", "flash dump", "cal status")

CAL_ADDR, CAL_LEN = 0x08006000, 4096
CAL_BLOCK = (0x025, 0x12E)          # first and last offset of the cal block
CAL_AREA = (0x030, 0x12F)           # firmware cal_dump.c labels this "CALIBRATION":
                                    # byte 0x12F is in it and is not in the cal block
UID_ADDR = 0x1FFFF7E8               # MCU 96-bit unique ID, three words
MEM_WORDS = 64                      # the firmware gives at most 64 words per `mem read`
FLASH_CHUNK = 4096                  # ... and at most 4096 B per `flash dump`
SHELL_TIMEOUT_S = 10.0              # G-520: 2 of ~31 backups had a reply 3 s or more late (stage-337)
W25Q_SIZE = 0x1000000
W25Q_START, W25Q_LEN = 0xD00000, 0x300000   # the regions OpenScope writes, to the end

CAL_FILE = "cal_0x08006000.bin"
W25Q_FILE = "w25q_0x%06X.bin" % W25Q_START
JSON_FILE = "backup.json"
FORMAT = 1

PageSource = Union[bytes, bytearray, str, "os.PathLike[str]"]


class BackupError(DeviceError):
    """A read or a check failed. `.folder` is set when a folder was made."""
    folder: Optional[Path] = None


class Refused(BackupError):
    """guard(): the line is not a read-only backup command. Nothing was sent."""


class W25QReadError(BackupError):
    """The W25Q read stopped. `.next_addr` is the first address not read
    (the resume point); `.data` holds the good bytes before it."""

    def __init__(self, msg: str, next_addr: int, data: bytes):
        super().__init__(msg)
        self.next_addr, self.data = next_addr, data


# ── the guard ─────────────────────────────────────────────────────────
_LINE = {
    "version": re.compile(r"version\Z"),
    "cal status": re.compile(r"cal status\Z"),
    "mem read": re.compile(r"mem read 0x([0-9A-F]{8}) ([0-9]{1,2})\Z"),
    "flash dump": re.compile(r"flash dump 0x([0-9A-F]{6}) ([0-9]{1,4})\Z"),
}


def _in_range(cmd: str, m) -> bool:
    if cmd == "mem read":
        # `mem read` does not check its address and a bad one can fault the
        # unit: only the UID words and the cal page are read.
        addr, n = int(m.group(1), 16), int(m.group(2))
        if addr == UID_ADDR:
            return 1 <= n <= 3
        return (1 <= n <= MEM_WORDS and addr % 4 == 0
                and CAL_ADDR <= addr and addr + 4 * n <= CAL_ADDR + CAL_LEN)
    if cmd == "flash dump":
        addr, n = int(m.group(1), 16), int(m.group(2))
        return 1 <= n <= FLASH_CHUNK and addr + n <= W25Q_SIZE
    return True


def guard(line: str) -> str:
    """Return `line` if it is one of the ALLOWED read-only commands in the
    exact form this module sends. Any other line raises Refused."""
    for cmd in ALLOWED:
        if line == cmd or line.startswith(cmd + " "):
            m = _LINE[cmd].match(line)
            if m and _in_range(cmd, m):
                return line
            break
    raise Refused(f"refused: '{line}' is not a read-only backup command (nothing was sent)")


def _shell(dev: Device, line: str) -> str:
    """One guarded read-only line, SHELL_TIMEOUT_S per try. A reply that does not
    come (G-520: late on the host side or in USB, cause unknown) costs one more
    try: drain what came late, send the same line once more. Only read-only lines
    pass guard(), so a second send cannot act twice. A second Timeout raises."""
    line = guard(line)
    try:
        return dev.shell(line, timeout=SHELL_TIMEOUT_S)
    except Timeout:
        dev.link.drain(quiet=0.3, max_wait=2.0)
    return dev.shell(line, timeout=SHELL_TIMEOUT_S)


def _stop(cancel: Optional[Callable[[], bool]]) -> None:
    if cancel is not None and cancel():
        raise Cancelled("backup cancelled")


# ── open ──────────────────────────────────────────────────────────────
def open_for_backup(port: Optional[str] = None, reopen_wait: float = 6.0) -> Device:
    """Open the unit for a backup. An image with no binary protocol (release
    v0.4.1) does not answer the protocol check: then open shell only. No
    device at all raises NoDevice."""
    try:
        return Device.open(port, check_version=True, reopen_wait=reopen_wait)
    except (Timeout, Nak, proto.ProtocolError):
        return Device.open(port, check_version=False, reopen_wait=reopen_wait)


def has_binary_protocol(dev: Device) -> bool:
    return getattr(dev, "proto_version", None) is not None


# ── reads ─────────────────────────────────────────────────────────────
_MEMLINE = re.compile(r"0x([0-9A-Fa-f]{8}):((?: [0-9A-Fa-f]{8}){1,4})")
_LIVE_CRC = re.compile(r"^live\s+@0x[0-9A-Fa-f]{8}\b[^\r\n]*?crc=0x([0-9A-Fa-f]{8})", re.M)


def _read_words(dev: Device, addr: int, count: int) -> List[int]:
    text = _shell(dev, "mem read 0x%08X %d" % (addr, count))
    words = {}
    for m in _MEMLINE.finditer(text):
        base = int(m.group(1), 16)
        for i, w in enumerate(m.group(2).split()):
            words[base + 4 * i] = int(w, 16)
    want = [addr + 4 * i for i in range(count)]
    missing = [a for a in want if a not in words]
    if missing:
        raise BackupError(f"mem read 0x{addr:08X} {count}: {len(missing)} words missing "
                          f"(first 0x{missing[0]:08X}); reply starts {text[:60]!r}")
    return [words[a] for a in want]


def uid_hex(uid: bytes) -> str:
    """24 hex digits: the three ID words as `mem read 0x1FFFF7E8 3` prints
    them. The same text as proto.Identity.uid_hex; the backup folder name."""
    return "".join(f"{w:08X}" for w in struct.unpack("<3I", uid))


def read_uid(dev: Device) -> bytes:
    """The MCU unique ID, 12 bytes (each word little-endian)."""
    uid = struct.pack("<3I", *_read_words(dev, UID_ADDR, 3))
    if len(set(uid)) == 1:
        raise BackupError(f"unit ID reads as all 0x{uid[0]:02X}: not a unique ID")
    return uid


def _page_once(dev, progress, cancel, done: int) -> bytes:
    out = bytearray()
    step = 4 * MEM_WORDS
    for addr in range(CAL_ADDR, CAL_ADDR + CAL_LEN, step):
        _stop(cancel)
        out += struct.pack("<%dI" % MEM_WORDS, *_read_words(dev, addr, MEM_WORDS))
        if progress is not None:
            progress(done + len(out), 2 * CAL_LEN)
    return bytes(out)


def read_cal_page(dev: Device, progress: Optional[Callable[[int, int], None]] = None,
                  cancel: Optional[Callable[[], bool]] = None) -> bytes:
    """The cal page, 4096 bytes: two full reads that must be equal. A read
    that fails (the port dropped, a reply was cut) or two reads that differ
    start again from the first chunk, one time."""
    last = ""
    for _ in range(2):
        try:
            a = _page_once(dev, progress, cancel, 0)
            b = _page_once(dev, progress, cancel, CAL_LEN)
        except (Cancelled, Refused):
            raise
        except (DeviceError, NoDevice) as e:     # NoDevice: the port did not come back (G-410)
            last = str(e)
            continue
        if a == b:
            return a
        first = next(i for i in range(CAL_LEN) if a[i] != b[i])
        last = f"two reads differ (first at offset 0x{first:03X})"
    raise BackupError(f"cal page read failed two times: {last}")


def cal_status_crc(dev: Device) -> Optional[int]:
    """The CRC-32 that `cal status` prints for the live page; None when the
    image has no such line."""
    m = _LIVE_CRC.search(_shell(dev, "cal status"))
    return int(m.group(1), 16) if m else None


def _read_w25q(dev, start, length, verify, progress, cancel, retries, chunk_timeout):
    if length < 1 or start < 0 or start + length > W25Q_SIZE:
        raise ValueError(f"W25Q range 0x{start:06X} + {length} is outside the 16 MiB chip")
    out = bytearray()
    retried = 0
    addr, end = start, start + length
    while addr < end:
        n = min(FLASH_CHUNK, end - addr)
        guard("flash dump 0x%06X %d" % (addr, n))
        last = ""
        for attempt in range(1 + retries):
            _stop(cancel)
            retried += 1 if attempt else 0
            try:
                data = dev.flash_dump(addr, n, timeout=chunk_timeout)
                if verify and dev.flash_dump(addr, n, timeout=chunk_timeout) != data:
                    last = "two reads of the chunk differ"
                    continue
                break
            except (NoDevice, OSError) as e:
                lost = str(e)
            except DeviceError as e:
                if "port lost" not in str(e):
                    last = str(e)           # no reply or a short reply: read it again
                    continue
                lost = str(e)
            good = f"last good address 0x{addr - 1:06X}" if addr > start else "nothing read"
            raise W25QReadError(f"W25Q read stopped at 0x{addr:06X}, {good}: {lost}",
                                addr, bytes(out))
        else:
            raise W25QReadError(f"W25Q read failed at 0x{addr:06X} after {retries} retries: {last}",
                                addr, bytes(out))
        out += data
        addr += n
        if progress is not None:
            progress(len(out), length)
    return bytes(out), retried


def read_w25q(dev: Device, start: int = W25Q_START, length: int = W25Q_LEN, verify: bool = True,
              progress: Optional[Callable[[int, int], None]] = None,
              cancel: Optional[Callable[[], bool]] = None,
              retries: int = 3, chunk_timeout: float = 5.0) -> bytes:
    """`length` bytes of the W25Q from `start`, in 4096-byte chunks. With
    verify each chunk is read two times and must be equal. A chunk with no
    reply, a short reply or two different reads is read again, `retries`
    times. A lost port stops the read: W25QReadError names the last good
    address and holds the resume point."""
    return _read_w25q(dev, start, length, verify, progress, cancel, retries, chunk_timeout)[0]


# ── files ─────────────────────────────────────────────────────────────
def default_root() -> Path:
    """%LOCALAPPDATA%\\OpenScope\\backups on Windows; the user data
    directory on other systems."""
    base = os.environ.get("LOCALAPPDATA") or os.environ.get("XDG_DATA_HOME")
    return (Path(base) if base else Path.home() / ".local" / "share") / "OpenScope" / "backups"


def _hex32(v: int) -> str:
    return f"{v & 0xFFFFFFFF:08X}"


def _record(data: bytes) -> dict:
    return {"size": len(data), "crc32": _hex32(zlib.crc32(data)),
            "sha256": hashlib.sha256(data).hexdigest()}


def _block(page: bytes) -> bytes:
    return page[CAL_BLOCK[0]:CAL_BLOCK[1] + 1]


def _write_new(path: Path, data: bytes) -> None:
    try:
        f = open(path, "xb")            # never overwrite
    except FileExistsError:
        raise BackupError(f"file exists, not overwritten: {path}") from None
    with f:
        f.write(data)
        f.flush()
        os.fsync(f.fileno())


def _identity(dev: Device) -> Optional[proto.Identity]:
    if not has_binary_protocol(dev):
        return None
    try:
        return dev.description().identity
    except (Nak, Timeout, proto.ProtocolError):
        return None                     # an image before the description or the identity section


def _port_serial(port: Optional[str]) -> Optional[str]:
    try:
        from serial.tools import list_ports
        for p in list_ports.comports():
            if p.device == port:
                return p.serial_number
    except Exception:
        pass
    return None


def _field(text: str, name: str) -> Optional[str]:
    m = re.search(r"\b%s:[ \t]*(\S+)" % re.escape(name), text)
    return m.group(1) if m else None


def make_backup(dev: Device, root: Optional[PageSource] = None, w25q: bool = False,
                progress: Optional[Callable[[str, int, int], None]] = None,
                cancel: Optional[Callable[[], bool]] = None, *,
                now: Optional[datetime] = None) -> Path:
    """Read, check and save one backup. See the module text for the result."""
    _stop(cancel)
    version = _shell(dev, "version")
    uid = read_uid(dev)
    ident = _identity(dev)
    if ident is not None and ident.uid != uid:
        raise BackupError(f"unit ID from the description ({ident.uid_hex}) is not the ID "
                          f"at 0x{UID_ADDR:08X} ({uid_hex(uid)})")
    page = read_cal_page(dev, None if progress is None else (lambda d, t: progress("cal", d, t)),
                         cancel)
    crc = zlib.crc32(page) & 0xFFFFFFFF
    status_crc = cal_status_crc(dev)
    if status_crc is not None and status_crc != crc:
        raise BackupError(f"cal page CRC32 {_hex32(crc)} is not the `cal status` live CRC "
                          f"{_hex32(status_crc)}: nothing was saved")

    when = now or datetime.now().astimezone()
    folder = Path(root) if root is not None else default_root()
    folder = folder / uid_hex(uid) / when.strftime("%Y-%m-%d_%H%M%S")
    folder.parent.mkdir(parents=True, exist_ok=True)
    try:
        folder.mkdir(exist_ok=False)
    except FileExistsError:
        raise BackupError(f"backup folder exists, not overwritten: {folder}") from None

    w1, w2, w3 = struct.unpack("<3I", uid)
    info = {
        "format": FORMAT,
        "tool": {"name": "openscope", "version": __version__},
        "time": when.isoformat(timespec="seconds"),
        "unit": {"uid": uid_hex(uid),
                 "uid_source": "mem read 0x%08X 3" % UID_ADDR
                               + ("" if ident is None else " = description section 7"),
                 "usb_serial": _port_serial(dev.link.port),
                 "usb_serial_from_uid": f"{(w1 + w3) & 0xFFFFFFFF:08X}{w2 >> 16:04X}",
                 "port": dev.link.port},
        "firmware": {"version_text": version,
                     "git_rev": ident.git_rev if ident else _field(version, "Git"),
                     "target": ident.target if ident else _field(version, "Target"),
                     "api_level": ident.api_level if ident else 0,
                     "binary_protocol": has_binary_protocol(dev)},
        "cal": {"address": "0x%08X" % CAL_ADDR, "reads": 2,
                "block": "0x%03X-0x%03X" % CAL_BLOCK,
                "block_crc32": _hex32(zlib.crc32(_block(page))),
                "block_blank": set(_block(page)) == {0xFF},
                "cal_status_crc32": None if status_crc is None else _hex32(status_crc)},
        "files": {CAL_FILE: _record(page)},
    }
    failure: Optional[BaseException] = None
    try:
        _write_new(folder / CAL_FILE, page)
        if w25q:
            t0 = time.monotonic()
            region = {"start": "0x%06X" % W25Q_START, "length": W25Q_LEN, "reads": 2}
            try:
                data, retried = _read_w25q(
                    dev, W25Q_START, W25Q_LEN, True,
                    None if progress is None else (lambda d, t: progress("w25q", d, t)),
                    cancel, 3, 5.0)
            except (W25QReadError, Cancelled) as e:
                failure = e
                part = getattr(e, "data", b"")
                region.update(complete=False, error=str(e),
                              next_addr="0x%06X" % getattr(e, "next_addr", W25Q_START))
                if part:
                    _write_new(folder / (W25Q_FILE + ".part"), part)
                    region["partial_file"] = W25Q_FILE + ".part"
            else:
                _write_new(folder / W25Q_FILE, data)
                info["files"][W25Q_FILE] = _record(data)
                region.update(complete=True, retries=retried,
                              seconds=round(time.monotonic() - t0, 1))
            info["w25q"] = region
        _write_new(folder / JSON_FILE, (json.dumps(info, indent=2) + "\n").encode("utf-8"))
        check = verify_backup(folder)
        if not check.ok:
            raise BackupError("the saved files do not read back: " + "; ".join(check.problems))
    except BackupError as e:
        e.folder = folder
        raise
    if isinstance(failure, Cancelled):
        raise failure
    if failure is not None:
        e = BackupError(f"{failure}. The cal page is saved and checked in {folder}")
        e.folder = folder
        raise e from None
    return folder


def read_info(folder: PageSource) -> dict:
    """backup.json of a backup folder, as a dict."""
    try:
        with open(Path(folder) / JSON_FILE, "r", encoding="utf-8") as f:
            info = json.load(f)
    except (OSError, ValueError) as e:
        raise BackupError(f"cannot read {Path(folder) / JSON_FILE}: {e}") from None
    if not isinstance(info, dict) or not isinstance(info.get("files"), dict):
        raise BackupError(f"{Path(folder) / JSON_FILE} is not a backup record")
    return info


@dataclass(frozen=True)
class VerifyResult:
    ok: bool
    problems: Tuple[str, ...]       # one line per failed check; empty when ok
    notes: Tuple[str, ...] = ()     # what was checked, and what the backup does not hold


def verify_backup(folder: PageSource) -> VerifyResult:
    """Check every file of a backup folder against its backup.json: size,
    CRC32, SHA-256, and the CRC32 of the cal block."""
    folder = Path(folder)
    try:
        info = read_info(folder)
    except BackupError as e:
        return VerifyResult(False, (str(e),))
    problems: List[str] = []
    notes: List[str] = []
    if info.get("format") != FORMAT:
        problems.append(f"backup.json format {info.get('format')!r}: this tool reads format {FORMAT}")
    files = info["files"]
    if CAL_FILE not in files:
        problems.append(f"backup.json does not list {CAL_FILE}")
    for name, want in files.items():
        if name != os.path.basename(name) or name in ("", ".", "..") or not isinstance(want, dict):
            problems.append(f"backup.json lists a bad file entry {name!r}")
            continue
        try:
            data = (folder / name).read_bytes()
        except OSError as e:
            problems.append(f"{name}: cannot read ({e.strerror or e})")
            continue
        got = _record(data)
        bad = [k for k in ("size", "crc32", "sha256")
               if str(got[k]).lower() != str(want.get(k)).lower()]
        if bad:
            problems.append(f"{name}: " + ", ".join(
                f"{k} is {got[k]}, backup.json says {want.get(k)}" for k in bad))
        else:
            notes.append(f"{name}: {got['size']} B, CRC32 {got['crc32']}, SHA-256 equal")
        if name == CAL_FILE and len(data) == CAL_LEN:
            block = _hex32(zlib.crc32(_block(data)))
            if block.lower() != str(info.get("cal", {}).get("block_crc32")).lower():
                problems.append(f"{name}: cal block CRC32 is {block}, backup.json says "
                                f"{info.get('cal', {}).get('block_crc32')}")
        elif name == CAL_FILE:
            problems.append(f"{name}: {len(data)} B, a cal page is {CAL_LEN} B")
    region = info.get("w25q")
    if isinstance(region, dict) and not region.get("complete"):
        notes.append(f"the W25Q copy is not complete: {region.get('error')}")
    return VerifyResult(not problems, tuple(problems), tuple(notes))


# ── compare ───────────────────────────────────────────────────────────
def _runs(offsets: List[int]) -> Tuple[Tuple[int, int], ...]:
    runs: List[Tuple[int, int]] = []
    for o in offsets:
        if runs and o == runs[-1][1] + 1:
            runs[-1] = (runs[-1][0], o)
        else:
            runs.append((o, o))
    return tuple(runs)


def _ranges_text(runs) -> str:
    n = sum(b - a + 1 for a, b in runs)
    shown = ", ".join(f"0x{a:03X}-0x{b:03X}" for a, b in runs[:8])
    return f"{shown}{', ...' if len(runs) > 8 else ''} ({n} B in {len(runs)} range(s))"


def load_page(src: PageSource) -> bytes:
    """A cal page from 4096 bytes, a .bin file, or a backup folder."""
    if isinstance(src, (bytes, bytearray)):
        data, name = bytes(src), "the page"
    else:
        path = Path(src)
        if path.is_dir():
            path = path / CAL_FILE
        try:
            data = path.read_bytes()
        except OSError as e:
            raise BackupError(f"cannot read {path}: {e.strerror or e}") from None
        name = str(path)
    if len(data) != CAL_LEN:
        raise BackupError(f"{name} is {len(data)} B; a cal page is {CAL_LEN} B")
    return data


@dataclass(frozen=True)
class CalCompare:
    block_equal: bool                           # cal block 0x025-0x12E, byte for byte
    page_equal: bool                            # all 4096 bytes
    block_blank: bool                           # the block is all 0xFF in a or in b
    block_ranges: Tuple[Tuple[int, int], ...]   # changed (first, last) offsets in the block
    other_ranges: Tuple[Tuple[int, int], ...]   # changed (first, last) offsets outside it
    warnings: Tuple[str, ...] = ()

    @property
    def ok(self) -> bool:
        """The calibration is the same and is not blank."""
        return self.block_equal and not self.block_blank

    def lines(self) -> List[str]:
        name = "cal block 0x%03X-0x%03X" % CAL_BLOCK
        if self.page_equal:
            out = [f"{name}: equal; the pages are byte-identical"]
        elif self.block_equal:
            out = [f"{name}: block equal, other ranges changed: {_ranges_text(self.other_ranges)}"]
        else:
            out = [f"{name}: DIFFERENT at {_ranges_text(self.block_ranges)}"]
            if self.other_ranges:
                out.append(f"other ranges changed: {_ranges_text(self.other_ranges)}")
        return out + [f"warning: {w}" for w in self.warnings]


def compare_cal(a: PageSource, b: PageSource) -> CalCompare:
    """Compare two cal pages. The page is also the stock settings page and
    changes outside the cal block with every flash, so the block is compared
    byte for byte and the other changes are listed, not failed."""
    pa, pb = load_page(a), load_page(b)
    lo, hi = CAL_BLOCK
    diff = [i for i in range(CAL_LEN) if pa[i] != pb[i]]
    inside = _runs([i for i in diff if lo <= i <= hi])
    outside = _runs([i for i in diff if not lo <= i <= hi])
    blank = set(_block(pa)) == {0xFF} or set(_block(pb)) == {0xFF}
    warnings = []
    if blank:
        warnings.append("the cal block is blank (all 0xFF): this is not a calibration")
    near = _runs([i for i in diff if CAL_AREA[0] <= i <= CAL_AREA[1] and not lo <= i <= hi])
    if near:
        warnings.append("bytes changed next to the cal block, in the area the firmware labels "
                        f"calibration (0x{CAL_AREA[0]:03X}-0x{CAL_AREA[1]:03X}): {_ranges_text(near)}")
    return CalCompare(not inside, not diff, blank, inside, outside, tuple(warnings))


# ── decode (stage-330) ────────────────────────────────────────────────
# Decoder of the stock calibration table on the page. Ported from
# scripts/cal_page_decode.py by MQuero. (commit ef580ffc: layout, signature,
# sentinel) and firmware/src/util/calpage.c/.h by deOliveira-R (commit
# e425794b: the endpoint table, the validation rules, the bank substitution,
# the offset formula and the gain g = (m - 28) / 150). Read only.
#
#   0x000          signature: 0x55 normal save, 0xAA meter restore; any other
#                  value and stock ignores the page
#   0x038 + 4k     k = 0..59: low16 CH1, high16 CH2; k < 30 base endpoint
#                  (position -100), k >= 30 upper endpoint (+100);
#                  bank = (k mod 30) // 10, range = k mod 10
#   0x126          sentinel = high16 of word 59; 0 or 0xFFFF: stock loads its
#                  compiled-in defaults
#   0x128, 0x129   int8 trims CH1, CH2 (not used here)
#   0x12C, 0x12D   m CH1, CH2: amplitude-cal means; g = (m - 28) / 150
#
# Stock's offset code: (upper - base) / 200 * (pos + 100) + base, pos +-100.
# Stock's gain: 150 counts = 6 divisions on range 7 at g = 1, so the screen
# has 25 * g counts per nominal division (CALPAGE_COUNTS_PER_DIV).
CALPAGE_TABLE = 0x038
CALPAGE_SENTINEL = 0x126
CALPAGE_TRIM = 0x128
CALPAGE_M = 0x12C
CALPAGE_LEN = 0x130                 # bytes that carry meaning
CALPAGE_SPAN_NOM, CALPAGE_SPAN_TOL = 1580, 60
CALPAGE_XBANK_TOL = 40
CALPAGE_M_RANGE = (148, 216)        # g within +-20 % of 1
CALPAGE_COUNTS_PER_DIV = 25.0
CALPAGE_BANKS, CALPAGE_RANGES = 3, 10
F_RANGE, F_SPAN, F_XBANK = 0x01, 0x02, 0x04
_SUBST = ((0, 1, 2), (1, 2, 0), (2, 1, 0))
_STATUS_TEXT = {
    "ok": "ok",
    "short": "short page",
    "signature": "bad signature (stock would not restore it)",
    "sentinel": "sentinel 0 or 0xFFFF (stock would load its defaults)",
    "implausible": "implausible table (fewer than 30 of 60 pairs clean)",
}


def _dac_ok(v: int) -> bool:
    return v not in (0, 0xFFFF) and v <= 4095


def bank_select(tb: int, mask: int) -> int:
    """Stock's bank rule: timebase code >= 5 -> 0; code 4 or both channels on
    (mask 3) -> 1; else 2."""
    if tb >= 5:
        return 0
    return 1 if tb == 4 or mask == 3 else 2


@dataclass(frozen=True)
class CalPageDecode:
    status: str                     # a key of _STATUS_TEXT
    signature: int
    sentinel: int
    m: Tuple[int, int]              # CH1, CH2
    trim: Tuple[int, int]
    raw: Tuple                      # raw[ch 0/1][endpoint 0/1][bank][range]
    flags: Tuple                    # same shape, F_* bits
    src_bank: Tuple                 # [ch][bank][range]: bank used, -1 none
    clean_pairs: int                # of 60
    substituted: int
    unusable: int

    @property
    def valid(self) -> bool:
        return self.status == "ok"

    @property
    def reason(self) -> str:
        return _STATUS_TEXT[self.status]

    def offset_code(self, ch: int, bank: int, rng: int, pos: int = 0) -> Optional[int]:
        """Stock's offset code (DAC1 for ch 1, TMR13 for ch 2) for one range at
        vertical position pos, from the clean pair (after substitution);
        None when the page is not valid or no bank of that range is clean."""
        if not self.valid:
            return None
        s = self.src_bank[ch - 1][bank][rng]
        if s < 0:
            return None
        base, upper = self.raw[ch - 1][0][s][rng], self.raw[ch - 1][1][s][rng]
        pos = max(-100, min(100, pos))
        v = int((upper - base) / 200.0 * (pos + 100) + base)
        return max(0, min(4095, v))

    def gain(self, ch: int) -> Optional[float]:
        """g = (m - 28) / 150 of one channel; None when the page is not valid
        or m is outside CALPAGE_M_RANGE."""
        m = self.m[ch - 1]
        if not self.valid or not CALPAGE_M_RANGE[0] <= m <= CALPAGE_M_RANGE[1]:
            return None
        return (m - 28) / 150.0

    def counts_per_div(self, ch: int) -> Optional[float]:
        g = self.gain(ch)
        return None if g is None else CALPAGE_COUNTS_PER_DIV * g

    def lines(self) -> List[str]:
        out = [f"status    {self.reason}",
               f"signature 0x{self.signature:02X}   sentinel 0x{self.sentinel:04X}   "
               f"clean pairs {self.clean_pairs} of 60, {self.substituted} substituted, "
               f"{self.unusable} unusable"]
        if not self.valid:
            return out
        for ch in (1, 2):
            g = self.gain(ch)
            gtext = (f"g {g:.4f} = {self.counts_per_div(ch):.2f} counts per division"
                     if g is not None else "gain not usable")
            out.append(f"CH{ch}       m {self.m[ch - 1]}, {gtext}; trim {self.trim[ch - 1]}")
        out.append("offset code at position 0 (midpoint of base and upper), ranges 0-9"
                   "  (* = from another bank, - = none):")
        for ch in (1, 2):
            for b in range(CALPAGE_BANKS):
                cells = []
                for r in range(CALPAGE_RANGES):
                    code = self.offset_code(ch, b, r)
                    mark = "*" if code is not None and self.src_bank[ch - 1][b][r] != b else " "
                    cells.append(f"{code:5d}{mark}" if code is not None else "    - ")
                out.append(f"  CH{ch} bank {b}" + "".join(cells))
        out.append("the table reading follows issue #28 and e425794b; the gain and offset "
                   "formulas are stock's, not checked against this unit here")
        return out


def decode_cal_page(page: bytes) -> CalPageDecode:
    """Decode the stock calibration table of a page. Never raises on a bad
    page: status says why it is not valid."""
    page = bytes(page)
    z3 = lambda fill: [[[[fill] * CALPAGE_RANGES for _ in range(CALPAGE_BANKS)]
                        for _ in range(2)] for _ in range(2)]
    raw, flags = z3(0), z3(0)
    src = [[[-1] * CALPAGE_RANGES for _ in range(CALPAGE_BANKS)] for _ in range(2)]

    def done(status, sig=0, sent=0, m=(0, 0), trim=(0, 0), clean=0, subst=0, unus=0):
        freeze = lambda x: tuple(freeze(i) for i in x) if isinstance(x, list) else x
        return CalPageDecode(status, sig, sent, m, trim, freeze(raw), freeze(flags), freeze(src),
                             clean, subst, unus)

    if len(page) < CALPAGE_LEN:
        return done("short")
    for k in range(60):
        lo, hi = struct.unpack_from("<HH", page, CALPAGE_TABLE + 4 * k)
        e, b, r = k // 30, (k % 30) // 10, k % 10
        raw[0][e][b][r], raw[1][e][b][r] = lo, hi
    sig, sent = page[0], raw[1][1][2][9]
    m = (page[CALPAGE_M], page[CALPAGE_M + 1])
    trim = struct.unpack_from("<bb", page, CALPAGE_TRIM)
    if sig not in (0x55, 0xAA):
        return done("signature", sig, sent, m, trim)
    if sent in (0, 0xFFFF):
        return done("sentinel", sig, sent, m, trim)
    for c in range(2):
        for e in range(2):
            for b in range(CALPAGE_BANKS):
                for r in range(CALPAGE_RANGES):
                    if not _dac_ok(raw[c][e][b][r]):
                        flags[c][e][b][r] |= F_RANGE
        for b in range(CALPAGE_BANKS):
            for r in range(CALPAGE_RANGES):
                lo, hi = raw[c][0][b][r], raw[c][1][b][r]
                if 0 in (lo, hi) or 0xFFFF in (lo, hi):
                    continue
                if abs(hi - lo - CALPAGE_SPAN_NOM) > CALPAGE_SPAN_TOL:
                    flags[c][0][b][r] |= F_SPAN
                    flags[c][1][b][r] |= F_SPAN
        for e in range(2):
            for r in range(CALPAGE_RANGES):
                vals = sorted(raw[c][e][b][r] for b in range(CALPAGE_BANKS) if _dac_ok(raw[c][e][b][r]))
                if len(vals) < 2:
                    continue
                med = vals[1] if len(vals) == 3 else (vals[0] + vals[1]) / 2
                for b in range(CALPAGE_BANKS):
                    x = raw[c][e][b][r]
                    if _dac_ok(x) and abs(x - med) > CALPAGE_XBANK_TOL:
                        flags[c][e][b][r] |= F_XBANK
    clean = subst = unus = 0
    for c in range(2):
        for b in range(CALPAGE_BANKS):
            for r in range(CALPAGE_RANGES):
                ok = lambda s: flags[c][0][s][r] == 0 and flags[c][1][s][r] == 0
                clean += ok(b)
                for s in _SUBST[b]:
                    if ok(s):
                        src[c][b][r] = s
                        subst += s != b
                        break
                unus += src[c][b][r] < 0
    return done("ok" if clean >= 30 else "implausible", sig, sent, m, trim, clean, subst, unus)
