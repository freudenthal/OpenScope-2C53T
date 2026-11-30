"""High-level API: one method per thing you can ask the instrument.

Stateless per request (remote_protocol.md §2.4 rule 4): each call sends one
frame and waits for its answer with a real timeout. If the port disappears
(reboot, IAP flash, or the firmware's CDC self-heal, issue #39) the call
reopens it once and retries, so a transient replug costs one request.
"""
from __future__ import annotations

import re
import time
import zlib
from dataclasses import dataclass
from typing import Callable, List, Optional, Tuple

from . import proto
from .link import FlushFailed, NoDevice, SerialLink


class DeviceError(Exception):
    pass


class Nak(DeviceError):
    """The device refused a request. `data` is the NAK payload after the error code
    (empty on most NAKs). `mode_reached` (stage-300): for a SET_MODE that answered
    NOT_READY, the device mode the unit stopped in (the MENU presses before the one
    that did not land have acted); None otherwise, also from firmware before
    stage-300, which sent the code only."""

    def __init__(self, cmd: int, code: int, data: bytes = b""):
        self.cmd, self.code, self.data = cmd, code, bytes(data)
        msg = f"device refused 0x{cmd:02X}: {proto.ERRORS.get(code, hex(code))}"
        if self.mode_reached is not None:
            msg += f" (stopped in {proto.MODES.get(self.mode_reached, self.mode_reached)} mode)"
        super().__init__(msg)

    @property
    def mode_reached(self) -> Optional[int]:
        if self.cmd == proto.CMD_SET_MODE and proto.ERRORS.get(self.code) == "NOT_READY" and self.data:
            return self.data[0]
        return None


class Timeout(DeviceError):
    pass


class Cancelled(DeviceError):
    """The caller's cancel() said stop (e.g. the GUI closes during a screenshot)."""


class _WriteFailed(DeviceError):
    """The request never left the host: re-sending it cannot act twice.
    A DeviceError, so a second one (after the reopen) reaches every caller
    as a normal device error rather than a private exception."""

    def __init__(self, msg: str = "write to the port failed"):
        super().__init__(msg)


class ShellRefused(DeviceError):
    """Device.shell() refused a line on the SHELL_REFUSED rules (stage-336).
    Nothing was sent, and the port is fine: callers keep the Device."""


# Queries: re-sending after a lost reply cannot change the instrument.
# The M6 sets carry ABSOLUTE values (a code, a range, a mode), never steps:
# applying one twice leaves the same state as once, so they may be re-sent too.
IDEMPOTENT = frozenset({proto.CMD_PING, proto.CMD_STATUS, proto.CMD_GET_METER,
                        proto.CMD_GET_WAVEFORM, proto.CMD_GET_SCOPE_STATE,
                        proto.CMD_SET_MODE, proto.CMD_SET_TIMEBASE, proto.CMD_SET_VDIV,
                        proto.CMD_SET_TRIGGER, proto.CMD_RUN_STOP,
                        proto.CMD_GET_DESCRIPTION, proto.CMD_SET_PROBE,
                        proto.CMD_SET_METER_MODE,    # the function in force again: no change
                        proto.CMD_SET_COUPLING,      # stage-352: absolute 0|1 per channel
                        proto.CMD_GET_SIGGEN})
# SET_SIGGEN is absolute too, but it is NOT re-sent after a lost port: the
# library never turns the generator output on by itself after a reconnect
# (stage-282). The host lease turns host output off when the link is quiet,
# so after a reconnect the output is off until a program asks again.

# Shell commands that only read. The shell also has commands that reset the
# device (fwapply, fwswap, reboot bootloader) or write flash, so a shell line
# is re-sent after a replug only if it is on this list (the MCP server also
# uses it as its default allowlist).
READ_ONLY_SHELL = ("version", "status", "uptime", "usbstat", "fwstat", "help")

# Shell lines no host path sends (stage-336). Device.shell() refuses them
# before any byte goes out, so the library, the CLI and the MCP server (also
# with --allow-raw-shell) share one list. The firmware keeps the commands
# (decisions.md §160, C-07); a raw terminal on the port is not guarded.
#   cal restore, mem write: write the cal page / any address (I-40).
#   fpga configbb: bit-bang FPGA config in guest-coldtrace (G-330).
#   fpga reinit with a reset-pin option a..e<n> (c9 = PC9, the power hold).
#   mem read of more than 64 words (I-90; the firmware caps it at 64 too).
SHELL_REFUSED = ("cal restore", "mem write", "fpga configbb")
MEM_READ_MAX_WORDS = 64
_RESET_PIN = re.compile(r"[a-e][0-9]+")
_COUNT = re.compile(r"[+-]?[0-9]+")


def shell_refusal(line: str) -> Optional[str]:
    """Why `line` must not be sent to the unit, or None. Matched wider than the
    firmware does (it is case-sensitive, one space): lower case, whitespace
    collapsed."""
    norm = " ".join(line.lower().split())
    for cmd in SHELL_REFUSED:
        if norm == cmd or norm.startswith(cmd + " "):
            why = "G-330" if cmd == "fpga configbb" else "I-40"
            return f"'{cmd}' is a write command no host path sends, {why}"
    tok = norm.split(" ")
    if tok[:2] == ["fpga", "reinit"]:
        pins = [t for t in tok[2:] if _RESET_PIN.fullmatch(t)]
        if pins:
            return (f"'fpga reinit' with reset-pin option {pins[0]} can pulse a pin such as "
                    "PC9, the power hold")
    if tok[:2] == ["mem", "read"] and len(tok) >= 4:
        n = tok[3]
        if n.startswith("0x"):
            try:
                count = int(n, 16)
            except ValueError:
                count = None
        else:
            count = int(n, 10) if _COUNT.fullmatch(n) else None
        if count is not None and not 0 <= count <= MEM_READ_MAX_WORDS:
            return f"'mem read' of {n} words; at most {MEM_READ_MAX_WORDS}, I-90"
    return None


SCREEN_HDR = re.compile(
    rb"SCREENBIN x=(\d+) y=(\d+) w=(\d+) h=(\d+) format=indexed4 len=(\d+) crc32=([0-9A-F]{8})\r\n")
SCREEN_END = re.compile(rb"SCREENBIN END(?: crc32=([0-9A-F]{8}))?\r\n")
FLASH_HDR = re.compile(rb"FLASHDUMP (\d+)\r\n")
FLASH_DUMP_MAX = 4096       # firmware: `flash dump` len must be 1..4096
W25Q_SIZE = 0x1000000       # W25Q128: 16 MiB
PROMPT = b"> "
RX_GAP_S = 0.06    # > ESP_RX_GAP_MS (firmware/src/drivers/esp_comm.h)


@dataclass
class Screen:
    x: int
    y: int
    w: int
    h: int
    indexed4: bytes     # 2 pixels per byte, high nibble first, rows padded to bytes
    torn: bool = False  # transport verified, but the screen changed during the capture


class Device:
    def __init__(self, link: SerialLink, timeout: float = 1.5,
                 sleep: Callable[[float], None] = time.sleep):
        self.link = link
        self.timeout = timeout
        self._sleep = sleep
        self.decoder = proto.Decoder()
        self._description: Optional[proto.Description] = None
        self._wave_one_byte = False     # stage-315: firmware refused the newer_than form

    # ── lifecycle ─────────────────────────────────────────────────
    @classmethod
    def open(cls, port: Optional[str] = None, check_version: bool = True,
             reopen_wait: float = 6.0, **kw) -> "Device":
        """reopen_wait: how long a request waits for a lost port to come back
        (6 s for the CLI and scripts). 0 = do not wait: a lost port raises
        NoDevice("port lost") at once (the GUI reconnects by itself)."""
        link = SerialLink(port, reopen_wait=reopen_wait)
        link.open()
        dev = cls(link, **kw)
        dev._settle()
        if check_version:
            try:
                dev._check_version()
            except Exception:
                dev.close()
                raise
        return dev

    def _check_version(self) -> None:
        """§3.7: refuse to talk to an unknown protocol major before sending
        anything that acts (parse_status raises ProtocolError on a mismatch).
        Runs on open and again after every reopen: the reappearing port may be
        a different firmware (e.g. right after an IAP flash).

        Deliberately NOT through request(): its replug handling reopens, and
        reopening runs this check, so a port that keeps vanishing would
        recurse without bound. A failure here is final for this call."""
        try:
            frame = self._request_once(proto.CMD_STATUS, b"", (proto.RSP_STATUS,))
        except Timeout:
            self._resync()
            raise
        except (OSError, _WriteFailed) as e:
            raise DeviceError(f"port lost again right after (re)opening: {e}") from None
        self.proto_version = proto.parse_status(frame.payload).proto_version

    def close(self) -> None:
        self.link.close()

    def _resync(self) -> None:
        """After a timeout: let the device's inter-byte gap timeout expire
        (ESP_RX_GAP_MS = 50 ms) so it has abandoned any half frame, then drop
        anything still in flight. Otherwise the next request's bytes could
        land inside a stale frame, or a late reply be taken for its answer.
        Not after a NAK (stage-315): a NAK is a complete reply to a whole
        request (the firmware validates all of it first), nothing follows it,
        and the next request drops what the OS holds (stage-180)."""
        self._sleep(RX_GAP_S)
        self._settle()

    def _settle(self) -> None:
        self.link.drain()
        self.decoder = proto.Decoder()

    # ── binary protocol ───────────────────────────────────────────
    def request(self, cmd: int, payload: bytes = b"", expect=(proto.RSP_ACK,)) -> proto.Frame:
        """Send one frame, return the matching reply. NAK raises Nak.
        (One reply; request_many() for commands answered with several.)"""
        return self.request_many(cmd, payload, expect, 1)[0]

    def request_many(self, cmd: int, payload: bytes = b"", expect=(proto.RSP_ACK,),
                     count: int = 1) -> List[proto.Frame]:
        """Send one frame, return the `count` matching replies in order.
        A NAK at any point raises Nak (the firmware validates a whole request
        before answering, so a NAK never follows a partial answer).

        If the port vanishes (reboot, IAP flash, the firmware's CDC self-heal
        from #39 — all look like a replug) it is reopened once. The request is
        re-sent only when that cannot act twice: the write itself failed, or
        the command is a pure query. A BUTTON whose write went through but
        whose reply was lost is NOT re-sent (it may already have been
        pressed); that raises DeviceError instead.
        """
        if cmd != proto.CMD_STATUS:
            self._ensure_verified()
        try:
            return self._request_frames(cmd, payload, expect, count)
        except Timeout:
            self._resync()
            raise
        except _WriteFailed as e:
            self._reopen()
            return self._retry(cmd, payload, expect, e.__cause__, count)
        except OSError as e:
            if cmd not in IDEMPOTENT:
                # The frame left the host: whatever happens while reopening
                # (a NAK or timeout of the version check, no device) must not
                # replace "it may already have acted" with an error that reads
                # like this command's own refusal.
                note = ""
                try:
                    self._reopen()
                except Exception as re:
                    note = f"; reopen then failed: {re}"
                raise DeviceError(f"port lost after 0x{cmd:02X} was sent; not re-sending "
                                  f"(it may already have acted): {e}{note}") from None
            self._reopen()
            return self._retry(cmd, payload, expect, e, count)

    def _retry(self, cmd, payload, expect, first, count=1) -> List[proto.Frame]:
        try:
            return self._request_frames(cmd, payload, expect, count)
        except Timeout:
            self._resync()          # same rule as the first attempt: nothing stale survives
            raise
        except (OSError, _WriteFailed):
            raise DeviceError(f"port lost twice: {first}") from None

    def _reopen(self) -> None:
        """Reopen after the port vanished. The port that reappears is
        UNVERIFIED until its protocol major checks out; any failure of that
        check is final for this call and reported as a failed reconnect (a
        DeviceError, never a Nak that could read as the command's own
        refusal), and the next request re-checks before it sends anything."""
        checked = getattr(self, "proto_version", None) is not None
        self._verified = not checked
        self._description = None    # the port that comes back may be other firmware
        self._wave_one_byte = False
        self.link.reopen()
        self._settle()
        if checked:
            try:
                self._check_version()
            except (Timeout, Nak) as e:
                raise DeviceError(f"version check after reconnect failed: {e}") from None
            self._verified = True

    def _ensure_verified(self) -> None:
        if not getattr(self.link, "is_open", True):
            # G-410: an earlier reopen failed and left the port closed. Look
            # for it again (NoDevice if it does not come back) instead of
            # sending into a closed port.
            self._reopen()
        if not getattr(self, "_verified", True):
            try:
                self._check_version()
            except (Timeout, Nak) as e:
                raise DeviceError(f"device not verified since reconnect: {e}") from None
            self._verified = True

    def _write(self, data: bytes) -> None:
        try:
            self.link.write(data)
        except FlushFailed:
            raise                   # possibly delivered: the post-write path decides
        except OSError as e:
            raise _WriteFailed() from e

    def _request_once(self, cmd: int, payload: bytes, expect) -> proto.Frame:
        return self._request_frames(cmd, payload, expect, 1)[0]

    def _request_frames(self, cmd: int, payload: bytes, expect, count: int) -> List[proto.Frame]:
        # One feed() can return several frames (both channels of a waveform
        # in one USB read): every one is kept, none dropped after the first.
        wanted = set(expect)
        got: List[proto.Frame] = []
        # A reply that came after its request gave up (e.g. a set ACK after
        # the firmware's 1 s pause wait) must not answer this request: drop
        # what the OS holds and any half frame before the write. A reply still
        # on the wire is not covered (no sequence byte in the framing, G-80).
        try:
            self.link.discard_input()
        except OSError as e:
            raise _WriteFailed() from e     # nothing was sent: safe to re-send
        self.decoder = proto.Decoder()
        self._write(proto.encode(cmd, payload))
        deadline = time.monotonic() + self.timeout
        while time.monotonic() < deadline:
            chunk = self.link.read()
            if not chunk:
                continue
            for f in self.decoder.feed(chunk):
                if f.cmd == proto.RSP_NAK:
                    raise Nak(cmd, f.payload[0] if f.payload else 0xFF, f.payload[1:])
                if f.cmd in wanted:
                    got.append(f)
                    if len(got) == count:
                        return got
        what = f"{len(got)} of {count} replies" if count > 1 else "no reply"
        raise Timeout(f"{what} to 0x{cmd:02X} within {self.timeout:.1f} s "
                      f"(held {self.decoder.pending()} B, text {len(self.decoder.text)} B)")

    def ping(self) -> str:
        return self.request(proto.CMD_PING, expect=(proto.RSP_DATA,)).payload.decode("ascii", "replace")

    def status(self) -> proto.Status:
        return proto.parse_status(self.request(proto.CMD_STATUS, expect=(proto.RSP_STATUS,)).payload)

    def meter(self) -> proto.MeterReading:
        """One coherent multimeter reading (raises Nak NOT_READY before the first)."""
        return proto.parse_meter(self.request(proto.CMD_GET_METER, expect=(proto.RSP_METER_FRAME,)).payload)

    def waveform(self, mask: int = proto.WAVE_MASK_CH1,
                 newer_than: Optional[int] = None) -> List[proto.Waveform]:
        """One capture: a Waveform per channel in `mask` (bit0 CH1, bit1 CH2),
        CH1 first, all from the same acquisition (same frame_id).

        Raises Nak NO_CAPTURE_DATA when the scope has no real capture (never a
        demo trace), UNSUPPORTED_IN_MODE outside scope mode, NOT_READY if no
        tear-free copy could be taken.

        newer_than (stage-315): the frame_id the caller holds. When the record
        in force has that id the device sends nothing but Nak NO_NEW_DATA (not
        an error: ask again later). Firmware before stage-315 refuses that
        request form (BAD_LENGTH); the call then asks with the one-byte form,
        and so does every later call on this connection, so the caller can get
        the record it holds again and must still compare frame ids."""
        if not isinstance(mask, int) or not 1 <= mask <= 3:
            raise ValueError(f"channel mask {mask!r}: 1 = CH1, 2 = CH2, 3 = both")
        count = bin(mask).count("1")
        expect = (proto.RSP_WAVEFORM_FRAME,)
        frames = None
        if newer_than is not None and not self._wave_one_byte:
            if not isinstance(newer_than, int) or not 0 <= newer_than <= 0xFFFFFFFF:
                raise ValueError(f"newer_than {newer_than!r}: a frame id, 0..0xFFFFFFFF")
            try:
                frames = self.request_many(proto.CMD_GET_WAVEFORM,
                                           bytes([mask]) + newer_than.to_bytes(4, "little"),
                                           expect=expect, count=count)
            except Nak as e:
                if e.code != proto.ERR_BAD_LENGTH:
                    raise
                self._wave_one_byte = True      # old firmware: one-byte form from now on
        if frames is None:
            frames = self.request_many(proto.CMD_GET_WAVEFORM, bytes([mask]),
                                       expect=expect, count=count)
        waves = [proto.parse_waveform(f.payload) for f in frames]
        wanted = [c for c in (0, 1) if mask & (1 << c)]
        if [w.channel for w in waves] != wanted:
            raise proto.ProtocolError(f"asked for channels {[c + 1 for c in wanted]}, got "
                                      f"{[w.channel + 1 for w in waves]}")
        if len({w.frame_id for w in waves}) != 1:
            raise proto.ProtocolError("channels of one request carry different frame ids "
                                      f"{[w.frame_id for w in waves]}: not one capture")
        return waves

    def press(self, button) -> None:
        self.request(proto.CMD_BUTTON, bytes([proto.button_id(button)]))

    # ── control surface (M6) ──────────────────────────────────────
    def scope_state(self) -> proto.ScopeState:
        """Mode, timebase (display code AND the code in force), volts/div per
        channel, trigger, run/stop — as the firmware holds them."""
        return proto.parse_scope_state(
            self.request(proto.CMD_GET_SCOPE_STATE, expect=(proto.RSP_SCOPE_STATE,)).payload)

    # SET_MODE waits on the device for each injected MENU press to land
    # (up to 0.8 s each, at most 5): allow for it.
    MODE_TIMEOUT_S = 5.0
    # The scope sets wait on the device for the acquisition pause (up to 1 s,
    # G-300) before they answer; 1.5 s let a late ACK answer the next request.
    # ASSUMPTION (stage-180): 3 s covers the pause wait and the transfer.
    SET_TIMEOUT_S = 3.0

    def _request_slow(self, cmd: int, payload: bytes, timeout: float) -> proto.Frame:
        old, self.timeout = self.timeout, max(self.timeout, timeout)
        try:
            return self.request(cmd, payload)
        finally:
            self.timeout = old

    def set_mode(self, mode) -> int:
        """Device mode by injected MENU presses; returns the mode id now in force.
        A press that does not land raises Nak NOT_READY; from stage-300 firmware its
        `mode_reached` says where the unit stopped (it may have moved)."""
        target = proto.mode_id(mode)
        self._request_slow(proto.CMD_SET_MODE, proto.payload_set_mode(mode), self.MODE_TIMEOUT_S)
        return target

    def set_timebase(self, code: int) -> None:
        """reg 0x01 code 0x00..0x14; ACK means the FPGA runs at it."""
        self._request_slow(proto.CMD_SET_TIMEBASE, proto.payload_set_timebase(code), self.SET_TIMEOUT_S)

    def set_vdiv(self, channel: int, range_idx: int) -> None:
        self._request_slow(proto.CMD_SET_VDIV, proto.payload_set_vdiv(channel, range_idx),
                           self.SET_TIMEOUT_S)

    def set_trigger(self, mode, edge="rising", source="CH1", level: int = 0) -> None:
        self._request_slow(proto.CMD_SET_TRIGGER, proto.payload_set_trigger(mode, edge, source, level),
                           self.SET_TIMEOUT_S)

    def run_stop(self, running: bool) -> None:
        self._request_slow(proto.CMD_RUN_STOP, proto.payload_run_stop(running), self.SET_TIMEOUT_S)

    # ── device description (stage-086) ────────────────────────────
    def description(self, refresh: bool = False) -> proto.Description:
        """Rates and tiers of every timebase code, BNC volts/div and tiers of
        every range, the trigger scale and the probe factors, in one request.
        Cached per connection (the tables are fixed in the firmware image; a
        reconnect drops the cache). The probe factor in it is a snapshot: the
        unit's own menu can change it, so read scope_state().probe for a live
        value, or pass refresh=True."""
        if self._description is None or refresh:
            self._description = proto.parse_description(
                self.request(proto.CMD_GET_DESCRIPTION, expect=(proto.RSP_DESCRIPTION,)).payload)
        return self._description

    def set_probe(self, channel: int, factor: int) -> None:
        """x1 or x10, the same field the unit's probe menu writes."""
        payload = proto.payload_set_probe(channel, factor)
        self._description = None    # its probe section is now stale
        self._request_slow(proto.CMD_SET_PROBE, payload, self.SET_TIMEOUT_S)

    def set_coupling(self, channel: int, coupling) -> None:
        """DC or AC (0|1, or "dc"/"ac") on channel 1|2: the relay the unit's
        CH1/CH2 keys toggle (stage-351, API level 6). Scope mode only; read
        scope_state().coupling for the value in force. Older firmware answers
        NAK UNKNOWN_CMD."""
        payload = proto.payload_set_coupling(channel, coupling)
        self._request_slow(proto.CMD_SET_COUPLING, payload, self.SET_TIMEOUT_S)

    # ── meter function (stage-272) ────────────────────────────────
    def meter_function(self, id_or_name) -> proto.MeterFunction:
        """The function `id_or_name` names on this firmware (description
        section 5): an id 0..10, or a name with case, '-', '_' and spaces
        ignored ('dc-voltage', 'Resistance'). ValueError when the firmware
        does not list it (firmware before stage-272 lists none)."""
        return self.description().meter_function(id_or_name)

    def set_meter_function(self, id_or_name) -> proto.MeterFunction:
        """Select a meter function, as the Function softkey does. Needs meter
        mode (else Nak UNSUPPORTED_IN_MODE). ACK means queued: the meter chip
        takes ~1.4 s (up to ~4.5 s) and reads NOT_READY meanwhile; a reading
        whose `submode` equals the id is from the new function. Refused
        (Nak BAD_ARG) for a function the firmware marks not usable."""
        f = self.meter_function(id_or_name)
        self._request_slow(proto.CMD_SET_METER_MODE, proto.payload_set_meter_mode(f.id),
                           self.SET_TIMEOUT_S)
        return f

    # ── signal generator (stage-282) ──────────────────────────────
    def siggen(self) -> proto.SiggenState:
        """Waveform, frequency, amplitude, duty, output switch, owner and the
        frequency the timer makes, as the firmware holds them."""
        return proto.parse_siggen_state(
            self.request(proto.CMD_GET_SIGGEN, expect=(proto.RSP_SIGGEN_STATE,)).payload)

    def siggen_waveform(self, id_or_name) -> proto.SiggenWaveform:
        """The waveform `id_or_name` names on this firmware (description
        section 6). ValueError when the firmware lists none (before stage-282)
        or not this one."""
        info = self.description().siggen
        if info is None:
            raise ValueError("this firmware does not describe a signal generator (needs stage-282 "
                             "firmware, API level 3)")
        return info.waveform(id_or_name)

    def set_siggen(self, waveform=None, freq_hz: Optional[float] = None,
                   amp_v: Optional[float] = None, duty_pct: Optional[int] = None,
                   output_on: Optional[bool] = None) -> proto.SiggenState:
        """Set the generator; None keeps the value the unit has now (one
        GET_SIGGEN first). Needs signal generator mode (else Nak
        UNSUPPORTED_IN_MODE). Returns the values in force: the firmware rounds
        to whole Hz and 0.1 V and clamps to its limits. Output that this call
        turns on goes off about 3 s after this program stops talking to the
        unit (host lease): keep polling siggen() to hold it."""
        wid = None if waveform is None else self.siggen_waveform(waveform).id
        cur = None
        if None in (wid, freq_hz, amp_v, duty_pct, output_on):
            cur = self.siggen()
        payload = proto.payload_set_siggen(
            cur.waveform if wid is None else wid,
            cur.freq_mhz if freq_hz is None else int(round(freq_hz * 1000)),
            cur.amp_mvpp if amp_v is None else int(round(amp_v * 1000)),
            cur.duty_pct if duty_pct is None else int(duty_pct),
            cur.output_on if output_on is None else bool(output_on))
        old, self.timeout = self.timeout, max(self.timeout, self.SET_TIMEOUT_S)
        try:
            return proto.parse_siggen_state(
                self.request(proto.CMD_SET_SIGGEN, payload, expect=(proto.RSP_SIGGEN_STATE,)).payload)
        finally:
            self.timeout = old

    # ── ASCII shell (same port; §3.2 keeps it alive next to the protocol) ──
    def shell(self, line: str, timeout: float = 3.0) -> str:
        """Run one shell command and return its output (echo and prompt stripped).

        Terminated with CR only: the firmware treats CR and LF each as a line
        end, so CRLF would print a second, empty prompt. After a replug the
        line is re-sent only if its write failed or it is in READ_ONLY_SHELL;
        e.g. `fwswap b` drops the port by design and must not run twice."""
        if "\n" in line or "\r" in line:
            raise ValueError("one command per call")
        if not line.isascii():
            raise ValueError("shell lines are ASCII only")
        why = shell_refusal(line)
        if why is not None:
            raise ShellRefused(f"refused: '{line}' is never sent to the unit ({why}); "
                               "nothing was sent")
        self._ensure_verified()
        try:
            return self._shell_once(line, timeout)
        except _WriteFailed as e:
            self._reopen()
            return self._shell_retry(line, timeout, e.__cause__)
        except OSError as e:
            if line.strip() not in READ_ONLY_SHELL:
                note = ""
                try:
                    self._reopen()
                except Exception as re:
                    note = f"; reopen then failed: {re}"
                raise DeviceError(f"port lost after '{line}' was sent; not re-sending "
                                  f"(it may already have acted): {e}{note}") from None
            self._reopen()
            return self._shell_retry(line, timeout, e)

    def _shell_retry(self, line, timeout, first) -> str:
        try:
            return self._shell_once(line, timeout)
        except (OSError, _WriteFailed):
            raise DeviceError(f"port lost twice: {first}") from None

    def _shell_once(self, line: str, timeout: float) -> str:
        self.link.drain(quiet=0.05, max_wait=0.3)
        self._write(line.encode("ascii") + b"\r")
        text = self._read_until_prompt(timeout).decode("utf-8", "replace")
        if text.startswith(line):
            text = text[len(line):]
        text = text.strip("\r\n")
        while text.endswith("> ") or text.endswith(">"):          # any extra empty prompts
            text = text[:text.rfind(">")].rstrip("\r\n ")
        return text

    def flash_dump(self, addr: int, length: int, timeout: float = 5.0,
                   header_timeout: float = 2.0) -> bytes:
        """`length` (1..4096) bytes of the W25Q flash at `addr`, with one
        `flash dump` command. Read only.

        The reply is `FLASHDUMP <n>` and then n raw bytes (they can be 0xAA
        or shell text), so it is read directly, never through the frame
        decoder or shell(). No header within `header_timeout` s, or fewer
        than n bytes within `timeout` s, raises Timeout: the caller reads the
        chunk again. The command only reads, so after a replug it is sent
        again one time (the rule of screenshot())."""
        if not 1 <= length <= FLASH_DUMP_MAX:
            raise ValueError(f"flash dump length {length}: must be 1..{FLASH_DUMP_MAX}")
        if addr < 0 or addr + length > W25Q_SIZE:
            raise ValueError(f"flash dump 0x{addr:X} + {length}: outside the 16 MiB chip")
        self._ensure_verified()
        return self._with_reopen(lambda: self._flash_dump_once(addr, length, timeout, header_timeout))

    def _flash_dump_once(self, addr: int, length: int, timeout: float, header_timeout: float) -> bytes:
        cmd = "flash dump 0x%06X %d" % (addr, length)
        self.link.discard_input()       # an old prompt or a late reply
        self._write(cmd.encode("ascii") + b"\r")
        buf = bytearray()
        t0 = time.monotonic()
        m = None
        while not m and time.monotonic() - t0 < min(timeout, header_timeout):
            buf += self.link.read()
            m = FLASH_HDR.search(buf)
            if not m and b"Usage: flash dump" in buf:
                self._settle()
                raise DeviceError(f"the unit refused '{cmd}'")
        if not m:
            self._settle()
            raise Timeout(f"{cmd}: no FLASHDUMP header within {min(timeout, header_timeout):.1f} s "
                          f"(got {bytes(buf[-40:])!r})")
        n = int(m.group(1))
        rest = bytearray(buf[m.end():])
        while len(rest) < n and time.monotonic() - t0 < timeout:
            rest += self.link.read(n - len(rest))
        if n != length or len(rest) < n:
            self._settle()
            raise Timeout(f"{cmd}: got {min(len(rest), n)} of {length} B within {timeout:.1f} s")
        tail = bytearray(rest[n:])      # then the shell prompt: take it, so the next
        t1 = time.monotonic()           # command starts on a quiet link
        while not tail.endswith(PROMPT) and time.monotonic() - t1 < 0.5:
            tail += self.link.read()
        return bytes(rest[:n])

    def _with_reopen(self, fn, cancel=None):
        """For screenshot() and flash_dump() only: `screen dumpbin` and
        `flash dump` are read-only, so they may be re-run after a replug."""
        try:
            return fn()
        except (OSError, _WriteFailed) as e:
            if cancel is not None and cancel():
                raise Cancelled("screenshot cancelled") from None
            self._reopen()
            try:
                return fn()
            except (OSError, _WriteFailed):
                raise DeviceError(f"port lost twice: {e}") from None

    def _read_until_prompt(self, timeout: float) -> bytes:
        buf = bytearray()
        deadline = time.monotonic() + timeout
        quiet_since = None
        while time.monotonic() < deadline:
            chunk = self.link.read()
            if chunk:
                buf += chunk
                quiet_since = None
                continue
            if buf.endswith(PROMPT):
                if quiet_since is None:
                    quiet_since = time.monotonic()
                elif time.monotonic() - quiet_since > 0.1:
                    return bytes(buf[:-len(PROMPT)])
        raise Timeout(f"shell: no prompt within {timeout:.1f} s (got {bytes(buf[-60:])!r})")

    def screenshot(self, region: Optional[Tuple[int, int, int, int]] = None,
                   attempts: int = 3, timeout: float = 20.0, header_timeout: float = 2.0,
                   cancel: Optional[Callable[[], bool]] = None) -> Screen:
        """The device's own framebuffer via `screen dumpbin`, CRC-checked.

        The dump is raw bytes (it can contain 0xAA), so it is read directly,
        never through the frame decoder. A live trace can change the screen
        during the dump and fail the device's CRC: retried `attempts` times.
        An attempt with no SCREENBIN header within `header_timeout` s fails
        at once (not after `timeout`). `cancel()` is checked between attempts
        and in each wait loop; True raises Cancelled.
        """
        self._ensure_verified()     # same rule as every other request
        return self._with_reopen(
            lambda: self._screenshot_once(region, attempts, timeout, header_timeout, cancel), cancel)

    def _screenshot_once(self, region, attempts: int, timeout: float, header_timeout: float = 2.0,
                         cancel: Optional[Callable[[], bool]] = None) -> Screen:
        """Prefer a frame whose header CRC matches (consistent). On a live
        screen that may never happen: then accept a frame whose TRAILER CRC
        (firmware: CRC of the bytes actually sent) matches — transport intact,
        frame possibly torn — and mark it torn instead of failing. Firmware
        without the trailer behaves as before (header CRC or failure)."""
        cmd = "screen dumpbin" + ("" if region is None else " %d %d %d %d" % tuple(region))
        last = ""
        torn_frame = None

        def stop() -> bool:
            if cancel is not None and cancel():
                raise Cancelled("screenshot cancelled")
            return False

        for _ in range(attempts):
            stop()
            self.link.drain(quiet=0.05, max_wait=0.3)
            self._write(cmd.encode() + b"\r")
            buf = bytearray()
            t0 = time.monotonic()
            m = None
            while time.monotonic() - t0 < min(timeout, header_timeout) and not m and not stop():
                buf += self.link.read()
                m = SCREEN_HDR.search(buf)
            if not m:
                last = "no SCREENBIN header"
                continue
            x, y, w, h, n = (int(m.group(i)) for i in range(1, 6))
            crc_hdr = int(m.group(6), 16)
            rest = bytearray(buf[m.end():])
            while len(rest) < n and time.monotonic() - t0 < timeout and not stop():
                rest += self.link.read(n - len(rest))
            data = bytes(rest[:n])
            tail = bytearray(rest[n:])
            end = SCREEN_END.search(tail)
            while not end and time.monotonic() - t0 < min(timeout, 3.0) and not stop():
                tail += self.link.read()
                end = SCREEN_END.search(tail)
            self._settle()
            if len(data) != n:
                last = f"short capture ({len(data)}/{n} B)"
                continue
            got = zlib.crc32(data) & 0xFFFFFFFF
            if got == crc_hdr:
                return Screen(x, y, w, h, data)
            if end and end.group(1) and got == int(end.group(1), 16):
                torn_frame = Screen(x, y, w, h, data, torn=True)
                last = "screen changed during capture"
                continue
            last = f"CRC mismatch (transport): got {got:08X}"
        if torn_frame is not None:
            return torn_frame
        raise DeviceError(f"screenshot failed after {attempts} attempts: {last}")
