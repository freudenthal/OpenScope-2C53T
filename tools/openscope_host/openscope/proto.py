"""OpenScope remote protocol: framing, constants and payload codecs.

Pure functions over bytes — no I/O, fully testable without hardware
(docs/design/remote_protocol.md §3.3, §4.1).

Frame:  0xAA | cmd | len_hi | len_lo | payload | checksum
        checksum = XOR of cmd, len_hi, len_lo and every payload byte.
The length is big-endian (as the firmware parser decodes it); multi-byte
values inside payloads are little-endian (§3.3).
"""
from __future__ import annotations

import statistics
import struct
from dataclasses import dataclass
from typing import List, Optional, Tuple

SYNC = 0xAA
HEADER_LEN = 4
MAX_TX_PAYLOAD = 256        # device receive cap (ESP_MAX_PAYLOAD): host->device only
# Device->host is not capped by the firmware, but no reply this host asks for
# is larger (a WAVEFORM_FRAME is 24 + 1024 = 1048 B). Bounding it matters: a stray 0xAA in
# shell text followed by bytes that read as a huge length would otherwise make
# the decoder wait for data that never comes and hide every good frame after.
MAX_RX_PAYLOAD = 4096

PROTO_MAJOR = 1             # STATUS byte 0; refuse other majors (§3.7)

# Host -> device
CMD_PING = 0x01
CMD_STATUS = 0x08
CMD_BUTTON = 0x0A
CMD_GET_METER = 0x21
CMD_GET_WAVEFORM = 0x22
CMD_GET_SCOPE_STATE = 0x23
CMD_SET_MODE = 0x24
CMD_SET_TIMEBASE = 0x25
CMD_SET_VDIV = 0x26
CMD_SET_TRIGGER = 0x27
CMD_SET_METER_MODE = 0x28      # stage-272: u8 function (description section 5)
CMD_RUN_STOP = 0x29
CMD_GET_DESCRIPTION = 0x2A     # stage-086
CMD_SET_PROBE = 0x2B
CMD_GET_SIGGEN = 0x2C          # stage-282: -> SIGGEN_STATE
CMD_SET_SIGGEN = 0x2D          # stage-282: 9 B -> SIGGEN_STATE (values in force)
CMD_SET_COUPLING = 0x2E        # stage-351 (API level 6): u8 channel 1|2, u8 0 DC | 1 AC

# Device -> host
RSP_ACK = 0x81
RSP_NAK = 0x82
RSP_DATA = 0x83
RSP_STATUS = 0x85
RSP_METER_FRAME = 0x90
RSP_WAVEFORM_FRAME = 0x91
RSP_SCOPE_STATE = 0x92
RSP_DESCRIPTION = 0x94
RSP_SIGGEN_STATE = 0x95        # stage-282

ERRORS = {
    0x01: "UNKNOWN_CMD",
    0x02: "BAD_CHECKSUM",
    0x03: "BAD_LENGTH",
    0x04: "FLASH_WRITE",
    0x05: "FLASH_FULL",
    0x06: "INVALID_SLOT",
    0x07: "NOT_READY",
    0x08: "TRANSFER_ACTIVE",
    0x09: "UNSUPPORTED",
    0x0A: "TIMEOUT",
    0x0B: "NO_CAPTURE_DATA",
    0x0C: "UNSUPPORTED_IN_MODE",
    0x0D: "BAD_ARG",
    0x0E: "NO_NEW_DATA",       # stage-315: not an error (GET_WAVEFORM newer_than)
}
ERR_BAD_LENGTH = 0x03
ERR_NO_NEW_DATA = 0x0E

# button_id_t (firmware/src/ui/ui.h) == ESP_BTN_* (esp_comm.h)
BUTTONS = {
    "CH1": 1, "CH2": 2, "MOVE": 3, "SELECT": 4, "TRIGGER": 5, "PRM": 6,
    "AUTO": 7, "SAVE": 8, "MENU": 9, "UP": 10, "DOWN": 11, "LEFT": 12,
    "RIGHT": 13, "OK": 14, "POWER": 15,
}

MODES = {0: "scope", 1: "meter", 2: "siggen", 3: "settings"}

FLAG_CHARGING = 0x01
FLAG_CAPTURE_READY = 0x02
FLAG_BATT_CRITICAL = 0x04
FLAG_BATT_UNKNOWN = 0x08


class ProtocolError(Exception):
    """A frame or payload that cannot be what it claims to be."""


def checksum(data: bytes) -> int:
    c = 0
    for b in data:
        c ^= b
    return c


def encode(cmd: int, payload: bytes = b"") -> bytes:
    """One host->device frame. Refuses payloads the device would drop."""
    if not 0 <= cmd <= 0xFF:
        raise ValueError(f"cmd out of range: {cmd}")
    if len(payload) > MAX_TX_PAYLOAD:
        raise ValueError(f"payload {len(payload)} B exceeds the device receive cap "
                         f"({MAX_TX_PAYLOAD} B); it would be NAKed as BAD_LENGTH")
    body = bytes([cmd, len(payload) >> 8, len(payload) & 0xFF]) + bytes(payload)
    return bytes([SYNC]) + body + bytes([checksum(body)])


@dataclass(frozen=True)
class Frame:
    cmd: int
    payload: bytes


class Decoder:
    """Incremental decoder for the device->host stream.

    The stream is shared with the ASCII shell, so bytes outside frames are
    expected (banner, echoes, prompts) and are collected as `text`. A byte
    0xAA that does not start a frame with a valid checksum is treated as
    noise: the decoder skips exactly that byte and rescans, so one corrupt
    or truncated frame cannot hide the next good one (resync).

    A frame is only returned once its checksum byte has arrived and matches.
    `text` keeps only the last TEXT_CAP bytes (nothing takes it on a long
    poll loop, so it must not grow without bound).
    """
    TEXT_CAP = 4096

    def __init__(self, max_payload: int = MAX_RX_PAYLOAD):
        self._buf = bytearray()
        self.max_payload = max_payload
        self.text = bytearray()
        self.bad_checksum = 0
        self.resyncs = 0

    def feed(self, data: bytes) -> List[Frame]:
        self._buf += data
        frames: List[Frame] = []
        while True:
            i = self._buf.find(SYNC)
            if i < 0:
                self.text += self._buf
                self._buf.clear()
                self._cap_text()
                return frames
            if i:
                self.text += self._buf[:i]
                del self._buf[:i]
            if len(self._buf) < HEADER_LEN:
                self._cap_text()
                return frames                       # wait for the header
            n = (self._buf[2] << 8) | self._buf[3]
            if n > self.max_payload:
                self._skip_sync()
                continue
            total = HEADER_LEN + n + 1
            if len(self._buf) < total:
                self._cap_text()
                return frames                       # truncated so far: never accept
            body = bytes(self._buf[1:HEADER_LEN + n])
            if checksum(body) != self._buf[total - 1]:
                self.bad_checksum += 1
                self._skip_sync()
                continue
            frames.append(Frame(self._buf[1], bytes(self._buf[HEADER_LEN:HEADER_LEN + n])))
            del self._buf[:total]

    def _cap_text(self) -> None:
        if len(self.text) > self.TEXT_CAP:
            del self.text[:-self.TEXT_CAP]

    def pending(self) -> int:
        """Bytes held back waiting for the rest of a possible frame."""
        return len(self._buf)

    def take_text(self) -> bytes:
        t = bytes(self.text)
        self.text.clear()
        return t

    def _skip_sync(self) -> None:
        # The 0xAA was not a frame start: it is text/noise. Keep scanning after it.
        self.resyncs += 1
        self.text.append(self._buf[0])
        del self._buf[:1]


@dataclass(frozen=True)
class Status:
    proto_version: int
    mode: int
    battery_pct: int
    flags: int
    battery_mv: int
    uptime_ms: int
    usb_tx_stalls: int
    usb_heals: int
    fw_version: str

    @property
    def mode_name(self) -> str:
        return MODES.get(self.mode, f"unknown({self.mode})")

    @property
    def charging(self) -> bool:
        return bool(self.flags & FLAG_CHARGING)

    @property
    def capture_ready(self) -> bool:
        return bool(self.flags & FLAG_CAPTURE_READY)

    @property
    def battery_critical(self) -> bool:
        return bool(self.flags & FLAG_BATT_CRITICAL)

    @property
    def battery_known(self) -> bool:
        return not (self.flags & FLAG_BATT_UNKNOWN)


STATUS_FIXED = struct.Struct("<BBBBHIIHB")   # 17 bytes, esp_comm.h STATUS v1


def parse_status(payload: bytes) -> Status:
    if len(payload) < STATUS_FIXED.size:
        raise ProtocolError(f"STATUS too short: {len(payload)} B < {STATUS_FIXED.size}")
    (ver, mode, pct, flags, mv, up, stalls, heals, fw_len) = STATUS_FIXED.unpack_from(payload)
    if ver != PROTO_MAJOR:
        raise ProtocolError(f"device speaks protocol v{ver}, this tool speaks v{PROTO_MAJOR}")
    if len(payload) != STATUS_FIXED.size + fw_len:
        raise ProtocolError(f"STATUS length {len(payload)} != {STATUS_FIXED.size} + fw_len {fw_len}")
    fw = payload[STATUS_FIXED.size:].decode("ascii", "replace")
    return Status(ver, mode, pct, flags, mv, up, stalls, heals, fw)


RESULT_CLASSES = {0: "none", 1: "normal", 2: "underrange", 3: "overrange", 4: "invalid",
                  5: "overload", 6: "blank", 7: "continuity"}
METER_FIXED = struct.Struct("<IfhBBBBBB")   # 16 bytes up to and including unit_len


@dataclass(frozen=True)
class MeterReading:
    update_count: int
    value: float
    raw_bcd: int
    decimal_pos: int
    result_class: int
    flags: int
    submode: int
    unit_variant: int
    unit: str
    display: str

    @property
    def result(self) -> str:
        return RESULT_CLASSES.get(self.result_class, f"class{self.result_class}")

    @property
    def negative(self) -> bool:
        return bool(self.flags & 0x01)

    @property
    def ac(self) -> bool:
        return bool(self.flags & 0x02)

    @property
    def autorange(self) -> bool:
        return bool(self.flags & 0x04)

    @property
    def hold(self) -> bool:
        return bool(self.flags & 0x08)


def parse_meter(payload: bytes) -> MeterReading:
    if len(payload) < METER_FIXED.size + 1:
        raise ProtocolError(f"METER_FRAME too short: {len(payload)} B")
    (count, value, bcd, dp, cls, flags, sub, var, unit_len) = METER_FIXED.unpack_from(payload)
    i = METER_FIXED.size
    unit = payload[i:i + unit_len]
    i += unit_len
    if i >= len(payload):
        raise ProtocolError("METER_FRAME truncated before display text")
    disp_len = payload[i]
    disp = payload[i + 1:i + 1 + disp_len]
    if len(unit) != unit_len or len(disp) != disp_len or i + 1 + disp_len != len(payload):
        raise ProtocolError("METER_FRAME length does not match its string lengths")
    return MeterReading(count, value, bcd, dp, cls, flags, sub, var,
                        unit.decode("ascii", "replace"), disp.decode("ascii", "replace"))


# ── WAVEFORM_FRAME v1 (esp_comm.h, remote_protocol.md §3.5) ─────────────
WAVE_FIXED = struct.Struct("<IBBBBHHIIHH")     # 24 bytes; header_len may grow
WAVE_MASK_CH1, WAVE_MASK_CH2 = 0x01, 0x02

WAVE_FLAG_CALIBRATED = 0x01        # per-unit calibration (always 0 today)
WAVE_FLAG_TB_MEASURED = 0x02       # sample_rate_hz: bench-measured, tier MEASURED
WAVE_FLAG_VDIV_MEASURED = 0x04     # uv_per_div: bench-measured, tier MEASURED
WAVE_FLAG_SYNTHETIC = 0x08         # never sent by the firmware; refused here if seen
WAVE_FLAG_TB_PROVISIONAL = 0x10    # rate right order of magnitude only
WAVE_FLAG_VDIV_PROVISIONAL = 0x20
WAVE_FLAG_TIME_ORDERED = 0x40      # hardware trigger at index 512
WAVE_FLAG_TB_DISAGREES = 0x80      # display timebase != the one in force: rate withheld


def channel_mask(channels) -> int:
    """(1,), [1, 2], "1,2", 3 -> the GET_WAVEFORM mask byte (bit0 CH1, bit1 CH2)."""
    if isinstance(channels, int):
        chans = [channels]
    elif isinstance(channels, str):
        chans = [c for c in channels.replace(" ", "").split(",") if c]
    else:
        chans = list(channels)
    mask = 0
    for c in chans:
        n = int(str(c).upper().replace("CH", ""))
        if n not in (1, 2):
            raise ValueError(f"channel {c!r}: the 2C53T has CH1 and CH2")
        mask |= 1 << (n - 1)
    if not mask:
        raise ValueError("no channel requested")
    return mask


@dataclass(frozen=True)
class Waveform:
    """One channel of one capture, exactly as the instrument reported it.

    `samples` are raw unsigned ADC counts. Volts need a gain AND a zero point;
    only the gain has been measured (bench unit #1), so `volts_per_count` gives
    amplitudes (Vpp), never absolute volts."""
    frame_id: int
    channel: int                # 0 = CH1, 1 = CH2
    flags: int
    timebase_idx: int           # reg 0x01 code in force
    vdiv_idx: int
    sample_count: int
    header_len: int
    sample_rate_hz: int         # 0 = no trustworthy rate
    uv_per_div: int             # 0 = no volts meaning on this range
    counts_per_div: int
    head_skip: int              # samples [0, head_skip) are the record-head defect
    samples: bytes

    @property
    def channel_name(self) -> str:
        return f"CH{self.channel + 1}"

    @property
    def calibrated(self) -> bool:
        return bool(self.flags & WAVE_FLAG_CALIBRATED)

    @property
    def timebase_measured(self) -> bool:
        return bool(self.flags & WAVE_FLAG_TB_MEASURED)

    @property
    def timebase_provisional(self) -> bool:
        return bool(self.flags & WAVE_FLAG_TB_PROVISIONAL)

    @property
    def vdiv_measured(self) -> bool:
        return bool(self.flags & WAVE_FLAG_VDIV_MEASURED)

    @property
    def vdiv_provisional(self) -> bool:
        return bool(self.flags & WAVE_FLAG_VDIV_PROVISIONAL)

    @property
    def time_ordered(self) -> bool:
        return bool(self.flags & WAVE_FLAG_TIME_ORDERED)

    @property
    def timebase_disagrees(self) -> bool:
        return bool(self.flags & WAVE_FLAG_TB_DISAGREES)

    @property
    def timebase_tier(self) -> str:
        return "measured" if self.timebase_measured else (
            "provisional" if self.timebase_provisional else "none")

    @property
    def vdiv_tier(self) -> str:
        return "measured" if self.vdiv_measured else (
            "provisional" if self.vdiv_provisional else "none")

    @property
    def volts_per_count(self) -> Optional[float]:
        """Gain (bench unit #1) INCLUDING the channel's probe setting, which is not on the
        wire (C-100, G-280: x10 on CH1 of the bench unit); None if unmeasured."""
        if not self.uv_per_div or not self.counts_per_div:
            return None
        return self.uv_per_div / 1e6 / self.counts_per_div

    @property
    def seconds_per_sample(self) -> Optional[float]:
        return 1.0 / self.sample_rate_hz if self.sample_rate_hz else None

    @property
    def body(self) -> bytes:
        """The samples outside the known head defect — what to analyse."""
        return self.samples[min(self.head_skip, len(self.samples)):]

    def header(self) -> dict:
        return {
            "frame_id": self.frame_id, "channel": self.channel_name, "flags": self.flags,
            "timebase_idx": self.timebase_idx, "vdiv_idx": self.vdiv_idx,
            "sample_count": self.sample_count, "sample_rate_hz": self.sample_rate_hz or None,
            "timebase_tier": self.timebase_tier, "timebase_disagrees": self.timebase_disagrees,
            "uv_per_div": self.uv_per_div or None, "vdiv_tier": self.vdiv_tier,
            "counts_per_div": self.counts_per_div, "head_skip": self.head_skip,
            "time_ordered": self.time_ordered, "calibrated": self.calibrated,
        }

    def summary(self) -> dict:
        """Compact, honest description for a reader that will not plot 1024
        numbers: statistics over the body only, a period from level crossings,
        and volts/Hz only where the instrument has a measured number for them."""
        body = self.body
        out: dict = {"analysed_from": min(self.head_skip, len(self.samples)), "n": len(body)}
        if not body:
            out["note"] = "no samples outside the record-head defect"
            return out
        lo, hi = min(body), max(body)
        mean = sum(body) / len(body)
        out.update(min_counts=lo, max_counts=hi, mean_counts=round(mean, 2), span_counts=hi - lo)
        if lo == 0 or hi == 255:
            out["clipped"] = True       # railed: amplitude and period are lower bounds at best
        k = self.volts_per_count
        if k is not None:
            out["vpp_volts"] = round((hi - lo) * k, 4)
            out["vpp_note"] = ("from the bench-unit-#1 gain of this range (" + self.vdiv_tier +
                               "); uncalibrated for this unit, zero point unknown")
        else:
            out["vpp_volts"] = None
            out["vpp_note"] = (f"range {self.vdiv_idx} has no measured volts/div: "
                               "amplitudes are raw ADC counts")
        periods = single_periods(body)
        period = mean_within_median(periods)
        out["period_samples"] = None if period is None else round(period, 2)
        if period is None:
            out["period_note"] = "no repeating crossings found (flat, noise, or < 2 periods in the record)"
        else:
            # G-240: a record that is not time-ordered may hold a seam, which cuts one
            # period; the median filter drops it. The value uses the filter either way.
            out["period_method"] = "time_ordered" if self.time_ordered else "median_filtered"
            if not self.time_ordered:
                med = statistics.median(periods)
                kept = sum(1 for p in periods if abs(p - med) < 0.1 * med)
                out["period_note"] = (
                    "record is not time-ordered (it may hold a seam): the period is the mean of "
                    f"the single periods within 10 % of their median ({kept} of {len(periods)} kept)")
        if period is None:
            return out
        if self.sample_rate_hz:
            out["frequency_hz"] = round(self.sample_rate_hz / period, 3)
            out["frequency_note"] = f"timebase rate {self.timebase_tier} (bench unit #1)"
        else:
            out["frequency_hz"] = None
            out["frequency_note"] = (
                "display and hardware timebase disagree: rate withheld" if self.timebase_disagrees
                else f"timebase code 0x{self.timebase_idx:02X} has no trustworthy sample rate: "
                     "period is in samples only")
        return out


def estimate_period(samples, min_span: int = 4) -> Optional[float]:
    """Period, in samples, from the rising crossings of the midpoint, with
    hysteresis of a quarter of the span so noise near the level cannot add
    crossings. Linear interpolation puts each crossing between samples. The
    value is the mean of the single periods within 10 % of their median
    (openscope-bench/capture_stats.py, stage-255): a seam that cuts one period
    cannot bias it (G-240). None when the record is flat (< min_span counts),
    holds < 2 full periods, or no period lies near the median."""
    return mean_within_median(single_periods(samples, min_span))


def mean_within_median(periods: List[float]) -> Optional[float]:
    """Mean of the values within 10 % of their median; None if < 2 values or none."""
    if len(periods) < 2:
        return None
    med = statistics.median(periods)
    good = [p for p in periods if abs(p - med) < 0.1 * med]
    return sum(good) / len(good) if good else None


def single_periods(samples, min_span: int = 4) -> List[float]:
    """Intervals between successive rising crossings (estimate_period's rule);
    empty when the record is flat or holds < 2 full periods."""
    if len(samples) < 3:
        return []
    lo, hi = min(samples), max(samples)
    if hi - lo < min_span:
        return []
    mid = (lo + hi) / 2.0
    hyst = (hi - lo) / 4.0
    armed = False
    crossings: List[float] = []
    for i in range(1, len(samples)):
        a, b = samples[i - 1], samples[i]
        if b <= mid - hyst:
            armed = True
        if armed and a < mid <= b:
            crossings.append(i - 1 + (mid - a) / (b - a))
            armed = False
    if len(crossings) < 3:              # >= 2 full periods
        return []
    return [b - a for a, b in zip(crossings, crossings[1:])]


def parse_waveform(payload: bytes) -> Waveform:
    if len(payload) < WAVE_FIXED.size:
        raise ProtocolError(f"WAVEFORM_FRAME too short: {len(payload)} B < {WAVE_FIXED.size}")
    (fid, ch, flags, tb, vdiv, count, hlen, rate, uv, cpd, skip) = WAVE_FIXED.unpack_from(payload)
    if hlen < WAVE_FIXED.size:
        raise ProtocolError(f"WAVEFORM_FRAME header_len {hlen} < {WAVE_FIXED.size}")
    if len(payload) != hlen + count:
        raise ProtocolError(f"WAVEFORM_FRAME length {len(payload)} != header {hlen} + {count} samples")
    if ch not in (0, 1):
        raise ProtocolError(f"WAVEFORM_FRAME channel {ch}: the 2C53T has CH1 and CH2")
    if flags & WAVE_FLAG_SYNTHETIC:
        # The firmware refuses rather than sends these (§2.3). A frame that
        # says it is not a capture is never handed to a caller as data.
        raise ProtocolError("device sent a frame flagged SYNTHETIC; refusing it (not a capture)")
    if fid == 0:
        raise ProtocolError("WAVEFORM_FRAME with frame_id 0: no committed record behind it")
    return Waveform(fid, ch, flags, tb, vdiv, count, hlen, rate, uv, cpd, skip,
                    bytes(payload[hlen:hlen + count]))


# ── Control surface (M6): GET_SCOPE_STATE and the scope sets ──────────────
# Layouts: firmware/src/drivers/esp_comm.h ("Control surface"). Every field is
# range-checked here too, so a bad argument fails before anything is sent.
TIMEBASE_CODES = 21                 # reg 0x01 codes 0x00..0x14
VDIV_RANGES = 10                    # frontend ranges 0..9
TRIG_LEVEL_MAX = 100                # the UI's -100..100
TIERS = {0: "none", 1: "provisional", 2: "measured"}
TRIG_MODES = {0: "auto", 1: "normal", 2: "single"}
TRIG_EDGES = {0: "rising", 1: "falling"}
TRIG_SOURCES = {0: "CH1", 1: "CH2"}
SCOPE_STATE_VERSION = 1
SCOPE_STATE_FIXED = struct.Struct("<BBBBBBBBBBhIBBH")   # 20 bytes up to counts_per_div
SCOPE_CHANNEL = struct.Struct("<BBBBI")                 # 8 bytes per channel
SCOPE_STATE_LEN = SCOPE_STATE_FIXED.size + 2 * SCOPE_CHANNEL.size     # 36
SCOPE_STATE_PROBE_OFS = SCOPE_STATE_LEN    # stage-086 append: u8 probe[2] at 36..37
SCOPE_STATE_COUPLING_OFS = SCOPE_STATE_PROBE_OFS + 2   # stage-351 append: u8 coupling[2] at 38..39
PROBE_FACTORS = (1, 10)


def _lookup(table: dict, value, what: str) -> int:
    """'normal' / 'NORMAL' / 1 / '1' -> 1, else ValueError naming the choices."""
    if isinstance(value, int) and value in table:
        return value
    s = str(value).strip().lower()
    for k, v in table.items():
        if s == v.lower() or s == str(k):
            return k
    raise ValueError(f"{what} {value!r}: one of {', '.join(table.values())}")


def mode_id(name_or_id) -> int:
    return _lookup(MODES, name_or_id, "mode")


def payload_set_mode(mode) -> bytes:
    return bytes([mode_id(mode)])


def payload_set_timebase(code: int) -> bytes:
    if not isinstance(code, int) or not 0 <= code < TIMEBASE_CODES:
        raise ValueError(f"timebase code {code!r}: 0x00..0x{TIMEBASE_CODES - 1:02X}")
    return bytes([code])


def payload_set_vdiv(channel: int, range_idx: int) -> bytes:
    if channel not in (1, 2):
        raise ValueError(f"channel {channel!r}: 1 or 2")
    if not isinstance(range_idx, int) or not 0 <= range_idx < VDIV_RANGES:
        raise ValueError(f"range {range_idx!r}: 0..{VDIV_RANGES - 1}")
    return bytes([channel, range_idx])


def payload_set_trigger(mode, edge="rising", source="CH1", level: int = 0) -> bytes:
    m = _lookup(TRIG_MODES, mode, "trigger mode")
    e = _lookup(TRIG_EDGES, edge, "edge")
    s = _lookup(TRIG_SOURCES, source, "source")
    if not isinstance(level, int) or not -TRIG_LEVEL_MAX <= level <= TRIG_LEVEL_MAX:
        raise ValueError(f"trigger level {level!r}: -{TRIG_LEVEL_MAX}..{TRIG_LEVEL_MAX}")
    return struct.pack("<BBBh", m, e, s, level)


def payload_run_stop(running: bool) -> bytes:
    return bytes([1 if running else 0])


def payload_set_probe(channel: int, factor: int) -> bytes:
    if channel not in (1, 2):
        raise ValueError(f"channel {channel!r}: 1 or 2")
    if factor not in PROBE_FACTORS:
        raise ValueError(f"probe factor {factor!r}: 1 or 10")
    return bytes([channel, factor])


# Stage-352: the coupling relay (SET_COUPLING, API level 6). GND is not offered:
# the unit has no known ground path (the firmware answers BAD_ARG).
COUPLINGS = {0: "DC", 1: "AC"}


def coupling_id(coupling) -> int:
    """0|1, or "dc"/"ac" (case ignored)."""
    if isinstance(coupling, str):
        word = coupling.strip().upper()
        for k, v in COUPLINGS.items():
            if v == word:
                return k
        if word == "GND":
            raise ValueError("coupling GND: not supported (no ground path known); dc or ac")
        raise ValueError(f"coupling {coupling!r}: dc or ac")
    if isinstance(coupling, bool) or coupling not in COUPLINGS:
        raise ValueError(f"coupling {coupling!r}: 0 (DC) or 1 (AC)")
    return coupling


def payload_set_coupling(channel: int, coupling) -> bytes:
    if channel not in (1, 2) or isinstance(channel, bool):
        raise ValueError(f"channel {channel!r}: 1 or 2")
    return bytes([channel, coupling_id(coupling)])


METER_FUNCTIONS_MAX = 11            # ESP_METER_FUNCTIONS: ids 0..10 on the wire


def payload_set_meter_mode(function_id: int) -> bytes:
    if isinstance(function_id, bool) or not isinstance(function_id, int) \
            or not 0 <= function_id < METER_FUNCTIONS_MAX:
        raise ValueError(f"meter function {function_id!r}: 0..{METER_FUNCTIONS_MAX - 1}")
    return bytes([function_id])


@dataclass(frozen=True)
class ScopeChannel:
    enabled: bool
    vdiv_idx: int
    vdiv_tier: int                  # 0 none, 1 provisional, 2 measured
    uv_per_div: int                 # 0 = no volts meaning on this range

    @property
    def tier_name(self) -> str:
        return TIERS.get(self.vdiv_tier, f"?{self.vdiv_tier}")


@dataclass(frozen=True)
class ScopeState:
    """The scope's working state, as the firmware holds it (GET_SCOPE_STATE)."""
    version: int
    mode: int
    running: bool
    timebase_idx: int               # the display's code
    timebase_code: int              # reg 0x01 code in force in the FPGA
    timebase_tier: int
    trig_mode: int
    trig_edge: int
    trig_source: int
    trig_level: int
    sample_rate_hz: int             # of the code in force; 0 = no trustworthy rate
    trig_code: int                  # reg 0x08 in force
    counts_per_div: int
    ch: tuple                       # (ScopeChannel CH1, ScopeChannel CH2)
    probe: Optional[tuple] = None   # (CH1, CH2) factor 1|10; None = firmware before stage-086
    coupling: Optional[tuple] = None    # (CH1, CH2) 0 DC | 1 AC; None = before API level 6 (stage-351)

    def coupling_name(self, channel: int) -> Optional[str]:
        """"DC" or "AC" of channel 1|2; None when the firmware does not report it."""
        if not self.coupling or not 1 <= channel <= len(self.coupling):
            return None
        c = self.coupling[channel - 1]
        return COUPLINGS.get(c, f"?{c}")

    @property
    def mode_name(self) -> str:
        return MODES.get(self.mode, f"unknown({self.mode})")

    @property
    def timebase_disagrees(self) -> bool:
        return self.timebase_idx != self.timebase_code

    @property
    def timebase_tier_name(self) -> str:
        return TIERS.get(self.timebase_tier, f"?{self.timebase_tier}")

    @property
    def trig_mode_name(self) -> str:
        return TRIG_MODES.get(self.trig_mode, f"?{self.trig_mode}")

    @property
    def trig_edge_name(self) -> str:
        return TRIG_EDGES.get(self.trig_edge, f"?{self.trig_edge}")

    @property
    def trig_source_name(self) -> str:
        return TRIG_SOURCES.get(self.trig_source, f"?{self.trig_source}")


def parse_scope_state(payload: bytes) -> ScopeState:
    if len(payload) < 2:
        raise ProtocolError(f"SCOPE_STATE too short: {len(payload)} B")
    ver, length = payload[0], payload[1]
    if ver != SCOPE_STATE_VERSION:
        raise ProtocolError(f"SCOPE_STATE v{ver}, this tool reads v{SCOPE_STATE_VERSION}")
    if length != len(payload) or length < SCOPE_STATE_LEN:
        raise ProtocolError(f"SCOPE_STATE length byte {length}, payload {len(payload)} B, "
                            f"need >= {SCOPE_STATE_LEN}")
    (_, _, mode, running, tb_idx, tb_code, tb_tier, tmode, tedge, tsrc, tlevel,
     rate, tcode, _res, cpd) = SCOPE_STATE_FIXED.unpack_from(payload)
    chans = []
    for i in range(2):
        en, vd, tier, _r, uv = SCOPE_CHANNEL.unpack_from(payload, SCOPE_STATE_FIXED.size + i * SCOPE_CHANNEL.size)
        chans.append(ScopeChannel(bool(en), vd, tier, uv))
    probe = None
    if length >= SCOPE_STATE_PROBE_OFS + 2:     # appended fields: read only what is there
        probe = (payload[SCOPE_STATE_PROBE_OFS], payload[SCOPE_STATE_PROBE_OFS + 1])
    coupling = None
    if length >= SCOPE_STATE_COUPLING_OFS + 2:
        coupling = (payload[SCOPE_STATE_COUPLING_OFS], payload[SCOPE_STATE_COUPLING_OFS + 1])
    return ScopeState(ver, mode, bool(running), tb_idx, tb_code, tb_tier, tmode, tedge, tsrc,
                      tlevel, rate, tcode, cpd, tuple(chans), probe, coupling)


# ── Signal generator (stage-282): GET_SIGGEN / SET_SIGGEN -> 0x95 ─────────
# Layout: firmware/src/drivers/esp_comm.h ("Signal generator"). The stock
# model: 13 waveforms, whole Hz, 0.1 V amplitude steps, duty for Square and
# Sawtooth only, NO offset (a cycle runs from ~0 V up to the amplitude).
SIGGEN_STATE_VERSION = 1
SIGGEN_STATE = struct.Struct("<BBBIHBBBI")      # 16 bytes
SIGGEN_OWNERS = {0: "none", 1: "unit", 2: "host"}
SIGGEN_OWNER_NONE, SIGGEN_OWNER_UNIT, SIGGEN_OWNER_HOST = 0, 1, 2
SIGGEN_WAVEFORMS_MAX = 13           # ESP_SIGGEN_WAVEFORMS: ids 0..12 on the wire
_SET_SIGGEN = struct.Struct("<BIHBB")           # 9 bytes


@dataclass(frozen=True)
class SiggenState:
    """The generator as the firmware holds it, after its own rounding and
    clamping (GET_SIGGEN, and the reply to SET_SIGGEN)."""
    version: int
    waveform: int
    freq_mhz: int                   # the set frequency (whole Hz x 1000)
    amp_mvpp: int                   # the set amplitude (0.1 V x 100)
    duty_pct: int
    output_on: bool                 # the output switch (LCD ON/OFF)
    owner: int                      # SIGGEN_OWNER_*: none (off), unit (keys, shell), host
    actual_mhz: int                 # what the timer makes; 0 = no signal at the jack

    @property
    def freq_hz(self) -> float:
        return self.freq_mhz / 1000.0

    @property
    def amplitude_v(self) -> float:
        return self.amp_mvpp / 1000.0

    @property
    def actual_hz(self) -> float:
        return self.actual_mhz / 1000.0

    @property
    def owner_name(self) -> str:
        return SIGGEN_OWNERS.get(self.owner, f"?{self.owner}")

    @property
    def host_owned(self) -> bool:
        """True: a host turned it on, so it goes off when the link goes quiet."""
        return self.output_on and self.owner == SIGGEN_OWNER_HOST


def parse_siggen_state(payload: bytes) -> SiggenState:
    if len(payload) < 2:
        raise ProtocolError(f"SIGGEN_STATE too short: {len(payload)} B")
    ver, length = payload[0], payload[1]
    if ver != SIGGEN_STATE_VERSION:
        raise ProtocolError(f"SIGGEN_STATE v{ver}, this tool reads v{SIGGEN_STATE_VERSION}")
    if length != len(payload) or length < SIGGEN_STATE.size:
        raise ProtocolError(f"SIGGEN_STATE length byte {length}, payload {len(payload)} B, "
                            f"need >= {SIGGEN_STATE.size}")
    (_, _, wave, fmhz, amv, duty, on, owner, act) = SIGGEN_STATE.unpack_from(payload)
    return SiggenState(ver, wave, fmhz, amv, duty, bool(on), owner if on else SIGGEN_OWNER_NONE, act)


def encode_siggen_state(s: SiggenState) -> bytes:
    """The inverse of parse_siggen_state() (tests)."""
    return SIGGEN_STATE.pack(SIGGEN_STATE_VERSION, SIGGEN_STATE.size, s.waveform, s.freq_mhz,
                             s.amp_mvpp, s.duty_pct, 1 if s.output_on else 0, s.owner, s.actual_mhz)


def payload_set_siggen(waveform: int, freq_mhz: int, amp_mvpp: int, duty_pct: int,
                       output_on: bool) -> bytes:
    """Only the wire ranges are checked here: values past the generator's
    limits are sent, and the reply shows what the firmware clamped them to."""
    def u(v, bits, what):
        if isinstance(v, bool) or not isinstance(v, int) or not 0 <= v < (1 << bits):
            raise ValueError(f"{what} {v!r}: 0..{(1 << bits) - 1}")
        return v
    if isinstance(waveform, bool) or not isinstance(waveform, int) \
            or not 0 <= waveform < SIGGEN_WAVEFORMS_MAX:
        raise ValueError(f"waveform {waveform!r}: 0..{SIGGEN_WAVEFORMS_MAX - 1}")
    return _SET_SIGGEN.pack(waveform, u(freq_mhz, 32, "frequency (mHz)"),
                            u(amp_mvpp, 16, "amplitude (mVpp)"), u(duty_pct, 8, "duty (%)"),
                            1 if output_on else 0)


_SI = {"": 1.0, "k": 1e3, "K": 1e3, "M": 1e6, "m": 1e-3, "u": 1e-6}


def parse_quantity(text: str, unit: str = "") -> float:
    """'1k' -> 1000.0, '2.5' -> 2.5, '100m' -> 0.1, '1kHz' / '2V' with
    unit='Hz' / 'V'. ValueError for anything else."""
    t = str(text).strip()
    if unit and t.lower().endswith(unit.lower()):
        t = t[:-len(unit)].strip()
    suffix = t[-1:] if t[-1:] in _SI and t[-1:] != "" and not t[-1:].isdigit() else ""
    num = t[:-1] if suffix else t
    try:
        v = float(num)
    except ValueError:
        raise ValueError(f"{text!r}: a number with an optional k, M, m or u suffix "
                         f"(for example 1k, 2.5, 100m)") from None
    if v != v or v in (float("inf"), float("-inf")):
        raise ValueError(f"{text!r}: not a finite number")
    return v * _SI[suffix]


def format_hz(hz: float) -> str:
    for unit, k in (("MHz", 1e6), ("kHz", 1e3)):
        if hz >= k:
            return f"{hz / k:.6g} {unit}"
    return f"{hz:.6g} Hz"


# ── Device description (stage-086): GET_DESCRIPTION -> 0x94 ───────────────
# Layout: firmware/src/drivers/esp_comm.h ("Device description"). Version byte,
# then sections (u8 id, u16 len, data). An unknown section id is skipped, so
# later firmware can append sections without a version change.
DESCRIPTION_VERSION = 1
DESC_SEC_TIMEBASE, DESC_SEC_RANGES, DESC_SEC_TRIGGER, DESC_SEC_PROBE = 1, 2, 3, 4
DESC_SEC_IDENTITY = 7       # stage-190
DESC_SEC_METER = 5          # stage-272 (sent after section 7)
DESC_SEC_SIGGEN = 6         # stage-282 (sent after section 5)
DESC_SIGGEN_NAME_MAX = 15
_DESC_SIGGEN_FIXED = struct.Struct("<BIIIHHBBB")    # output_path .. duty_max, n: 20 bytes
DESC_METER_NAME_MAX = 15    # name and unit bytes, as the firmware cuts them
DESC_METER_UNIT_MAX = 7
DESC_UID_LEN = 12
ID_FLAG_SAFE_INSTALLER = 0x01   # section 7 flags bit 0 (stage-320): fwload + fwapply may install
DESC_TEXT_MAX = 31          # target and git revision bytes, as the firmware cuts them
_DESC_ENTRY = struct.Struct("<IB")          # u32 value, u8 tier
_DESC_TRIGGER = struct.Struct("<hhBHHBBb")  # 12 bytes


@dataclass(frozen=True)
class TriggerScale:
    """How the UI level (-100..100) becomes the reg 0x08 code, as the
    firmware computes it (fpga_trigger_code_from_level())."""
    level_min: int
    level_max: int
    center_code: int
    num: int
    den: int
    code_min: int
    code_max: int
    record_offset: int              # the capture fires where the record crosses code + this

    def code(self, level: int) -> int:
        level = max(self.level_min, min(self.level_max, int(level)))
        q = abs(level * self.num) // self.den          # C division truncates toward zero
        c = self.center_code + (q if level >= 0 else -q)
        return max(self.code_min, min(self.code_max, c))

    def record_counts(self, level: int) -> int:
        """ADC count, in record units, where a capture at this level fires."""
        return self.code(level) + self.record_offset

    @property
    def counts_per_level(self) -> float:
        return self.num / self.den


@dataclass(frozen=True)
class Identity:
    """DESCRIPTION section 7 (stage-190): which unit and which build."""
    uid: bytes                      # 12 B: the words at 0x1FFFF7E8/EC/F0, each little-endian
    api_level: int                  # remote_protocol.md §9.2: raised when the GUI gets new link features
    target: str                     # make goal, e.g. "guest-coldtrace"
    git_rev: str                    # e.g. "0a1af35", "0a1af35-dirty", "unknown"
    flags: Optional[int] = None     # stage-320 flags byte; None = firmware that sends none

    @property
    def safe_installer(self) -> bool:
        """Section 7 flags bit 0: `fwload` + `fwapply` of the running image
        may install a guest image (its RAM installer is gate-checked). No
        flags byte reads as 0 (remote_protocol.md §9.2)."""
        return bool((self.flags or 0) & ID_FLAG_SAFE_INSTALLER)

    @property
    def uid_words(self) -> Tuple[int, int, int]:
        return struct.unpack("<3I", self.uid)

    @property
    def uid_hex(self) -> str:
        """24 hex digits, the three words as `mem read 0x1FFFF7E8 3` prints
        them, no spaces (a folder name: stage 195)."""
        return "".join(f"{w:08X}" for w in self.uid_words)

    @property
    def usb_serial(self) -> str:
        """The USB serial the vendor CDC code makes from this ID
        (cdc_desc.c get_serial_num()): hex8 of (ID1 + ID3) mod 2^32, then hex4
        of ID2 >> 16."""
        w1, w2, w3 = self.uid_words
        return f"{(w1 + w3) & 0xFFFFFFFF:08X}{w2 >> 16:04X}"


def meter_key(name: str) -> str:
    """How a meter function name is matched: case, '-', '_' and spaces ignored
    ('dc-voltage' == 'DC Voltage')."""
    return "".join(c for c in str(name).lower() if c not in "-_ \t")


@dataclass(frozen=True)
class MeterFunction:
    """DESCRIPTION section 5 (stage-272): one meter function of this image."""
    id: int                         # the SET_METER_MODE argument; METER_FRAME submode
    usable: bool                    # bench-checked on this image; False = SET_METER_MODE refuses it
    name: str                       # as the LCD shows it, e.g. "DC Voltage"
    unit: str                       # e.g. "V", "kOhm"

    @property
    def key(self) -> str:
        return meter_key(self.name)

    @property
    def cli_name(self) -> str:
        """'DC Voltage' -> 'dc-voltage' (what `openscope set meter` prints)."""
        return "-".join(self.name.lower().split())


@dataclass(frozen=True)
class SiggenWaveform:
    """DESCRIPTION section 6 (stage-282): one waveform of the generator."""
    id: int                         # the SET_SIGGEN argument and SiggenState.waveform
    has_duty: bool                  # the duty setting changes this waveform
    name: str                       # as the LCD shows it, e.g. "Sine", "Rev Step"

    @property
    def key(self) -> str:
        return meter_key(self.name)

    @property
    def cli_name(self) -> str:
        """'Rev Step' -> 'rev-step'."""
        return "-".join(self.name.lower().split())


@dataclass(frozen=True)
class SiggenInfo:
    """DESCRIPTION section 6 (stage-282): the generator's limits and waveforms."""
    output_path: bool               # False: settings only, this image never drives the jack
    freq_min_mhz: int
    freq_max_mhz: int
    freq_step_mhz: int
    amp_max_mvpp: int
    amp_step_mv: int
    duty_min: int
    duty_max: int
    waveforms: Tuple[SiggenWaveform, ...] = ()

    def waveform(self, id_or_name) -> SiggenWaveform:
        """By id (int or '1') or by name (case, '-', '_' and spaces ignored).
        ValueError names the choices."""
        if isinstance(id_or_name, int) and not isinstance(id_or_name, bool):
            want_id: Optional[int] = id_or_name
        else:
            s = str(id_or_name).strip()
            want_id = int(s) if s.isdigit() else None
        for w in self.waveforms:
            if (w.id == want_id) if want_id is not None else (w.key == meter_key(id_or_name)):
                return w
        raise ValueError(f"waveform {id_or_name!r}: one of "
                         + ", ".join(w.cli_name for w in self.waveforms))

    def waveform_name(self, wid: int) -> str:
        for w in self.waveforms:
            if w.id == wid:
                return w.name
        return f"waveform {wid}"


@dataclass(frozen=True)
class Description:
    """The unit's fixed tables, in one request. Volts are at the BNC: the
    probe factor is a separate field and is applied by volts_per_div()."""
    version: int
    samples_per_div: Optional[int] = None
    rates: Tuple[Tuple[int, int], ...] = ()          # per reg 0x01 code: (rate Hz or 0, tier)
    counts_per_div: Optional[int] = None
    ranges: Tuple[Tuple[Tuple[int, int], ...], ...] = ()   # [channel][range]: (uV/div BNC or 0, tier)
    trigger: Optional[TriggerScale] = None
    probe: Optional[Tuple[int, ...]] = None          # per channel, factor 1|10
    skipped: Tuple[int, ...] = ()                    # section ids this tool does not know
    identity: Optional[Identity] = None              # section 7; None = firmware before stage-190
    meter_functions: Tuple[MeterFunction, ...] = ()  # section 5; () = firmware before stage-272
    siggen: Optional[SiggenInfo] = None              # section 6; None = firmware before stage-282

    @property
    def api_level(self) -> int:
        """0 for firmware without section 7 (remote_protocol.md §9.2)."""
        return self.identity.api_level if self.identity else 0

    def meter_function(self, id_or_name) -> MeterFunction:
        """By id (int or '6') or by name (meter_key() match). ValueError names
        the choices, or says the firmware lists none."""
        if not self.meter_functions:
            raise ValueError("this firmware does not list meter functions (needs stage-272 "
                             "firmware, API level 2)")
        if isinstance(id_or_name, int) and not isinstance(id_or_name, bool):
            want_id: Optional[int] = id_or_name
        else:
            s = str(id_or_name).strip()
            want_id = int(s) if s.isdigit() else None
        for f in self.meter_functions:
            if (f.id == want_id) if want_id is not None else (f.key == meter_key(id_or_name)):
                return f
        raise ValueError(f"meter function {id_or_name!r}: one of "
                         + ", ".join(f.cli_name for f in self.meter_functions))

    def meter_function_name(self, submode: int) -> str:
        """Name for MeterReading.submode; 'function N' when not listed."""
        for f in self.meter_functions:
            if f.id == submode:
                return f.name
        return f"function {submode}"

    def sample_rate(self, code: int) -> Optional[int]:
        if 0 <= code < len(self.rates) and self.rates[code][0]:
            return self.rates[code][0]
        return None

    def time_per_div(self, code: int) -> Optional[float]:
        """Seconds per screen division at this timebase code; None = no rate."""
        rate = self.sample_rate(code)
        if rate is None or not self.samples_per_div:
            return None
        return self.samples_per_div / rate

    def uv_per_div_bnc(self, channel: int, range_idx: int) -> Optional[int]:
        if 1 <= channel <= len(self.ranges) and 0 <= range_idx < len(self.ranges[channel - 1]):
            uv = self.ranges[channel - 1][range_idx][0]
            return uv or None
        return None

    def probe_factor(self, channel: int) -> int:
        if self.probe and 1 <= channel <= len(self.probe):
            return self.probe[channel - 1]
        return 1

    def volts_per_div(self, channel: int, range_idx: int, probe: Optional[int] = None) -> Optional[float]:
        """Volts per division at the probe tip. probe=None uses the factor the
        unit reported with this description (it can change later: pass the
        SCOPE_STATE probe for a live value). None = no volts meaning."""
        uv = self.uv_per_div_bnc(channel, range_idx)
        if uv is None:
            return None
        return uv * (self.probe_factor(channel) if probe is None else probe) / 1e6

    def volts_per_level(self, channel: int, range_idx: int, probe: Optional[int] = None) -> Optional[float]:
        """Volts per trigger-level step (a gain only: the zero point is
        uncalibrated, so a level has no absolute volts)."""
        v = self.volts_per_div(channel, range_idx, probe)
        if v is None or self.trigger is None or not self.counts_per_div:
            return None
        return v / self.counts_per_div * self.trigger.counts_per_level

    def tier(self, what: str, *idx: int) -> str:
        """tier("timebase", code) or tier("range", channel, range) -> name."""
        try:
            if what == "timebase":
                t = self.rates[idx[0]][1]
            elif what == "range":
                t = self.ranges[idx[0] - 1][idx[1]][1]
            else:
                raise ValueError(f"tier of {what!r}: 'timebase' or 'range'")
        except IndexError:
            return "none"
        return TIERS.get(t, f"?{t}")


def _entries(data: bytes, ofs: int, n: int, what: str):
    if ofs + n * _DESC_ENTRY.size > len(data):
        raise ProtocolError(f"DESCRIPTION {what} section: {n} entries do not fit in {len(data)} B")
    out = []
    for i in range(n):
        v, t = _DESC_ENTRY.unpack_from(data, ofs + i * _DESC_ENTRY.size)
        if t == 0:
            v = 0                   # a value its tier disowns is no value (the firmware zeroes it too)
        out.append((v, t))
    return tuple(out)


def _parse_identity(data: bytes) -> Identity:
    def text(pos: int, what: str):
        if pos >= len(data):
            raise ProtocolError(f"DESCRIPTION identity section: no {what} length")
        n = data[pos]
        raw = data[pos + 1:pos + 1 + n]
        if len(raw) != n:
            raise ProtocolError(f"DESCRIPTION identity section: {what} of {n} B does not fit")
        return raw.decode("ascii", "replace"), pos + 1 + n

    if len(data) < DESC_UID_LEN + 2:
        raise ProtocolError("DESCRIPTION identity section too short")
    level = struct.unpack_from("<H", data, DESC_UID_LEN)[0]
    target, pos = text(DESC_UID_LEN + 2, "target")
    rev, pos = text(pos, "git revision")
    flags = data[pos] if pos < len(data) else None      # stage-320; later fields are ignored
    return Identity(bytes(data[:DESC_UID_LEN]), level, target, rev, flags)


def _parse_meter(data: bytes) -> Tuple[MeterFunction, ...]:
    if not data:
        raise ProtocolError("DESCRIPTION meter section is empty")
    n, pos, out = data[0], 1, []

    def text(what: str) -> str:
        nonlocal pos
        if pos >= len(data):
            raise ProtocolError(f"DESCRIPTION meter section: no {what} length")
        ln = data[pos]
        raw = data[pos + 1:pos + 1 + ln]
        if len(raw) != ln:
            raise ProtocolError(f"DESCRIPTION meter section: {what} of {ln} B does not fit")
        pos += 1 + ln
        return raw.decode("ascii", "replace")

    for _ in range(n):
        if pos + 2 > len(data):
            raise ProtocolError(f"DESCRIPTION meter section: {n} functions do not fit in {len(data)} B")
        fid, usable = data[pos], data[pos + 1]
        pos += 2
        name = text("name")
        unit = text("unit")
        out.append(MeterFunction(fid, bool(usable), name, unit))
    return tuple(out)


def _parse_siggen(data: bytes) -> SiggenInfo:
    if len(data) < _DESC_SIGGEN_FIXED.size:
        raise ProtocolError("DESCRIPTION siggen section too short")
    (path, fmin, fmax, fstep, amax, astep, dmin, dmax, n) = _DESC_SIGGEN_FIXED.unpack_from(data)
    pos, out = _DESC_SIGGEN_FIXED.size, []
    for _ in range(n):
        if pos + 3 > len(data):
            raise ProtocolError(f"DESCRIPTION siggen section: {n} waveforms do not fit in {len(data)} B")
        wid, has_duty, ln = data[pos], data[pos + 1], data[pos + 2]
        raw = data[pos + 3:pos + 3 + ln]
        if len(raw) != ln:
            raise ProtocolError(f"DESCRIPTION siggen section: name of {ln} B does not fit")
        pos += 3 + ln
        out.append(SiggenWaveform(wid, bool(has_duty), raw.decode("ascii", "replace")))
    return SiggenInfo(bool(path), fmin, fmax, fstep, amax, astep, dmin, dmax, tuple(out))


def parse_description(payload: bytes) -> Description:
    if not payload:
        raise ProtocolError("DESCRIPTION is empty")
    ver = payload[0]
    if ver != DESCRIPTION_VERSION:
        raise ProtocolError(f"DESCRIPTION v{ver}, this tool reads v{DESCRIPTION_VERSION}")
    f = {"version": ver}
    skipped = []
    pos = 1
    while pos < len(payload):
        if pos + 3 > len(payload):
            raise ProtocolError(f"DESCRIPTION: truncated section header at byte {pos}")
        sid = payload[pos]
        slen = struct.unpack_from("<H", payload, pos + 1)[0]
        data = payload[pos + 3:pos + 3 + slen]
        if len(data) != slen:
            raise ProtocolError(f"DESCRIPTION section {sid}: {slen} B announced, {len(data)} B left")
        pos += 3 + slen
        # Inside a known section, fields past the ones read here are ignored
        # (append rule, as for the waveform header and SCOPE_STATE).
        if sid == DESC_SEC_TIMEBASE:
            if slen < 3:
                raise ProtocolError("DESCRIPTION timebase section too short")
            spd, n = struct.unpack_from("<HB", data)
            f["samples_per_div"] = spd
            f["rates"] = _entries(data, 3, n, "timebase")
        elif sid == DESC_SEC_RANGES:
            if slen < 4:
                raise ProtocolError("DESCRIPTION ranges section too short")
            cpd, n, nch = struct.unpack_from("<HBB", data)
            f["counts_per_div"] = cpd
            flat = _entries(data, 4, n * nch, "ranges")
            f["ranges"] = tuple(flat[c * n:(c + 1) * n] for c in range(nch))
        elif sid == DESC_SEC_TRIGGER:
            if slen < _DESC_TRIGGER.size:
                raise ProtocolError("DESCRIPTION trigger section too short")
            t = TriggerScale(*_DESC_TRIGGER.unpack_from(data))
            if t.den == 0:
                raise ProtocolError("DESCRIPTION trigger scale has den 0")
            f["trigger"] = t
        elif sid == DESC_SEC_PROBE:
            f["probe"] = tuple(data)
        elif sid == DESC_SEC_IDENTITY:
            f["identity"] = _parse_identity(data)
        elif sid == DESC_SEC_METER:
            f["meter_functions"] = _parse_meter(data)
        elif sid == DESC_SEC_SIGGEN:
            f["siggen"] = _parse_siggen(data)
        else:
            skipped.append(sid)
    f["skipped"] = tuple(skipped)
    return Description(**f)


def encode_description(d: Description) -> bytes:
    """The inverse of parse_description() (tests, and a reference for the
    layout). Sections that are None/empty are left out."""
    out = bytearray([d.version])

    def section(sid: int, data: bytes) -> None:
        out.extend(struct.pack("<BH", sid, len(data)))
        out.extend(data)

    if d.samples_per_div is not None:
        section(DESC_SEC_TIMEBASE, struct.pack("<HB", d.samples_per_div, len(d.rates))
                + b"".join(_DESC_ENTRY.pack(v, t) for v, t in d.rates))
    if d.counts_per_div is not None:
        n = len(d.ranges[0]) if d.ranges else 0
        section(DESC_SEC_RANGES, struct.pack("<HBB", d.counts_per_div, n, len(d.ranges))
                + b"".join(_DESC_ENTRY.pack(v, t) for ch in d.ranges for v, t in ch))
    if d.trigger is not None:
        t = d.trigger
        section(DESC_SEC_TRIGGER, _DESC_TRIGGER.pack(t.level_min, t.level_max, t.center_code,
                                                     t.num, t.den, t.code_min, t.code_max,
                                                     t.record_offset))
    if d.probe is not None:
        section(DESC_SEC_PROBE, bytes(d.probe))
    if d.identity is not None:
        i = d.identity
        if len(i.uid) != DESC_UID_LEN:
            raise ValueError(f"identity uid must be {DESC_UID_LEN} bytes")
        tgt = i.target.encode("ascii")[:DESC_TEXT_MAX]
        rev = i.git_rev.encode("ascii")[:DESC_TEXT_MAX]
        section(DESC_SEC_IDENTITY, bytes(i.uid) + struct.pack("<H", i.api_level)
                + bytes([len(tgt)]) + tgt + bytes([len(rev)]) + rev
                + (bytes([i.flags]) if i.flags is not None else b""))
    if d.meter_functions:
        body = bytearray([len(d.meter_functions)])
        for m in d.meter_functions:
            name = m.name.encode("ascii")[:DESC_METER_NAME_MAX]
            unit = m.unit.encode("ascii")[:DESC_METER_UNIT_MAX]
            body += bytes([m.id, 1 if m.usable else 0, len(name)]) + name + bytes([len(unit)]) + unit
        section(DESC_SEC_METER, bytes(body))
    if d.siggen is not None:
        g = d.siggen
        body = bytearray(_DESC_SIGGEN_FIXED.pack(1 if g.output_path else 0, g.freq_min_mhz,
                                                 g.freq_max_mhz, g.freq_step_mhz, g.amp_max_mvpp,
                                                 g.amp_step_mv, g.duty_min, g.duty_max,
                                                 len(g.waveforms)))
        for w in g.waveforms:
            name = w.name.encode("ascii")[:DESC_SIGGEN_NAME_MAX]
            body += bytes([w.id, 1 if w.has_duty else 0, len(name)]) + name
        section(DESC_SEC_SIGGEN, bytes(body))
    return bytes(out)


def format_seconds(s: Optional[float]) -> str:
    if s is None:
        return "not calibrated"
    for unit, k in (("s", 1.0), ("ms", 1e-3), ("us", 1e-6), ("ns", 1e-9)):
        if s >= k:
            return f"{s / k:.3g} {unit}"
    return f"{s / 1e-9:.3g} ns"


def format_volts(v: Optional[float]) -> str:
    if v is None:
        return "no volts meaning"
    return f"{v:.3g} V" if v >= 1.0 else f"{v * 1e3:.3g} mV"


NAK_HINTS = {
    "NO_CAPTURE_DATA": "the scope has no real capture yet (nothing acquired since boot, or the FPGA "
                       "is not capturing); the device never substitutes its demo trace",
    "UNSUPPORTED_IN_MODE": "the scope is not in oscilloscope mode, so its capture buffers are not live",
    "NOT_READY": "the device could not do it now (no tear-free capture copy, or a setting the "
                 "acquisition task would not pause for); nothing changed, try again",
    "BAD_ARG": "a value is out of range; nothing changed",
    "UNSUPPORTED": "this firmware does not implement the request",
    "NO_NEW_DATA": "the scope has no record newer than the one asked about (stopped, held, or "
                   "no new capture yet); not an error, ask again later",
}
# A hint that depends on the command (looked up before NAK_HINTS).
NAK_HINTS_BY_CMD = {
    (CMD_SET_MODE, "NOT_READY"):
        "a MENU press did not land in 0.8 s; the presses before it acted, so the unit may be "
        "in another mode now (`openscope status`); try again",
    (CMD_SET_METER_MODE, "UNSUPPORTED_IN_MODE"):
        "the unit is not in meter mode (`openscope set mode meter` first); nothing changed",
    (CMD_SET_SIGGEN, "UNSUPPORTED_IN_MODE"):
        "the unit is not in signal generator mode (`openscope set mode siggen` first); nothing changed",
    (CMD_SET_SIGGEN, "BAD_ARG"):
        "unknown waveform id (`openscope describe` lists them); nothing changed",
    (CMD_SET_METER_MODE, "BAD_ARG"):
        "this function is not usable on this firmware (not bench-checked; `openscope describe` "
        "lists the usable ones; the unit's Function key still reaches it); nothing changed",
    (CMD_SET_COUPLING, "UNKNOWN_CMD"):
        "this firmware has no coupling control (needs API level 6; update the firmware)",
    (CMD_SET_COUPLING, "UNSUPPORTED_IN_MODE"):
        "the unit is not in scope mode (`openscope set mode scope` first); nothing changed",
    # stage-337: the firmware's remote_set_timebase/vdiv/trigger() answer WRONG_MODE
    # outside scope mode; the generic hint speaks of capture buffers.
    (CMD_SET_TIMEBASE, "UNSUPPORTED_IN_MODE"):
        "scope settings need scope mode (`openscope set mode scope` first); nothing changed",
    (CMD_SET_VDIV, "UNSUPPORTED_IN_MODE"):
        "scope settings need scope mode (`openscope set mode scope` first); nothing changed",
    (CMD_SET_TRIGGER, "UNSUPPORTED_IN_MODE"):
        "scope settings need scope mode (`openscope set mode scope` first); nothing changed",
    (CMD_SET_COUPLING, "NOT_READY"):
        "the relay did not read back as set; nothing changed; try again",
}


def nak_name(payload: bytes) -> str:
    if not payload:
        return "NAK(?)"
    return ERRORS.get(payload[0], f"0x{payload[0]:02X}")


def button_id(name_or_id) -> int:
    if isinstance(name_or_id, int):
        bid = name_or_id
    else:
        key = str(name_or_id).upper()
        if key.isdigit():
            bid = int(key)
        elif key in BUTTONS:
            bid = BUTTONS[key]
        else:
            raise ValueError(f"unknown button {name_or_id!r}; one of {', '.join(BUTTONS)}")
    if not 1 <= bid <= 15:
        raise ValueError(f"button id {bid} out of range 1..15")
    return bid


def find_frame(frames: List[Frame], wanted: set) -> Optional[Frame]:
    for f in frames:
        if f.cmd in wanted:
            return f
    return None
