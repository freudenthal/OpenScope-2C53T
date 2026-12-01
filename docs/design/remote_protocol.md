# OpenScope Remote Protocol — design spec

**Status:** §6 first task implemented, plus `BUTTON` (M4), `GET_METER` (M3 one-shot) and
`GET_WAVEFORM` (M5 one-shot; no stream, no live view yet); see §9 for what changed from this
design and why. Written 2026-08-13 in answer to
[issue #10](https://github.com/DavidClawson/OpenScope-2C53T/issues/10) (PC remote view/control).

**Audience:** anyone who wants to build the host-side tool or the firmware-side endpoint.
There is a concrete, evening-sized first task at the end of this document.

---

## 1. What this is for

Put the instrument on a real screen. Three things, roughly in order of how soon they are
buildable:

1. **Meter logging** — stream multimeter readings to a PC, plot and log them for hours.
   Buildable *today*: the meter data path works.
2. **Waveform view** — stream captured scope frames to a PC and render them larger than
   320×240. Buildable *now that cold-boot capture works* (2026-08-13), pending the caveats in §2.
3. **Remote control** — drive mode / timebase / range / trigger from the host, including
   synthetic button presses.

**Non-goals for v1:** firmware update over this channel (the HID bootloader and
`scripts/iap_flash.py` already do that), file transfer, and anything that needs the device to
initiate a connection.

---

## 2. Grounding — what already exists

Everything below is in the tree today. Read these before designing anything new.

### 2.1 The CDC debug shell — `firmware/src/drivers/usb_debug.c`

A USB CDC-ACM virtual serial port with a line-oriented ASCII command shell.

| Property | Value | Where |
|---|---|---|
| Class | CDC ACM, full speed | `usb_debug_init()`, `usb_debug.c:95` |
| Endpoint max packet | 64 bytes in and out | `cdc_class.h:58-59` |
| USB clock | HICK (internal RC) + ACC trimmed against SOF | `usb_debug.c:103-110` |
| Line terminator | `\r` or `\n`; prompt is `"> "` | `shell_feed()`, `usb_debug.c:2697` |
| Max command length | 128 bytes (`CMD_BUF_SIZE`) | `usb_debug.c:2688` |
| Echo | on for USB, off for RTT | `shell_feed(..., echo)` |
| Shell task | priority 2, 512-word stack, polls every 10 ms when idle | `usb_debug.c:2822-2831` |
| Second transport | SEGGER RTT over SWD, same shell | `usb_debug.c:145-175`, `drivers/rtt.c` |

Baud rate is meaningless on CDC ACM — the host may open at any rate.
`scripts/serial_cmd.py` opens at 115200 out of habit.

The shell already exposes ~60 commands (`cmd_help`, `usb_debug.c:404`). The useful ones for a
remote tool: `version`, `status`, `uptime`, `gpio read`, `fpga cmd`, `trig`, `spi3 acqread`,
`reboot bootloader`.

**Host-side precedent already in the repo:** `scripts/serial_cmd.py` finds the port, flushes the
banner, writes `cmd + "\r\n"`, and drains until quiet. It is 70 lines and it works. The host tool
described here should start as a proper version of that file, not a rewrite from zero.

### 2.2 The binary framing already written — `firmware/src/drivers/esp_comm.{c,h}`

This is the important find. A binary packet protocol was designed for the (unbuilt) ESP32
co-processor, and **the framing layer is implemented and compiled into every build**
(`firmware/Makefile:47`). When this spec was written the command handlers were mostly stubs;
they are now implemented (§3.4), and the parser, the encoder and the checksum are real code:

```
[0xAA] [cmd] [len_hi] [len_lo] [payload …] [checksum]
checksum = XOR of every byte from cmd through the end of payload
```

- `esp_comm_receive_byte()` — byte-at-a-time state machine, `esp_comm.c:77`
- `esp_comm_send_response()` — encoder, `esp_comm.c:144`
- `esp_comm_set_writer()` — the transport is a single `void (*)(uint8_t)` function pointer,
  `esp_comm.c:70`. **Nothing currently sets it**, so the protocol is inert.

Two asymmetries worth knowing before you design on top of it:

- **Receive is capped at 256 bytes** of payload (`ESP_MAX_PAYLOAD`, checked at
  `esp_comm.c:104`). **Transmit is not capped** — `esp_comm_send_response()` takes a length and
  a pointer and streams it. So device→host bulk (waveform frames) can be a single large packet;
  host→device must stay ≤ 256 or the parser drops it silently.
- Button IDs `ESP_BTN_CH1..ESP_BTN_POWER` (1..15) are numerically identical to `button_id_t` in
  `ui.h:41`, so remote button injection needs no translation table.

**This spec adopts that framing rather than inventing a new one.** It is already written, already
compiled, already documented (`docs/design/esp32_coprocessor.md`), and reusing it means the
eventual WiFi/BLE path and the USB path speak the same language.

### 2.3 The data the device can actually produce

| Source | Shape | Where |
|---|---|---|
| Scope samples | two 1024-byte buffers, unsigned 8-bit, one per channel | `FPGA_ADC_BUF_SIZE`, `fpga.h:29`; `fpga_get_ch1_buf()` / `fpga_get_ch2_buf()`, `fpga.h:496` |
| Capture validity | `fpga_data_ready()` — true after ≥1 successful SPI3 acquisition | `fpga.h:490` |
| Meter reading | `meter_reading_t` — value, BCD digits, unit string, flags, `update_count` | `drivers/meter_data.h` |
| Scope settings | `scope_state_t` — per-channel vdiv/coupling/probe, trigger, timebase index | `ui/scope_state.h` |
| Device mode | `current_mode`, `meter_submode`, `meter_layout` | `ui/ui.h:76-83` |

**Honesty requirements for anything that ships these over the wire:**

- Scope samples are **raw ADC counts with placeholder calibration**. Per `CLAUDE.md`, the
  baseline is ~55 and per-range calibration has not been done (bench-gated, plan §F2). A host
  tool must present volts as *uncalibrated* until real cal lands, or present counts.
- The scope UI draws a **synthetic square wave** when no real data has arrived
  (`scope_ui.c:379`), latched off permanently by the first real sample (`scope_ui.c:337`).
  **A remote viewer must never stream the demo waveform as if it were a capture.** Gate every
  waveform frame on `fpga_data_ready()` and set an explicit `synthetic` flag if you ever send
  fallback data at all. This project's recurring failure mode is instruments that report
  confidently on state they cannot observe; do not add another one.
- Meter absolute accuracy has only ever been verified on bench unit #1, and the low-Ω scale
  factor is hardcoded per-device (`meter_data.c`). Ship the raw BCD alongside the scaled value
  so a host can re-derive it.
- CH2 is unverified — its trigger reference is believed to need TMR13 CH1 PWM on PA6, which the
  firmware never programs (plan §F3). Expect CH2 to be flat.

### 2.4 The transport quirk you must design around

**USB CDC enumeration is unreliable and the cause is unresolved.** See `CLAUDE.local.md` for the
full history. Current state of knowledge:

- The correlation is with **build type**, 5/5 on bench unit #1: builds that run the bit-bang FPGA
  config path (`guest-coldtrace`) enumerated; builds that run the hardware-SPI config path did
  not, failing with the host-side `error -71` "device not responding to setup address".
- Two earlier theories — temperature, and reset type — were each tested and **refuted**. Do not
  re-derive them.
- Mechanism is **not established**, only the correlation. A single-variable test is queued as
  plan §F1 (maintainer, bench-gated).
- The bootloader's USB (HID/MSC) is solid throughout, so cable, port and PHY are excluded.

**Consequences for this design, and they are not optional:**

1. The host tool must treat "no device found" as a normal outcome, not a crash. Enumerate,
   report clearly which port it looked at, and exit non-zero with a readable message.
2. It must not assume a stable device path. `scripts/serial_cmd.py`'s glob approach
   (`/dev/ttyACM*`, `/dev/cu.usbmodem*`) is the right pattern; add a `--port` override.
3. It must tolerate the port disappearing mid-session (device reboot, IAP flash) and reconnect
   rather than die.
4. The protocol must be **stateless per command** so a reconnect loses nothing but the
   in-flight request.
5. Anything time-critical needs a timeout with a real error, not an infinite block. Note that
   `usb_send_bytes()` on the firmware side already gives up after a TX timeout and silently
   drops output (`usb_debug.c:168`) — a truncated response is a possible failure mode, so the
   host must be able to detect a short/incomplete packet. The checksum does this.

---

## 3. Design

### 3.1 Layering

```
  host tool (Python)            firmware
  ┌────────────────┐            ┌──────────────────────────┐
  │ openscope.cli  │            │ command handlers         │
  ├────────────────┤            ├──────────────────────────┤
  │ openscope.proto│  packets   │ esp_comm dispatch        │
  ├────────────────┤ ─────────► ├──────────────────────────┤
  │ openscope.link │  bytes     │ esp_comm framing (exists)│
  ├────────────────┤            ├──────────────────────────┤
  │ pyserial       │            │ CDC endpoint / RTT       │
  └────────────────┘            └──────────────────────────┘
```

The `link` layer is swappable by design: CDC today, the ESP32 UART bridge later, RTT for
maintainer debugging. Nothing above `link` may assume USB.

### 3.2 Coexistence with the ASCII shell — the one real integration decision

Both the shell and the binary protocol want the same CDC OUT endpoint. Three options were
considered:

| Option | Verdict |
|---|---|
| Separate CDC interface (composite device) | Cleanest, but touches USB descriptors — high risk for a first contribution, and descriptor changes are exactly the sort of thing that could interact with the unresolved enumeration bug. **No.** |
| Escape sequence to switch the shell into binary mode | Stateful; a reconnect mid-session leaves the device in the wrong mode. **No.** |
| **Sniff the sync byte in the RX path** | **Yes.** |

**Chosen:** in `vUsbDebugTask`, before handing a received buffer to `shell_feed()`, feed bytes to
`esp_comm_receive_byte()` whenever a packet is in progress or the next byte is `0xAA`. Packets
are self-delimiting and checksummed, so a malformed one resyncs on the next `0xAA`.

Note the interaction to handle carefully: `shell_feed()` accepts any byte `>= ' '`
(`usb_debug.c:2715`), and `char` is unsigned on ARM EABI, so `0xAA` would otherwise be appended
to the command buffer as text. The sniffing must happen *before* `shell_feed()`, not after.
Conversely, ASCII commands never contain `0xAA`, so the shell is unaffected.

Keep the ASCII shell. It is how the bench is debugged, it is how `scripts/serial_cmd.py` works,
and a human with `screen` is a valuable fallback when the binary tool misbehaves.

### 3.3 Packet layout

Unchanged from `esp_comm.h`:

```
byte 0      0xAA        sync
byte 1      cmd         command or response code
byte 2..3   len         payload length, big-endian
byte 4..    payload
last        checksum    XOR of bytes 1..(n-1)
```

Multi-byte values inside payloads are **little-endian** (matches the MCU, avoids byte-swapping
on the hot path). The length field is the one exception and stays big-endian because the
existing parser already decodes it that way (`esp_comm.c:93-100`). Yes, that is inconsistent;
changing it would break a working parser for cosmetic gain.

### 3.4 Command set

Existing codes are kept as-is. New codes for remote view/control start at `0x20` to leave room.

#### Host → device

| Code | Name | Payload | Notes |
|---|---|---|---|
| `0x01` | `PING` | — | exists; replies `DATA` with the version string |
| `0x08` | `STATUS` | — | implemented (`handle_status()`): protocol version, mode, battery %, flags, battery mV, uptime, USB stall and heal counts and the firmware version (layout in `esp_comm.h`, `ESP_STATUS_FIXED_LEN`) |
| `0x0A` | `BUTTON` | `u8 button_id` | implemented (`handle_button()`): length 1 (else `BAD_LENGTH`), id `CH1`..`POWER` (else `BAD_ARG`); ACK only after the injector queued the press, else NAK `NOT_READY` (`UNSUPPORTED` with no injector) |
| `0x20` | `SUBSCRIBE` | `u8 stream_id`, `u16 interval_ms` | 0 interval = unsubscribe |
| `0x21` | `GET_METER` | — | one-shot meter reading |
| `0x22` | `GET_WAVEFORM` | `u8 channel_mask`, or `u8 channel_mask`, `u32 newer_than` (stage-315) | bit0 = CH1, bit1 = CH2. With `newer_than`: when the record in force has `frame_id == newer_than`, the reply is NAK `NO_NEW_DATA` and no frame (no copy); else the frames, as with 1 byte. `newer_than` 0 never matches. Other lengths: `BAD_LENGTH`. An image before stage-315 refuses the 5-byte form with `BAD_LENGTH`, so a host falls back to 1 byte |
| `0x23` | `GET_SCOPE_STATE` | — | full `scope_state_t` snapshot |
| `0x24` | `SET_MODE` | `u8 device_mode` | 0=scope 1=meter 2=siggen 3=settings. The unit changes mode by injected MENU presses, one at a time. If a press does not land in 0.8 s: `NAK NOT_READY` + `u8 mode_reached` (stage-300; the presses before it acted, so the unit can be between the start and the target; older firmware sent the code only) |
| `0x25` | `SET_TIMEBASE` | `u8 index` | index into `timebase_table[]`, 0..20 |
| `0x26` | `SET_VDIV` | `u8 channel`, `u8 index` | index into `vdiv_table[]`, 0..9 |
| `0x27` | `SET_TRIGGER` | `u8 mode`, `u8 edge`, `u8 source`, `i16 level` | mirrors `trigger_state_t`. Mode Single (2): every request re-arms one new record, also when the unit is already in Single (stage-300); the first record kept is taken after the request |
| `0x28` | `SET_METER_MODE` | `u8 function` | 0..10 (`meter_modes[]` order, §9.3); `BAD_ARG` for 11 and up or a function not usable on this image, `UNSUPPORTED_IN_MODE` outside meter mode (nothing changes). ACK = queued; METER_FRAME `submode` shows the function in force |
| `0x29` | `RUN_STOP` | `u8 running` | mirrors `scope_state.running`. STOP holds the record. RUN (1) in trigger Single re-arms one new record, also when already running (stage-300); before it RUN in Single did nothing to the held record |
| `0x2A` | `GET_DESCRIPTION` | — | the unit's tables in one reply (`DESCRIPTION`, §9.1) |
| `0x2B` | `SET_PROBE` | `u8 channel`, `u8 factor` | channel 1\|2, factor 1\|10; `BAD_ARG` otherwise (§9.1) |
| `0x2C` | `GET_SIGGEN` | — | the generator (`SIGGEN_STATE`, §9.4) |
| `0x2D` | `SET_SIGGEN` | `u8 waveform`, `u32 freq_mHz`, `u16 amplitude_mVpp`, `u8 duty_pct`, `u8 output_on` | `SIGGEN_STATE` with the values in force (rounded, clamped); `BAD_ARG` for an unknown waveform or `output_on` > 1, `UNSUPPORTED_IN_MODE` outside generator mode (§9.4) |
| `0x2E` | `SET_COUPLING` | `u8 channel`, `u8 coupling` | channel 1\|2, coupling 0 DC \| 1 AC (stage-351). `BAD_ARG` otherwise, GND (2) too; `UNSUPPORTED_IN_MODE` outside scope mode; `NOT_READY` when the relay pin did not read back (nothing changed). SCOPE_STATE bytes 38..39 show the coupling in force |

#### Device → host

| Code | Name | Payload |
|---|---|---|
| `0x81` | `ACK` | — (exists) |
| `0x82` | `NAK` | `u8 error_code` (exists); `SET_MODE` `NOT_READY` adds `u8 mode_reached` (stage-300) |
| `0x83` | `DATA` | command-specific (exists) |
| `0x85` | `STATUS` | `device_status_t` (exists) |
| `0x90` | `METER_FRAME` | see §3.5 |
| `0x91` | `WAVEFORM_FRAME` | see §3.5 |
| `0x92` | `SCOPE_STATE` | packed `scope_state_t` |
| `0x93` | `EVENT` | `u8 event_id`, `u8 detail` — mode change, button press, capture armed |
| `0x94` | `DESCRIPTION` | version + sections (§9.1) |
| `0x95` | `SIGGEN_STATE` | `u8 version`, `u8 length`, generator fields (§9.4) |

Add error codes to the existing `ESP_ERR_*` list for `UNSUPPORTED_IN_MODE` and
`NO_CAPTURE_DATA`. **`NO_CAPTURE_DATA` is the correct reply when `fpga_data_ready()` is false.**
Never substitute the demo waveform.

Stage-315 adds `0x0E NO_NEW_DATA`: the reply to `GET_WAVEFORM` with `newer_than` equal to the
id of the record in force. It is not an error: the host has that record and asks again later.
A NAK is a complete reply (the firmware checks the whole request before it answers), so a host
sends its next request at once after a NAK; it waits for the gap timeout only after a timeout.
Codes in use: `0x01`–`0x0E` (`0x0A` reserved, never sent).

#### Streams (for `SUBSCRIBE`)

| ID | Stream | Natural rate |
|---|---|---|
| 1 | meter readings | ~4 Hz — the meter poll task's cadence (`fpga_meter_poll_task`) |
| 2 | waveform frames | see the throughput budget below |
| 3 | events | on change |

Subscriptions are cleared on any parser resync failure and on reconnect, so a dead host cannot
leave the device streaming forever. The device should also stop a stream after N consecutive TX
timeouts.

### 3.5 Frame payloads

**`METER_FRAME` (0x90)** — a flattened subset of `meter_reading_t`, chosen so a host can render
the reading *and* re-derive it:

```
u32  update_count        monotonic; host can detect drops
f32  value               scaled value as the firmware computed it
i16  raw_bcd             raw 4-digit BCD integer, uncalibrated
u8   decimal_pos
u8   result_class        meter_result_class_t (NORMAL/OL/UNDERRANGE/…)
u8   flags               bit0 negative, bit1 ac, bit2 autorange, bit3 hold
u8   submode
u8   unit_variant
u8   unit_len
u8[] unit                ASCII, e.g. "V", "kOhm"
```

Fixed part is 16 bytes up to and including `unit_len` (the implementation, `esp_comm.h`, appends a length-prefixed display string). Sending `raw_bcd` alongside `value` is deliberate: the per-device
calibration problem means a host log should record what the instrument saw, not only what it
concluded.

**`WAVEFORM_FRAME` (0x91)**:

```
u32  frame_id            increments per capture
u8   channel             0 = CH1, 1 = CH2
u8   flags               bit0 = calibrated (currently always 0)
u8   timebase_idx
u8   vdiv_idx
u16  sample_count        1024 today
u16  reserved
u8[] samples             unsigned 8-bit ADC counts, as read from the FPGA
```

12-byte header + 1024 samples = 1036 bytes, one packet per channel. *(Implemented with a
24-byte header — the measured sample rate and volts/div travel in it; see §9 and
`esp_comm.h` for the final layout.)* This exceeds
`ESP_MAX_PAYLOAD`, which is legal in this direction (§2.2) — but a `_Static_assert` or a runtime
guard should document that the 256-byte cap is receive-only, so nobody "fixes" it later.

`flags` bit0 exists so that when real per-range calibration lands (plan §F2) the host can tell
calibrated frames from the current placeholder ones without a protocol version bump. It must
stay 0 until that work is bench-validated.

### 3.6 Throughput budget — read this before promising a frame rate

**Measured (stage-310, unit #1, 2026-11-27).** From stage-310 each CDC write is one USB
transfer (`usb tx oneshot`; the vendor IN interrupt continues a multi-packet transfer), the
writer waits for its completion (timeout 1 s after the last packet that went, not after the
start), a write that ends on a full packet gets a ZLP when the shell task goes idle, a reply
frame goes out in whole 64-byte packets with only its last packet short (`usb merge on`), and
the USB interrupt wakes the shell task when a request arrives (`usb idle wake`; the idle wait
is capped at 10 ms). Host round trip, median of 100, before (64 B per tick, 10 ms idle sleep)
→ after: `PING` 12.0 → 0.46 ms; `GET_WAVEFORM` CH1 28.0 → 2.3 ms; CH1+CH2 47.0 → 4.1 ms. The
two-channel frame rate at 0x14 went from 21.1 to 32.3 frames/s. At 0x10 the frame rate is
the record rate (3.27 frames/s, about one record per 0.31 s), not the link. The three
switches stay in the shell for A/B (`usbstat` prints them and a request time split).

The text below is the stage-030 analysis of the old path (`usb tx packet`):

Derived from the code, **not measured**; treat as an upper bound to be verified on hardware.

`usb_send_bytes()` (`usb_debug.c:145`) sends one 64-byte packet at a time and waits for the
previous transfer to complete, polling with `vTaskDelay(1)` — one FreeRTOS tick, 1 ms at the
configured 1000 Hz tick rate. In the worst case that is **64 bytes per millisecond ≈ 64 kB/s**.

A two-channel waveform frame is ~2 kB, so ~32 ms of TX pacing per frame → **~30 fps ceiling**,
and realistically less. That happens to sit right next to stock's observed runtime cadence of
0x04/0x05 read pairs every ~29 ms (~34 Hz, from the June capture), so ~10–20 fps to the host is
a sane initial target and single-channel streaming is materially cheaper.

If that proves too slow, the fix is a proper zero-copy CDC TX path, not a protocol change. Do not
design around a throughput number nobody has measured.

### 3.7 Versioning

`PING` returns the firmware version string (`esp_comm.c:47`, currently `"0.2.0-dev"`). Add a
protocol version byte to the `STATUS` payload. Host refuses to run against an unknown major.
Unknown command codes must return `NAK/UNKNOWN_CMD`, never silence — silence is
indistinguishable from a dropped packet, and this project has been burned by exactly that class
of ambiguity before.

---

## 4. Host side

### 4.1 Shape

```
tools/openscope_host/
  openscope/
    link.py        transport: port discovery, open, read/write, reconnect
    proto.py       pack/unpack, checksum, command constants
    device.py      high-level API: dev.meter(), dev.waveform(), dev.set_mode()
    cli.py         `openscope` entry point
    plot.py        optional live plot (matplotlib or pyqtgraph)
  tests/
    test_proto.py  pure-Python round-trip tests, no hardware
  README.md
```

`proto.py` must be **fully testable without hardware** — the encoder and decoder are pure
functions over bytes. That is what `tests/test_proto.py` covers, and it is how a contributor
without a 2C53T can still make progress.

### 4.2 CLI sketch

```bash
openscope ports                       # list candidate ports, say which one it would pick
openscope info                        # PING + STATUS
openscope shell                       # passthrough to the ASCII debug shell
openscope meter --log meter.csv       # subscribe to meter stream, append CSV
openscope meter --plot                # live plot
openscope scope --frames 100 --out capture.npz
openscope scope --live                # live waveform window
openscope press MENU                  # inject a button
openscope set mode scope
openscope set timebase 7
```

Every subcommand exits non-zero with a one-line explanation when the device is absent. No
tracebacks for the expected failure.

### 4.3 Dependencies

`pyserial` only, for the core. Plotting stays an optional extra (`pip install openscope[plot]`)
so that logging works on a headless machine. The repo already uses `python3` scripts with
minimal deps; match that.

---

## 5. Milestones

| # | Deliverable | Needs hardware? | Blocked by |
|---|---|---|---|
| M0 | `proto.py` + round-trip tests | no | nothing |
| M1 | Bind `esp_comm` to the CDC RX/TX path; `PING`/`STATUS` answer honestly | yes, to verify | nothing |
| M2 | `openscope info` / `ports` / `shell` | yes | M1 |
| M3 | `GET_METER` + meter stream + CSV logging | yes | M1 |
| M4 | `BUTTON` injection + `SET_MODE` | yes | M1 |
| M5 | `GET_WAVEFORM` + waveform stream + live view | yes | M1, and a build that captures (`guest-coldtrace`) |
| M6 | Full control surface (timebase, vdiv, trigger, run/stop) | yes | M5 |

M0 is doable on any machine. M1–M4 need only the meter, which works. M5 needs the cold-boot
capture path, which now exists but whose calibration does not.

---

## 6. First task — pick this one

**Make `STATUS` tell the truth, and get one real packet out of the device.**

Small, self-contained, testable, and it unblocks everything above.

**Firmware** (`firmware/src/drivers/`):

1. In `usb_debug.c`, add a CDC writer and register it:
   `esp_comm_set_writer(fn)` where `fn` pushes one byte through the existing CDC TX path.
   Buffer bytes and flush per packet — do not call the 64-byte chunked sender once per byte.
2. In `vUsbDebugTask`, before `shell_feed()`, route bytes into `esp_comm_receive_byte()` when a
   packet is in progress or the byte is `0xAA` (§3.2). When it returns true, call
   `esp_comm_process(esp_comm_get_packet())`.
3. Fix `handle_status()` (`esp_comm.c:195`): `status.current_mode` is hardcoded to 0 and
   `status.battery_pct` to 100. Wire them to `current_mode` (`ui/ui.h:76`) and the real battery
   percentage (`drivers/battery.h`). Add a protocol version byte (§3.7).

**Host** (`tools/openscope_host/`):

4. `proto.py`: `encode(cmd, payload) -> bytes` and an incremental `Decoder` class.
5. `tests/test_proto.py`: encode/decode round-trip, a deliberately corrupted checksum that must
   be rejected, a truncated packet that must not be accepted, and resync after garbage.
   **Make the tests fail when they should** — assert the rejection paths, do not just assert the
   happy path. See ground rule 6 in `docs/dev_plan_2026-08-13.md`.
6. `openscope info`: find the port, send `PING` and `STATUS`, print the result. Print a clear
   message and exit 1 when no device is found (§2.4).

**Acceptance:** on a host with no device attached, `pytest tools/openscope_host/tests` passes
and `openscope info` prints "no OpenScope found on /dev/ttyACM*" and exits 1. On a device
running a `guest-coldtrace` build, `openscope info` prints the firmware version, the *actual*
current mode, and the *actual* battery percentage — verified by changing mode on the device and
seeing the reported value change.

**What NOT to do in this task:** do not touch USB descriptors, do not touch
`fpga_spi3_config_sequence()` or `fpga_bitbang_config_sequence()` (bench-validated and fragile,
maintainer-only — `docs/dev_plan_2026-08-13.md` ground rule 2), and do not try to fix the CDC
enumeration bug. If your build does not enumerate, flash `guest-coldtrace`; that is the known-
good configuration.

---

## 7. Open questions

- **Does binary traffic on the shared endpoint disturb the ASCII shell in practice?** Reasoned
  through in §3.2, not tested.
- **Is 64 kB/s the real ceiling?** Answered (stage-310, §3.6): it was the ceiling of the old
  write path; one-shot writes and the idle wake removed it.
- **Does streaming while capturing perturb acquisition?** Reading the FPGA config port on a
  running configured device is known to desynchronise acquisition (Experiment L, `CLAUDE.md`).
  Waveform reads use a different path (0x04/0x05), so this is probably fine — *probably* is not
  a measurement.
- **Should waveform frames carry a timestamp?** Useful for logging; the device has
  `uptime_seconds` and the FreeRTOS tick. Cheap to add now, awkward later.

## 8. Related

- [`docs/design/esp32_coprocessor.md`](esp32_coprocessor.md) — where this framing came from, and
  where it goes next (WiFi/BLE bridge over the same packets)
- [`docs/dev_plan_2026-08-13.md`](../dev_plan_2026-08-13.md) — ground rules, and the bench-gated
  queue that governs calibration and CH2
- [`docs/stock_vs_openscope.md`](../stock_vs_openscope.md) — feature comparison; remote control
  is one of the things stock cannot do at all
- `scripts/serial_cmd.py` — the existing minimal host driver; start here

---

## 9. Implementation notes (2026-10-01)

What exists now: `esp_comm` bound to CDC (`usb_debug.c`), host tool
`tools/openscope_host/` (`openscope ports|info|press|meter|scope|shell|screenshot`) and an MCP
server over it (`scope_waveform` returns header, samples and a summary computed after the
record-head defect). Gated by `scripts/test_remote_proto.py` (C suite + guard mutations) and
`scripts/test_openscope_host.py` (host suites, including an end-to-end run against the real
`esp_comm.c` compiled into a ctypes shim).

Where the implementation departs from, or sharpens, the design above:

| Topic | Design said | Implemented | Why |
|---|---|---|---|
| STATUS payload | `device_status_t` | explicit little-endian v1 layout, protocol version in byte 0 (`esp_comm.h`) | a struct dump's enum width and padding depend on the ABI |
| Unimplemented commands | stubs ACK | `NAK(UNSUPPORTED)`; staging handlers compiled only with `ESP_COMM_TRANSFER_STUBS=1` | an ACK for dropped data is a false success report |
| `BUTTON` | TODO stub | ACK only after `button_scan_inject()` queued it; `NAK(NOT_READY)` if the queue is full; id range checked | same |
| Malformed frames | resync on next `0xAA` | bad checksum and oversize length answer NAK; an oversize frame's announced bytes are swallowed | §3.7 "never silence"; the bytes must not reach the shell |
| Truncated frame | — | abandoned after `ESP_RX_GAP_MS` (50 ms) of silence, **silently** | no request ids: an unsolicited NAK would be taken as the reply to the host's *next* request (found by the e2e suite) |
| Demux | in `vUsbDebugTask` | `esp_comm_route()` in `esp_comm.c` | host-testable |
| Host decoder | — | lengths above 4 KB are noise | a stray `0xAA` announcing a huge length would stall decoding |
| Host after an error | — | waits > 50 ms and drains before the next request | so nothing stale lands in, or answers, the next request |
| `GET_METER` payload | §3.5 | §3.5 plus length-prefixed display text; `NOT_READY` before the first reading; `UNSUPPORTED_IN_MODE` outside meter mode | keeps "OL" etc.; never a zero reading, never the frozen last reading |
| STATUS battery | — | flag bit3 = battery unknown (no sample yet, e.g. booted on USB) | 0 % / 0 mV is not a measurement |
| `WAVEFORM_FRAME` header | 12 B, `u16 reserved` | 24 B: `reserved` is `header_len`; appended `u32 sample_rate_hz`, `u32 uv_per_div`, `u16 counts_per_div`, `u16 head_skip` (`esp_comm.h`) | the host must not guess the scale: the rate and gain are the bench-measured tables (`scope_timebase.c`, `scope_cal.c`), 0 where none exists; `header_len` lets fields be appended without a major bump |
| `WAVEFORM_FRAME` flags | bit0 calibrated | bit0 calibrated (always 0), bit1/bit2 rate/volts MEASURED, bit3 synthetic (never set), bit4/bit5 PROVISIONAL, bit6 time-ordered (trigger at 512), bit7 display/hardware timebase disagree (rate withheld) | flags are derived by the encoder from the tiers, never copied from the provider; a number its tier disowns is zeroed |
| Synthetic data | `synthetic` flag if ever sent | never sent: `NO_CAPTURE_DATA` when `fpga_data_ready()` is false, when no record was ever committed (generation 0), or when the provider marks the record synthetic | a flag the host might ignore is weaker than a refusal (§2.3) |
| `GET_WAVEFORM` coherence | — | `spi3 frame`'s generation bracket: CH1+CH2 copied into the shell scratch under one unchanged even `fpga_acq_frame_generation()`; `frame_id` is that generation | RAM-only, acquisition never parked; one request = one capture on both channels; no new static RAM (+4 B bss) |
| `timebase_idx` | `scope_state` index | the reg 0x01 code in force (`fpga_acq_rate_idx_get()`); rate withheld when the display disagrees | the samples were taken at the hardware's code (the 2026-08-19 divergence) |
| `GET_WAVEFORM` gates | — | `UNSUPPORTED_IN_MODE` outside scope mode; `NOT_READY` if no tear-free copy in 8 tries; `BAD_ARG` for mask 0 or bits above CH2; all channels validated before the first byte | the buffers are not live outside scope mode; never CH1 followed by a NAK |
| `GET_WAVEFORM` newer_than (stage-315) | — | 5-byte form `u8 mask, u32 newer_than`; `NO_NEW_DATA` (`0x0E`) when the record in force has that id, from an id read with no copy (`remote_waveform_id()`: the same mode and data checks, 0 = no record, then the provider names the refusal) and again after the copy | a host that polls faster than the record rate gets a 6-byte NAK instead of a copy of a record it has (stage-315 bench: 89 % of the GUI's transfers at 0x10 were such copies) |
| Section 7 flags (stage-320) | — | `u8 flags` after the revision; bit 0 safe CDC installer, set under `GUEST_BUILD` only | the host picks the update path from the link: `fwload`/`fwapply` runs the installer of the running image, and only a checked one may run it (issue #42) |
| Version | `"0.2.0-dev"` | the build string | the constant was stale |

Transport health (issue #39): the Artery CDC class ignores `SET_CONTROL_LINE_STATE`, so a
wrapped setup handler records DTR. After the host drops DTR (1 → 0: it closed the port) output
is dropped instead of costing a 1 s stall per write; a host that never raises DTR is still
answered. With DTR open, a stall whose IN endpoint is still VALID is a host that stopped reading
(counted, left alone); two consecutive stalls with the endpoint NAK/disabled — packet taken,
completion lost — trigger a soft disconnect/reconnect, which the host tool handles as a replug
(re-sending only queries, never a BUTTON that may already have acted). `usbstat` shows the counters and the endpoint register
captured at the last stall; `usbstat heal on|off` exists for A/B. **Hardware status (2026-10-01):**
EXP-61 could not reproduce the wedge on demand (48 MB clean); EXP-66 (PR #48's branch) caught a natural
one two hours into a session — two consecutive lost-completion stalls during an `opread` dump — and the
heal fired once: the port re-enumerated by itself, no reset, no replug. One occurrence; the wedge's
mechanism is still open, and PR #48 keeps the triggering stall's snapshot in its own fields.

**Endpoint flag-clear fix (PR #83).** The mechanism: Artery's `USB_CLEAR_TXTC` / `USB_CLEAR_RXTC`
read-modify-write `USB->ept[n]` and write the other completion flag back as read. Bulk IN and bulk
OUT share EPT1, so a completion that lands between the read and the write is erased: a lost IN
completion is the wedge above; a lost OUT completion leaves the OUT endpoint NAKing (the device
stops hearing the host). `usb_conf.h` replaces both macros so the other flag is written as 1
(`usb_ept_flags.h`, host test `make test-usb-ept-flags`). Safety net: the shell task finds the OUT
endpoint at NAK with no completion pending on two polls 10 ms apart and finishes what the ISR would
have done; `status` ("Lost OUT completions recovered") and `usbstat` (`lost_out_recovered`) count
it, and it should stay 0. The heal stays on as the backstop for the IN side.

**Host that stops reading (stage-150).** The first stall with the IN endpoint still VALID sets a
latch. While the latch holds and the packet is still VALID, each write is dropped at once
(`tx_dropped_stalled`) instead of waiting 1 s per 64-byte chunk; the frame being written stops at
the first dropped part (the host decoder drops the truncated frame). The latch clears when the
packet completes. If the packet leaves with no completion (endpoint NAK, flag 0), the latch clears
and the normal wait runs, so lost-completion stalls still count toward the heal. A host that opens
the port and stops reading costs the shell task about 1 s, not one second per chunk.

**DTR, banner, stale bytes (stage-150).**

* DTR low after DTR high (the host closed the port): output is dropped (`dropped_closed`) and an IN
  packet still armed is taken back (`in_cancels`), so the next open does not get stale bytes.
  Commands that arrive still run. Input that arrives while DTR is low ends the "closed" state: a
  host that opens the port without DTR gets its replies.
* The banner is never sent at configuration time (nobody reads the port then). It is sent when DTR
  goes 0 → 1 (a port open), or on the first input after enumeration if that input does not start
  with `0xAA` (a terminal that never sets DTR). A binary host that opens with DTR low gets no banner
  and no bytes before its first reply. The host library opens with DTR high and drains the banner
  (`Device.open()`); bytes outside frames are decoder text.
* `usbstat` line 5: `tx latch: latched= dropped_stalled= in_cancels= banners=`; line 6:
  `rx: lost_out_recovered=`.
* stage-310, `usbstat` line 7: `usb tx: oneshot|packet merge=on|off idle=wake|sleep writes=
  bytes= zlps= detached=` (`detached`: transfers cut off from the caller's buffer after a
  1 s stall); line 8: `usb idle: waits= woken= shell stack free= words`; line 9: `usb req: n=
  avg= max=` (first RX byte seen to last write complete), `to first tx`, `in tx`, `no tx`.
  `usbstat timing reset` zeroes them. `usb tx|idle|merge` with no argument print the setting.

### 9.1 Device description, probe, remote badge (stage-086)

**`GET_DESCRIPTION` (`0x2A`, no payload) → `DESCRIPTION` (`0x94`).** One reply holds what a
host needs to show practical values instead of codes. `0x94`, not `0x93`: `0x93` is the
planned `EVENT` above. Payload, little-endian:

```
u8   version             1
then sections to the end of the payload:
u8   id
u16  len                 bytes of data that follow
u8[] data
```

A host skips a section whose id it does not know, and ignores bytes at the end of a known
section that it does not read. A later stage appends a section (meter functions, generator)
without a version change. Sections in version 1 (239 bytes in total):

| id | Section | Data |
|---|---|---|
| 1 | timebase | `u16 samples_per_div` (32), `u8 n` (21), then per reg `0x01` code 0..n-1: `u32 sample_rate_hz` (0 = no rate), `u8 tier` |
| 2 | ranges | `u16 counts_per_div` (32), `u8 n` (10 ranges), `u8 channels` (2), then per channel (CH1 first), per range: `u32 uv_per_div_bnc` (0 = no volts meaning), `u8 tier` |
| 3 | trigger | `i16 level_min`, `i16 level_max`, `u8 center_code`, `u16 num`, `u16 den`, `u8 code_min`, `u8 code_max`, `i8 record_offset` |
| 4 | probe | per channel (CH1 first): `u8 factor` (1 or 10) |

Tiers: 0 none, 1 provisional, 2 measured. The encoder zeroes a value whose tier is none and
sends tier none for a zero value, as in the waveform header. The rates and gains are the
bench tables of `scope_timebase.c` and `scope_cal.c` (bench unit #1), not rounded.
Time per division = `samples_per_div / sample_rate_hz`. Volts per division at the BNC =
`uv_per_div_bnc / 1e6`; at the probe tip, multiply by the probe factor.

Trigger level (`fpga_trigger_code_from_level()`): the UI level is clamped to
`[level_min, level_max]` (−100..100), then

```
code = clamp(center_code + trunc(level * num / den), code_min, code_max)
     = clamp(128 + trunc(level * 256 / 206), 1, 254)      trunc = toward zero (C division)
```

`code` goes to SPI reg `0x08`. The FPGA compares the ADC with it, and the record carries the
ADC value minus 28, so the capture fires where the record crosses `code + record_offset`
(`record_offset` = −28, EXP-55/56). One level step is `num/den` = 1.243 ADC counts, so
`volts per step = volts_per_div / counts_per_div * num / den`. This is a gain only: the zero
point is not calibrated, so a level has no absolute volts value.

**`SET_PROBE` (`0x2B`): `u8 channel` (1|2), `u8 factor` (1|10).** Writes the same
`scope_state` field as the unit's probe menu and the PRM-key cycle; `scope_cal` applies it to
every volts readout. `BAD_LENGTH` / `BAD_ARG` for a bad request (nothing changes). Like the
other host sets, it writes no flash itself: the settings store (an append log with a 2 s
settle window) saves it on the next button press, MENU, or power-off countdown.

**`SCOPE_STATE` append.** Bytes 36..37 are `u8 probe[2]` (CH1, CH2), and the length byte is
38. The version stays 1: a host reads the length byte and ignores what it does not know, so a
host from before this append parses the reply unchanged (`test_end_to_end.py` runs the
stage-085 parser against the new encoder). `uv_per_div` keeps its meaning (the probe is
included), and from this stage it is exactly `uv_per_div_bnc × probe` of the description; the
waveform header uses the same number.

**`SET_COUPLING` (`0x2E`, stage-351): `u8 channel` (1|2), `u8 coupling` (0 DC, 1 AC).** The
same relay write as the CH1/CH2 keys (`fpga_apply_coupling()`: PD12 = CH1, PD13 = CH2, HIGH =
DC). ACK only when the pin reads back at the level asked for; the label and the key's popup
change after the relay did. GND (2) is `BAD_ARG`, as on the keys: no ground path is known on
this board. Scope mode only (`UNSUPPORTED_IN_MODE` otherwise, as `SET_VDIV`: the front end is
shared with the meter). No flash write: like the other host sets, the settings store saves it
at the next key press, MENU, or power-off countdown. A coupling write opens a record window
like a range write (`acq_cfg` I-110), so the first record after it is a new one.

**`SCOPE_STATE` coupling append (stage-351).** Bytes 38..39 are `u8 coupling[2]` (CH1, CH2:
0 DC, 1 AC, the relay in force), and the length byte is 40. The version stays 1. A host from
before the append ignores the two bytes (`test_end_to_end.py` runs the stage-085 parser
against the new encoder); a 38-byte reply has no coupling and means "unknown", not DC. The
per-channel reserved bytes (23, 31) are not used: older firmware sends 0 there, which would
read as DC.

**Remote badge.** The status bar shows "PC" while the last valid frame came in less than 3 s
ago (`esp_comm_host_active()`, `ESP_HOST_ACTIVE_MS`). Shell text and corrupt frames do not
count. The display loop repaints the badge when that state changes; the 1 s status-bar tick
also draws it.

### 9.2 Unit identity and API level (stage-190)

**DESCRIPTION section 7 "identity".** Appended after section 4 (id 5 is the meter, §9.3; id 6
is the generator, §9.4). A host from before this stage skips it by the rule of §9.1.

```
u8[12] uid           MCU unique ID: the words at 0x1FFFF7E8, 0x1FFFF7EC, 0x1FFFF7F0,
                     each little-endian (as `mem read 0x1FFFF7E8 3` shows them)
u16    api_level     see below
u8     target_len    then char target[target_len]: the make goal, e.g. "guest-coldtrace"
u8     rev_len       then char rev[rev_len]: git revision, e.g. "0a1af35", "0a1af35-dirty",
                     "unknown" (a build outside git)
u8     flags         stage-320; a host that reads no flags byte takes 0.
                     bit 0 = safe CDC installer: `fwload` + `fwapply` of this image may
                     install a guest image (set in guest builds only; the strict gate
                     checks the RAM installer of `make guest` and `make guest-coldtrace`,
                     `scripts/test_ramfunc_isolated.py`)
```

The texts have no NUL and are cut to 31 bytes. Fields added later go at the end; a host reads
the fields it knows and ignores the rest. The reply is 280 bytes for "guest-coldtrace" and a
7-digit revision (286 with "-dirty"), 320 bytes at most (stage-272 appends section 5: 444
bytes, 610 at most, §9.3; stage-320 adds the flags byte: one more). The USB serial number that Windows shows is made from the
same ID by the vendor CDC code (`cdc_desc.c` `get_serial_num()`): 8 hex digits of
`(ID1 + ID3) mod 2^32`, then 4 hex digits of `ID2 >> 16`. It is a hash: the ID cannot be
calculated from it.

**`api_level`.** One number that says which link features the firmware has. Rules:

* A host reads "no section 7" (or no `GET_DESCRIPTION`) as level 0.
* Level 1 = this stage: sections 1-4 and 7, `SET_PROBE`, every command before them.
* Level 2 = stage-272: `SET_METER_MODE` and section 5 (§9.3).
* Level 3 = stage-282: `GET_SIGGEN`, `SET_SIGGEN` and section 6 (§9.4).
* Level 4 = stage-315: `GET_WAVEFORM` `newer_than` and NAK `NO_NEW_DATA` (§3.4).
* Level 5 = stage-320: section 7 `flags` (bit 0 safe CDC installer: the update wizard offers
  the update over USB with no key presses, `openscope update --path auto`).
* Level 6 = stage-351: `SET_COUPLING` (`0x2E`) and the SCOPE_STATE coupling bytes 38..39
  (the library, CLI and GUI coupling control, backlog 490).
* Raise the level by 1 in the change that adds a command, a section or a field that the GUI
  uses. Never lower it. A fix that does not change the link does not raise it.
* The GUI states the lowest level that it needs. Below that level it asks for a firmware
  update. Programs compare `api_level`; people and bench records use the git revision.

**Build identity elsewhere.** The `version` shell command keeps its `Build:` line as before
(scripts parse it) and adds `Git: <rev>  Target: <target>  API: <level>` and
`UID: <word1> <word2> <word3>`. The `PING` reply and STATUS `fw_version` are
`OpenScope <date> <time> <rev>` (44 bytes at most with "-dirty"; the field is cut at 48). The
`Makefile` sets the revision with `git describe --always --dirty --abbrev=7 --exclude='*'`
(the bare hash, not the `v0.x-N-g<sha>` form) and `-c core.autocrlf=true -c
core.filemode=false`, so a WSL build of a Windows checkout is not always "dirty". A
non-`clean` incremental `make all` keeps the revision of its last full compile of
`usb_debug.c`; every guest target cleans first.

### 9.3 Meter function over the link (stage-272)

**DESCRIPTION section 5 "meter".** Sent after section 7 (a host walks the sections by id, so
the order does not matter; sections 1-4 and 7 are unchanged). Left out when the firmware gives
no functions.

```
u8   n               11 on this tree (METER_SUBMODE_COUNT)
then per function:
u8   id              the SET_METER_MODE argument and the METER_FRAME submode
u8   usable          1 = bench-checked on this image, 0 = SET_METER_MODE refuses it
u8   name_len        then char name[name_len]: as the LCD shows it, e.g. "DC Voltage"
u8   unit_len        then char unit[unit_len]: e.g. "V", "kOhm"
```

The texts have no NUL; a name is cut to 15 bytes, a unit to 7. Names and units come from the
LCD's table (`meter_ui.c` `meter_modes[]`), the usable flags from one table in
`fpga_meter_plan.c` that cites its bench record: on `guest-coldtrace` from stage-272 DC V,
AC V, resistance, continuity and diode are usable (stage-270 bench, unit #1); DC mA, DC A,
AC mA, AC A, capacitance and temperature are not checked (G-470) and are refused. An image
that never sends a function selector (a warm-handoff build without `FPGA_METER_SUBMODES`)
marks DC V only. The section is 161 bytes (164 with its header) for the 11 functions of this
tree. A host from before this stage skips id 5 (`test_end_to_end.py` runs the stage-086 and
stage-270 parsers against the new encoder).

**`SET_METER_MODE` (`0x28`): `u8 function`.** The same path as the meter's Function softkey:
`meter_submode`, the meter screen's resets (min/max, hold, relative), then
`fpga_request_meter_mode()` to the meter poll task. Replies:

* `ACK` when the request is queued. The meter chip takes about 1.4 s (up to about 4.5 s), and
  `GET_METER` answers `NOT_READY` meanwhile; a METER_FRAME whose `submode` equals the request
  is from the new function. Resistance and AC V show their autorange values (`OL`, 0.0000 V)
  for about 1.3-2 s more (`testing.md` C-310 in the agent notes).
* The function in force already: `ACK`, nothing changes (no new chip transition; the min/max
  stay). So a resend after a lost reply is safe.
* `BAD_LENGTH` (not 1 byte), `BAD_ARG` for 11 and up (provider not called), `BAD_ARG` for a
  function that section 5 marks not usable (in any mode), then `UNSUPPORTED_IN_MODE` outside
  meter mode. Nothing changes after a refusal. The unit's Function key still reaches all 11.
* Like every host set, no flash write: the settings store saves `meter_submode` on the next
  button press, MENU, or power-off countdown.

The old `u8 layout` byte of the planned row is gone: the layout is an LCD view, and a host has
its own views.

Host library: `proto.MeterFunction`, `Description.meter_functions` (empty for older
firmware), `Description.meter_function(id_or_name)`, `Description.meter_function_name(submode)`,
`Device.set_meter_function(id_or_name)`. Names match with case, `-`, `_` and spaces ignored.
CLI: `openscope set meter <name>` (for example `dc-voltage`, `resistance`; exit 64 for a name
the firmware does not list, nothing sent; exit 2 for a refusal), `openscope describe` lists the
functions, `openscope meter` prints the function name of each reading.

### 9.4 Signal generator over the link (stage-282)

The generator is stock V1.2.0's model (stage-280): DAC channel 2 on PA5, 100 samples per
cycle, paced by TMR7. 13 waveforms, whole Hz from 1 to 50,000, amplitude 0 to 3.0 V in 0.1 V
steps, duty 0 to 100 % (it changes Square and Sawtooth only). **There is no offset:** a cycle
runs from about 0 V (DAC code 20) up to the amplitude, so a sine of amplitude 2.0 V has its
middle at about 1 V. A later model with an offset appends fields (the length rule).

**`GET_SIGGEN` (`0x2C`, no payload) → `SIGGEN_STATE` (`0x95`).** Payload, little-endian:

```
u8   version         1
u8   length          bytes in this payload (16); fields may be appended
u8   waveform        0..12, the order of section 6
u32  freq_mHz        the set frequency (whole Hz x 1000)
u16  amplitude_mVpp  the set amplitude (0.1 V x 100)
u8   duty_pct
u8   output_on       the output switch (the LCD ON/OFF)
u8   owner           0 none (output off), 1 the unit (keys, shell), 2 a host (SET_SIGGEN)
u32  actual_mHz      the frequency the timer makes; 0 = no signal at the jack
                     (output off, frequency 0 set at the keys, or an image with no output path)
```

**`SET_SIGGEN` (`0x2D`): `u8 waveform`, `u32 freq_mHz`, `u16 amplitude_mVpp`, `u8 duty_pct`,
`u8 output_on` (9 bytes).** All fields every time (a host that changes one field reads
`GET_SIGGEN` first). The firmware rounds the frequency to whole Hz and the amplitude to 0.1 V
(half up), clamps the frequency to 1 Hz .. 50 kHz (0 Hz is "no output" in stock: use
`output_on`), the amplitude to 3.0 V and the duty to 100 %, loads all fields at once (one
cycle rebuild), and answers `SIGGEN_STATE` with the values in force. The LCD repaints from the
new values. No flash write. Refusals, after which nothing changes:

* `BAD_LENGTH` (not 9 bytes), `BAD_ARG` for waveform 13 and up or `output_on` above 1 (the
  provider is not called);
* `UNSUPPORTED_IN_MODE` outside generator mode (the stage-230 rule of the scope sets; outside
  generator mode the mode rule below would turn the output off at once).

**Owner and host lease.** Only an off-to-on change sets the owner: `SET_SIGGEN` makes it the
host, the keys or the shell `siggen on` make it the unit. A change of the other fields while
the output stays on keeps the owner, so a host that edits a signal turned on at the keys does
not take it over. Output that a host owns goes off when the link goes quiet: the USB task
checks on each pass of its loop (10 ms when idle), and the output goes off when no valid frame
came for 3 s (`ESP_HOST_ACTIVE_MS`, the "PC" badge clock). Output that the unit owns has no
lease. A program that wants the output on keeps talking to the unit (`GET_SIGGEN` each 1 s is
enough). The library never sends `SET_SIGGEN` again by itself after a lost port, so after a
reconnect the output is off until a program asks again.

**Mode rule.** The output goes off when the unit leaves generator mode (MENU, `SET_MODE`, the
shell mode commands), whoever owns it. Stock may keep it on (fork `4bf87c07`); not checked on
a stock unit (G-480 in the agent notes).

**DESCRIPTION section 6 "siggen".** Sent after section 5. Left out when the firmware gives no
waveforms.

```
u8   output_path     1 = this image drives the jack; 0 = settings only, the output stays off
u32  freq_min_mHz    1000
u32  freq_max_mHz    50,000,000
u32  freq_step_mHz   1000
u16  amp_max_mVpp    3000
u16  amp_step_mV     100
u8   duty_min        0
u8   duty_max        100
u8   n               13
then per waveform:
u8   id              the SET_SIGGEN argument
u8   has_duty        1 = the duty changes this waveform (Square, Sawtooth)
u8   name_len        then char name[name_len]: as the LCD shows it, e.g. "Sine", "Rev Step"
```

Names have no NUL and are cut to 15 bytes. A later field goes after the list. The section is
152 bytes (155 with its header) for the 13 names of this tree. A host from before this stage
skips id 6 (`test_end_to_end.py` runs the stage-086 and stage-272 parsers against the new
encoder). The output frequency is `100 x` the TMR7 update rate, so above about 37 Hz the step
between reachable frequencies is about `f^2 / 2.4e6` (10 kHz: 42 Hz); `actual_mHz` shows it.

Host library: `proto.SiggenState`, `proto.SiggenInfo` (`Description.siggen`, `None` for
older firmware), `Device.siggen()`, `Device.set_siggen(waveform=None, freq_hz=None,
amp_v=None, duty_pct=None, output_on=None)` (None keeps the unit's value; returns the values
in force), `proto.parse_quantity()` (`1k`, `2.5`, `100m`). CLI: `openscope siggen` prints the
generator in words; `openscope siggen set --wave square --freq 1k --amp 3 --duty 50 --on
[--for S]` (exit 64 for a value the CLI refuses, nothing sent; exit 2 for a refusal of the
unit). With `--on` the CLI polls `GET_SIGGEN` each 1 s for `S` seconds (default 0 = until
Ctrl+C), then exits, and the lease turns the output off about 3 s later. There is no
`--offset`. `openscope describe` lists the limits and the waveforms.
