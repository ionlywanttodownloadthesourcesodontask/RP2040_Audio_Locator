# RP2040 Audio Locator

Firmware for a Raspberry Pi Pico (RP2040) that works out **which direction a sound beacon is coming from**. It uses a Sipeed 6+1 circular MEMS microphone array.

A speaker plays a known, repeating sound: an 18–22 kHz noise burst or a chirp. The Pico records all microphones at the same time, finds the sound, measures how much later it arrives at each mic (time difference of arrival, TDOA), and fits a direction to those delays. It sends a heading 10 times per second as a small binary packet over UART and USB.

- Sample-synchronous capture of 6 (or 7) I2S mics with **one PIO state machine + DMA**, with no CPU involvement
- Baseband matched-filter detection, echo rejection, sub-sample cross-correlation (1/16 sample), and a robust least-squares plane-wave fit
- Hand-written Cortex-M0+ assembly for the inner DSP loops, run from RAM
- Beat lock on the beacon's repeat period, to reject echoes and stray sounds
- Dual-core: core 1 does audio and DSP, core 0 does the link and a transparent USB ↔ UART bridge
- No heap, no blocking calls, and no text output: the serial link carries only binary data

---

## Hardware

| Part | Notes |
| --- | --- |
| Raspberry Pi Pico (RP2040) | Runs at 200 MHz (`PICO_USE_FASTEST_SUPPORTED_CLOCK`) |
| Sipeed 6+1 mic array | MSM261S4030H0 I2S MEMS mics, 4 data lines, 40 mm radius |
| Speaker playing the beacon sound | Must play the same signal that the firmware is set up for (see [Beacon signals](#beacon-signals)) |
| *(optional)* Host device on UART0 | Receives heading packets; anything it sends back is forwarded to USB |

### Wiring

| Pico pin | Signal | Mic array |
| --- | --- | --- |
| GP2 | I2S data line 0 | `MIC_D0` |
| GP3 | I2S data line 1 | `MIC_D1` |
| GP4 | I2S data line 2 | `MIC_D2` |
| GP5 | I2S data line 3 *(only needed for the center mic)* | `MIC_D3` |
| GP6 | Bit clock (SCK) | `MIC_CK` |
| GP7 | Word select (WS) | `MIC_WS` |
| GP0 | UART0 TX → host RX | — |
| GP1 | UART0 RX ← host TX | — |
| 3V3, GND | Power | 3V3, GND |

The four data pins must be consecutive, and WS must be the pin right after SCK. To move them, change `pin_data0` and `pin_sck` in `mic_array::Config` ([src/mic_array.h](src/mic_array.h)).

**Mic layout:** outer mic *k* sits at *k* × 60° clockwise from mic 0. Headings are reported clockwise from mic 0, so mark mic 0 on your enclosure as the "forward" direction (or use the heading offset below).

---

## Building

You need the [Raspberry Pi Pico SDK](https://github.com/raspberrypi/pico-sdk), version 2.1 or newer for `PICO_USE_FASTEST_SUPPORTED_CLOCK`, and an `arm-none-eabi` GCC toolchain.

```bash
export PICO_SDK_PATH=/path/to/pico-sdk
```

```bash
cmake -S . -B build
```

```bash
cmake --build build -j
```

The output is `build/RP2040.uf2`. Hold **BOOTSEL** while you plug in the Pico, then copy the `.uf2` file to the `RPI-RP2` drive that appears.

The board defaults to `pico`. To change it, pass `-DPICO_BOARD=<board>` to the first `cmake` command.

---

## Configuration

The main settings are compile-time constants at the top of [src/main.cpp](src/main.cpp):

| Setting | Default | Meaning |
| --- | --- | --- |
| `kProfile` | `GapBeacon` | Which sound the speaker plays: `GapBeacon`, `AudibleChirp` or `UltraChirp` |
| `kUseCenterMic` | `false` | Add the center mic to the fit. Needs `MIC_D3` wired to GP5 |
| `kMirror` | `false` | Flip left and right if headings come out mirrored |
| `kHeadingOffsetDeg` | `0` | Rotate the output so 0° points where you want it |
| `kLinkBaud` | `115200` | UART0 baud rate |
| `kPacketPeriodMs` | `100` | Heading packet interval (10 Hz) |
| `kLockTimeoutMs` | `500` | The "locked" flag is only set if the beacon was heard this recently |

For finer control, see `tdoa::Config` in [src/tdoa.h](src/tdoa.h). It covers geometry, detection thresholds, fit tolerances, beat-lock behavior and output smoothing. Every field has a comment.

### Beacon signals

| Profile | Sound | Repeat | Mic sample rate |
| --- | --- | --- | --- |
| `GapBeacon` | 18–22 kHz noise code, 42.7 ms on / 42.7 ms off | 85.33 ms | 48 828.125 Hz |
| `AudibleChirp` | 2 → 10 kHz linear chirp, 10 ms | 100 ms | 48 828.125 Hz |
| `UltraChirp` | 18 → 22 kHz linear chirp, 8 ms | 100 ms | 62 500 Hz |

The `GapBeacon` reference is stored in [src/beacon_template.h](src/beacon_template.h). That file was generated from `gap-beacon.wav` by `gen_beacon_template.py`. The chirp profiles expect audio made by `make_chirp.py`. Those scripts and audio files are not part of this repository yet.

> **Note:** the beacon template is only valid at exactly 48 828.125 Hz. That rate is 125 MHz / 2560 = 200 MHz / 4096, so it works at either system clock. `Locator::begin()` fails if the mic sample rate doesn't match.

---

## Output: heading packets

Every 100 ms the firmware sends one 19-byte packet on **UART0 TX** and on **USB CDC**. It sends a packet even when there is no new reading; in that case it repeats the last good one and clears the `NEW` flag.

```
offset  size  field
0       1     0xA5            sync
1       1     0x5A            sync
2       1     type            0x01 = heading
3       1     len             13
4       13    payload         little-endian, see below
17      2     CRC-16/CCITT-FALSE over bytes 2..16 (poly 0x1021, init 0xFFFF), little-endian
```

| Payload offset | Type | Field | Meaning |
| --- | --- | --- | --- |
| 0 | `u16` | `seq` | Increments every packet |
| 2 | `u8` | `flags` | `0x01` HAS_FIX, `0x02` NEW, `0x04` LOCKED, `0x08` MIC_FAULT |
| 3 | `u16` | `heading_cdeg` | Smoothed heading, 0–35999 = 0–359.99°, clockwise from mic 0 |
| 5 | `u16` | `instant_cdeg` | Last good reading without smoothing |
| 7 | `u8` | `quality` | 0–255 maps to 0–1 |
| 8 | `u8` | `snr_db` | Detector level above the noise floor, in dB |
| 9 | `u16` | `age_ms` | Time since the last good reading; `0xFFFF` = no reading yet |
| 11 | `u16` | `compute_us` | Processing time of the last sound (diagnostics) |

The USB port also carries bytes forwarded from UART0 RX. A receiver should therefore scan for `A5 5A`, read the type and length, and accept the frame only if the CRC matches. Minimal Python decoder:

```python
import struct, binascii

def parse(buf: bytes):
    """Yield heading dicts from a byte stream (keep leftover bytes between calls)."""
    i = 0
    while (i := buf.find(b"\xA5\x5A", i)) != -1 and i + 19 <= len(buf):
        frame = buf[i:i + 19]
        if frame[2] == 0x01 and frame[3] == 13 and \
           binascii.crc_hqx(frame[2:17], 0xFFFF) == struct.unpack_from("<H", frame, 17)[0]:
            seq, flags, hdg, inst, q, snr, age, cus = struct.unpack_from("<HBHHBBHH", frame, 4)
            yield dict(seq=seq, flags=flags, heading=hdg / 100, instant=inst / 100,
                       quality=q / 255, snr_db=snr, age_ms=age, compute_us=cus)
            i += 19
        else:
            i += 1
```

### USB ↔ UART bridge

Core 0 also works as a transparent bridge. Bytes the USB host writes go out on UART0 TX, and bytes received on UART0 RX are sent to the USB host. Heading packets and forwarded data share the UART TX buffer, and the firmware only ever queues a packet whole. This lets a PC talk to the device on the other end of the UART through the Pico.

---

## How it works

```
 Mics ──I2S──► PIO SM ──DMA──► 32 KB ring buffer          (background, no CPU)
                                     │
 Core 1  ── tdoa::Locator::poll() ◄──┘   every 0.5 ms
           1. Detect     onset on one mic vs. a rolling noise floor
           2. Baseband   mix 18–22 kHz down to ±2 kHz, low-pass, decimate ×4
           3. Recognize  complex matched filter against the known sound
           4. Echoes     first strong envelope peak = direct path
           5. Direction  per-pair envelope cross-correlation (1/16-sample interp)
                         → weighted, outlier-robust plane-wave least squares
           6. Beat lock  on-period sounds lock; late ones are treated as echoes
                │ queue
 Core 0  ── LinkState ──► 10 Hz heading packet ──► UART0 TX + USB
           USB ⇄ UART0 bridge
```

**Capture ([src/mic_array.cpp](src/mic_array.cpp)).** An 8-instruction PIO program generates SCK and WS and samples all four data lines on the same clock edge. That makes every channel sample-synchronous, which TDOA needs. A DMA channel streams the PIO FIFO into an aligned 32 KB ring buffer (about 21 ms of audio) that wraps automatically. Reads check the DMA position to detect any data that was overwritten mid-copy.

**Locator ([src/tdoa.cpp](src/tdoa.cpp)).** After a sound is detected, a 768-frame window from every mic is converted to complex baseband. The matched filter decides whether it is really the beacon. Each of the 15 mic pairs (21 with the center mic) gives a delay estimate. A weighted, iteratively re-weighted least-squares fit then finds the direction that best explains all the delays. Fits are rejected if they don't look like a single far-field source. Accepted headings are smoothed on the unit circle, and low-quality fits move the estimate less. The direction fit is adapted from the `fit_delays()` method in *tagalong*.

**DSP kernels ([src/tdoa_dsp.S](src/tdoa_dsp.S)).** The complex multiply-accumulate and the dual FIR filter are hand-written Thumb-1 assembly. They are placed in `.time_critical` so they run from SRAM. When compiled for a non-ARM target, portable C versions in [src/tdoa_dsp.h](src/tdoa_dsp.h) are used instead, which allows running the DSP on a PC.

### Status codes

On core 1, each examined sound produces a `tdoa::Status`. Only `Ok` results update the heading.

| Status | Meaning |
| --- | --- |
| `Ok` | Located |
| `NoMatch` | Loud, but doesn't look like the expected sound |
| `OffBeat` | Looks right but arrived off the expected beat (while locked) |
| `FewPairs` | Too few mic pairs agreed on a delay |
| `Geometry` | Pair delays don't fit a single far-field source |
| `Overrun` | Window was overwritten before it could be read |
| `DeadMic` | A mic channel was all zeros |
| `Edge` | Sound too close to the window edge |

---

## Project layout

```
├── CMakeLists.txt          Pico SDK build (target: RP2040)
├── pico_sdk_import.cmake
└── src/
    ├── main.cpp            Settings, core 1 audio loop, core 0 link and bridge
    ├── mic_array.{h,cpp}   PIO + DMA I2S capture for the Sipeed array
    ├── tdoa.{h,cpp}        Detection, recognition and direction finding
    ├── tdoa_dsp.{h,S}      Cortex-M0+ assembly inner loops (+ portable C versions)
    ├── link_packet.h       Heading packet format and CRC
    └── beacon_template.h   Generated I/Q template of the gap beacon
```

---

## Troubleshooting

- **`MIC_FAULT` flag set.** `mic_array::init()` or `Locator::begin()` failed. Check that the profile's sample rate gives a valid mic clock (1–4 MHz SCK) and that the system clock is 200 MHz or 125 MHz.
- **Never gets a fix.** Make sure the speaker plays the sound that `kProfile` expects. Then check the wiring. A missing data line shows up as `DeadMic`.
- **Heading is mirrored or rotated.** Set `kMirror` and/or `kHeadingOffsetDeg`.
- **Jumpy heading in echoey rooms.** Give the beat lock a few bursts to engage, or raise `smoothing_ms` in `tdoa::Config`.
