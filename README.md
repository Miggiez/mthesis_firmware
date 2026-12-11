# Transducer Controller — ESP32 SPI Slave

> **A Multimodal Framework for Volumetric Quality Assurance of Dual-Sided Copper Clad
> Boards** — Juan Miguel Z. Marqueses, Asian Institute of Technology.
>
> It is a standing, solid copper-clad laminate before patterning: no traces, vias or
> components. Surface inspection cannot see a defect that changes the mechanical response, so
> the thesis adds a second modality — the transient vibration of a controlled impact — to two
> camera views of the two faces.

This repository is the actuator + vibration-acquisition half of that second modality: one ESP32
drives the solenoid that strikes the board, records the board's transient response through a
piezo sensor, and reports the result to a Jetson over a 32-byte SPI frame.

There is no WiFi and no MQTT. The Jetson is the SPI **master**; the ESP32 is the **slave**, so
every action starts with a frame clocked by the Jetson.

| Path | What it is |
|---|---|
| `src/main.cpp` | The whole firmware: SPI slave task, capture engine, actuators, OTA |
| `platformio.ini` | ESP32 dev board, Arduino framework, `min_spiffs` partition table |
| `jetson/` | Reference host-side drivers and one-shot patch scripts for the Jetson bridge |

## The job

A strike is a solenoid pulse of `SOLENOID_PULSE_MS` (2 s). The mechanism winds up while the
solenoid is held on and **strikes on release**, not on energising. So the capture window is
anchored to the release:

```
t = 0                  solenoid ON
t = 1960 ms            capture window opens   (SOLENOID_PULSE_MS - CAPTURE_LEAD_MS)
t = 2000 ms            solenoid releases -> impact, early in the buffer
t = 2164.8 ms          window full (1024 samples @ 5 kHz), DATA_READY set
```

Recording is **unconditional**: the window fills whether or not the sensor saw anything, so a
quiet strike still produces data. If the peak sits early in the trace the window opened late;
late in the trace, early; flat everywhere, the sensor has no signal.

The timer that samples the ADC (`onTimer`, 5 kHz) runs on hardware timer group 1 on purpose —
group 0 is shadowed by LEDC timer 0, which drives the conveyor, and sharing it made the capture
run several times too fast.

## Wiring

| Signal | GPIO | Note |
|---|---|---|
| Piezo sensor | 34 | ADC1, 12-bit, 11 dB attenuation (≈3.1 V full scale) |
| Solenoid driver | 17 | active HIGH, latched by firmware, auto-off after 2 s |
| Conveyor motor PWM | 27 | D4184 module, LEDC ch 0, 5 kHz, 8-bit |
| HSPI SCK | 14 | fixed by the HSPI peripheral |
| HSPI MISO | 12 | fixed; strapping pin, must be LOW at boot |
| HSPI MOSI | 13 | fixed |
| HSPI CS | 15 | fixed; strapping pin, must be HIGH at boot |

GPIO12/15 are boot-strapping pins: if the Jetson drives them during ESP32 power-up, add
external bias resistors or the board can fail to boot.

## Wire protocol

One fixed 32-byte full-duplex frame, MSB first, **SPI mode 0** (CPOL=0, CPHA=0). Mode mismatch
shifts every byte by one bit and looks like plausible garbage rather than an error, so it is the
first thing to check when readings are nonsense.

```
MOSI, request:            MISO, response:
  [0]    CMD                [0]    STATUS bitfield
  [1]    ARG                [1]    TAG = echo of CMD
  [2..31] 0x00              [2..3] LEN, u16 little-endian = bytes still ahead of this chunk
                            [4..31] DATA, 28 payload bytes (CMD_READ_DATA / CMD_OTA_STATUS)
```

Because a slave must pre-load its reply before the master clocks, the reply to frame *N* arrives
in frame *N+1*. The TAG echo is what lets the host tell a real reply from a lagged one.

### Commands (MOSI[0])

| Code | Name | Effect |
|---|---|---|
| `0x00` | `CMD_NOP` | nothing; just read STATUS (heartbeat) |
| `0x01` | `CMD_STRIKE` | solenoid ON, schedule capture window 40 ms before release |
| `0x02` | `CMD_STOP` | solenoid OFF, cancel scheduled arm, disarm + drop buffer |
| `0x05` | `CMD_ARM` | start a capture window now, no strike (manual tap) |
| `0x06` | `CMD_READ_DATA` | ARG = chunk index; reply carries bytes `ARG*28 .. +27` |
| `0x08` | `CMD_CLEAR` | discard the captured buffer without sending it |
| `0x09` | `CMD_CONV_STOP` | belt 0 % |
| `0x0A` | `CMD_CONV_SLOW` | belt 40 % |
| `0x0B` | `CMD_CONV_MED` | belt 70 % |
| `0x0C` | `CMD_CONV_HIGH` | belt 100 % |
| `0x0D` | `CMD_CONV_DUTY` | ARG = explicit duty 0..255 (used by a ramping loop) |
| `0x10` | `CMD_OTA_BEGIN` | DATA[0..3] = image size, little-endian |
| `0x11` | `CMD_OTA_DATA` | ARG = byte count (≤28), DATA = bytes |
| `0x12` | `CMD_OTA_END` | verify image, switch boot partition, reboot |
| `0x13` | `CMD_OTA_STATUS` | DATA[0] state (0 idle / 1 receiving / 2 done), DATA[1] error, DATA[2..5] written |

Codes `0x03`, `0x04`, `0x07` are retired and do nothing.

`CMD_READ_DATA` is **stateless**: the reply is a pure function of the ARG chunk index, so the
same ARG always returns the same bytes and chunks may be requested in any order or repeated. 2048
bytes at 28 per frame is 74 chunks (`0..73`), the last one 4 bytes. An earlier cursor-based
version advanced on every internal reply build — many times per real frame — and silently skipped
roughly a quarter of the samples; that is why it is stateless now.

### Status bits (MISO[0])

| Bit | Mask | Meaning |
|---|---|---|
| 0 | `0x01` | ARMED — capture window open |
| 1 | `0x02` | TRIGGERED — signal crossed `TRIGGER_THRESHOLD` (reporting only; does not gate capture) |
| 2 | `0x04` | DATA_READY — a full buffer is waiting |
| 3 | `0x08` | SOLENOID — output currently HIGH |
| 4 | `0x10` | CONV_MOTOR — belt running (any non-zero duty) |
| 5 | `0x20` | BUSY — defined but never set now that reads are stateless |
| 6 | `0x40` | LINK_OK — a valid frame was seen within `LINK_TIMEOUT_MS` |
| 7 | `0x80` | reserved |

## Fail-safes

The link watchdog fires after `LINK_TIMEOUT_MS` (3 s) of no decoded frames — sized for the
Jetson's 10 Hz heartbeat, leaving ~30 missed frames of margin. On timeout it drops the solenoid,
stops the belt and disarms capture.

**`ENABLE_LINK_FAILSAFE` is currently `false` in `src/main.cpp`.** The `[SAFE]` message is still
printed once on the transition and LINK_OK is still reported, but outputs are left untouched.
This is a bench-debugging switch to isolate unexplained watchdog trips (see the comment above the
constant for the 2026-09-23 evidence); with it off, a crashed Jetson leaves the belt energised
until the mains switch. Restore it to `true` before any run where the belt or solenoid can reach a
person.

Two other guards worth knowing about: a frame shorter than 32 bytes is discarded rather than
decoded (a stray `0x02` used to read as `CMD_STOP` and disarm the solenoid), and commands are
queued from the SPI task to the main loop so slow work never misses a frame.

## Build and flash

```sh
pio run -t upload            # USB, first time and after a partition-table change
pio device monitor -b 115200 # serial log
```

`platformio.ini` pins `ESP32SPISlave@^0.8.0` and `board_build.partitions = min_spiffs.csv`.
The partition change is needed for OTA (the default table has one app slot, so an image has
nowhere to land) and **cannot itself be applied over the air** — one USB flash after changing it,
after which OTA works. Boot prints `[OTA] update slot: ...`; `NONE` or 0 bytes means the running
table is still the single-slot default.

## OTA over SPI

Stream the firmware `.bin` in 28-byte frames: `CMD_OTA_BEGIN` with the size, repeated
`CMD_OTA_DATA` (ARG = length, DATA = bytes), then `CMD_OTA_END`, which calls `Update.end(true)`,
switches the boot partition and reboots ~1.5 s later. There is no separate commit step, and a
short image is rejected (`err 8`) rather than committed. Error codes: 1 begin failed, 2 not
receiving, 3 write failed, 4 end without begin, 5 end failed, 6 zero size, 7 zero-length data,
8 incomplete image.

## Diagnostics

The serial log is the main tool when a capture looks wrong:

- `[PIEZO] armed: ...` once per second while armed, `[PIEZO] window closed: ...` after a capture.
  `min` / `peak` / `span` (peak-to-peak) and `last` come straight from the ISR.
- `clipped(0)` / `clipped(4095)` count samples sitting on an ADC rail. Any non-zero count means
  the analogue front end is saturating and that record cannot give a modal frequency or damping
  ratio — add attenuation or a mid-rail bias before trusting the capture.
- A flat `span` means a frozen DC level (module unpowered, wrong pin, or a digital output sitting
  still), not necessarily a silent strike.
- To calibrate `TRIGGER_THRESHOLD`, run a strike and set it to roughly half the working peak.
  As long as recording is unconditional this only affects the TRIGGERED flag, not whether data
  exists.

## Host side (`jetson/`)

- `esp32_link.rs` — `Esp32Link` drop-in for the RPP bridge: 1 MHz, mode 0, `/dev/spidev0.0`.
- `esp32_link_orin.rs` — variant that also bit-bangs CS through `gpiod` at 500 kHz, with 50 µs
  setup/hold padding.
- `patch_main.py`, `disable_heartbeat.py` — one-shot patches for the Jetson bridge
  (`~/sorting/src/main.rs`), not libraries. They rewrite the heartbeat thread to take the link
  lock blocking (a skipped heartbeat starves the watchdog) and disable it behind
  `ENABLE_HEARTBEAT` for bus-contention experiments.

Both Rust files predate the stateless `CMD_READ_DATA`: they clock ARG=0 every time and carry
comments about a slave-side cursor, so they cannot stream a full buffer from the current
firmware. The bridge that actually runs the rig lives in `~/sorting/src`.

## Where to change what

| Want | Edit |
|---|---|
| Strike force / pulse length | `SOLENOID_PULSE_MS` |
| Where the impact lands in the buffer | `CAPTURE_LEAD_MS` |
| Capture length / rate | `VIBRATION_SAMPLES`, `SAMPLE_RATE` (must stay in sync with the host) |
| Trigger reporting threshold | `TRIGGER_THRESHOLD` after a `[PIEZO]` reading |
| Belt speed presets | `CONV_DUTY_*` |
| Watchdog / fail-safe | `LINK_TIMEOUT_MS`, `ENABLE_LINK_FAILSAFE` |
| Frame or payload size | `SPI_FRAME_SIZE`, `SPI_DATA_IN_FRAME` — and the host side, exactly |
