# cc1101-wizzard v2 - PlatformIO (RP2040, RadioLib backend)

A serial-CLI tool for the TI **CC1101** sub-GHz radio, running on an **RP2040**
(Raspberry Pi Pico) under the Arduino framework. It lets a host (a terminal or
an application such as an Android app) drive the radio over a simple text
protocol: set any CC1101 register/parameter, store named work profiles, run
stored/startup scripts, monitor incoming frames non-blocking, and transmit raw
packets or OOK pulse trains.

The boot banner reports the firmware version, build number and build timestamp
(e.g. `CC1101 Wizard tool v2.1 build 38 (built Oct 21 2026 11:35:12) ...`); the
same identity is available machine-readable via `info`.

The firmware does **not** interpret protocols. The monitor emits only the raw
captured data (hex or JSON); decoding/encoding is the host's job. For signals
that use the CC1101's own packet format, the chip's **hardware packet handler**
(preamble, sync word, length byte, address filter, CRC-16, FIFOs) can be used
directly via `radio <iface> pkt ...` and the packet-mode monitor.

## Radio driver layer

This variant drives the CC1101 through **[RadioLib](https://github.com/jgromes/RadioLib)**
instead of the ELECHOUSE `SmartRC-CC1101-Driver-Lib`. RadioLib's SPI works on
current arduino-pico cores, so this project builds on the **latest core with no
version/toolchain pinning** - it sidesteps the ELECHOUSE-vs-new-SDK SPI breakage
that forces the ELECHOUSE build back to arduino-pico 3.0.0.

RadioLib defines a class named `CC1101` in the global namespace, which would
clash with this firmware's own radio wrapper. To avoid the clash:

- `rl_cc1101.cpp` is the **only** translation unit that includes RadioLib. It
  holds the RadioLib `CC1101` instance and exposes a flat C-style API
  (`rl_cc1101.h`) with no RadioLib types.
- `cc1101.ino` keeps the firmware's radio wrapper class (named `RadioDev`,
  same public interface as before) and implements it by calling those `rl_*`
  functions.

So `radio_params`, `radio_handler`, `Monitor`, `radio_pulses`, `radio_raw` and
the rest stay driver-agnostic.

## Hardware / wiring

CC1101 is wired to **SPI0**. Pins are defined in `src/settings.h`:

| Signal | RP2040 GPIO |
|--------|-------------|
| SCK    | 2           |
| MOSI   | 3           |
| MISO   | 4           |
| CS/SS  | 5           |
| GDO2   | 6           |
| GDO0   | 7           |

RadioLib drives CS (`ss`) itself as a plain GPIO, so no hardware CS is set up
(see `src/platform_rp2040.ino`). GDO0 is used both as the RadioLib IRQ line
(packet mode) and as the async direct-mode data line (OOK capture / replay).

## Build / upload / monitor

```
pio run
pio run -t upload
pio device monitor      # 115200 baud
```

RadioLib is pulled automatically via `lib_deps` (`jgromes/RadioLib@7.8.1`).
A 0.5 MB LittleFS partition holds profiles, env variables and startup scripts.

## CLI overview

Line-based, one command per line, terminated by CR or LF. The firmware echoes
input and replies `OK` on success or an error hint otherwise.

Line limits (see "CLI limits" below): up to **255 characters** and **64
whitespace-separated tokens** per line.

### info

Device / firmware identification, so a host can reliably recognise the device
and its firmware version.

```
info          # JSON (default, host-parseable)
info text     # same data, human-readable
```

JSON fields: `device`, `variant`, `fw`, `build`, `built` (compile date/time),
`cli` (CLI protocol version), `driver` ("radiolib"), `begin` (RadioLib begin()
status), `platform`, `radios`, and an `interfaces` array with `name`, `present`,
`chip_version` and `partnum` per radio. A genuine CC1101 reports
`chip_version` = 20 (0x14).

### radio

```
radio list                         list radio interfaces
radio help                         command help
radio <iface>                      show interface info (all parameters)
radio <iface> info                 same as above
radio <iface> get <param>          read one parameter
radio <iface> set <param> <value>  set any parameter (generic)
radio <iface> set_<param> <value>  convenience form, e.g. radio r0 set_freq 433920000
radio <iface> get_<param>
radio <iface> set mod <2fsk|gfsk|ook|4fsk|msk|0..4>
radio <iface> set syncword <high> <low>
radio <iface> set pa <-30..12 dBm>
radio <iface> rx | tx | idle | reset | rssi
radio <iface> scan <startKHz> <stopKHz> [stepKHz] [thresholdDbm]
radio <iface> sweep start|stop|status  (see "sweep" below)
radio <iface> send <hexstring>     (alias of 'pkt send')
radio <iface> pkt ...              (see "pkt" below)
radio <iface> jam <ms>             (0 = until ctrl-c)
radio <iface> pulses ...           (see "pulses" below)
```

Only `r0` exists for now (one CC1101 on SPI0). Frequencies are in Hz for
`set_freq` / `set freq` (e.g. `433920000`).

### pkt (hardware packet engine)

Packets through the CC1101's own packet handler. Only the **payload** is given
or returned; the chip builds and checks the rest of the frame:

```
[preamble][sync word][length][address][payload ...][CRC-16]
```

```
radio <iface> pkt [cfg] [json]                          show the framing in effect
radio <iface> pkt send <hex> [repeat] [gapMs]           transmit a payload
radio <iface> pkt sendto <addr> <hex> [repeat] [gapMs]  same, explicit address byte
radio <iface> pkt add <hex>                             append to the TX buffer
radio <iface> pkt clear | show                          clear / print the TX buffer
radio <iface> pkt sendbuf [repeat] [gapMs]              transmit the TX buffer
radio <iface> pkt recv [timeoutMs] [json|hex]           wait for one packet
radio <iface> pkt help
```

The frame is configured with the normal radio parameters (`radio <iface> set ...`):

| Part        | Parameters | Notes |
|-------------|------------|-------|
| preamble    | `preamble` (index 0..7 = 2,3,4,6,8,12,16,24 bytes), `pqt` | `pqt` = RX preamble quality threshold |
| sync word   | `syncword <high> <low>`, `syncmode` | 0 none, 1 15/16, 2 16/16, 3 30/32 bits; +4 = also require carrier sense |
| length      | `pktlenmode`, `pktlen` | 1 = variable: length byte sent, `pktlen` = RX max (longer packets are dropped by the chip); 0 = fixed: no length byte, frame is exactly `pktlen` bytes; 2 (infinite) is not usable for packets |
| address     | `addrchk`, `addr` | `addrchk` > 0: address byte sent; RX accepts only `addr` (2: also 0x00, 3: also 0x00 and 0xFF). `pkt send` uses `addr`, `pkt sendto` overrides it |
| CRC-16      | `crc`, `crcaf` | `crcaf` = drop bad-CRC packets in the chip (only for payloads that fit the 64-byte FIFO, <= 61 bytes) |
| coding      | `whitening`, `manchester`, `fec` | |
| RX status   | `appendstatus` | 1 = exact per-packet RSSI/LQI/CRC from the chip (recommended); 0 = status registers read right after the packet |

Length rules: payloads are 1..255 bytes. In **variable** mode the length byte
counts the address byte too (so with `addrchk` the payload is at most 254). In
**fixed** mode payload + address byte must equal `pktlen` exactly.

A CLI line is at most 255 characters (~120 payload bytes in hex), so longer
payloads are loaded with several `pkt add` lines and sent with `pkt sendbuf`:

```
radio r0 pkt clear
radio r0 pkt add 000102030405...      # up to ~120 bytes per line
radio r0 pkt add 7879...
radio r0 pkt sendbuf
```

Example - 2-FSK, 16/16 sync, variable length, CRC, appended status:

```
radio r0 set mod 2fsk
radio r0 set syncmode 2
radio r0 set syncword 211 145
radio r0 set pktlenmode 1
radio r0 set pktlen 255
radio r0 set crc 1
radio r0 set appendstatus 1
radio r0 pkt                          # check the framing
radio r0 pkt send 48656C6C6F          # "Hello"
radio r0 pkt recv 10000               # wait up to 10 s for one packet
```

`pkt recv` output (JSON, default) - the same line format as the packet-mode
monitor:

```
{ "iface":"r0", "ts":123456, "mod":"2fsk", "rssi":-61, "lqi":12, "crc":true, "crcen":true, "len":5, "hex":"48656C6C6F" }
```

`crc` is the chip's CRC_OK flag (only meaningful when `crcen` is true); `addr`
is added when address check is on. `hex` text format:
`r0 ts=123456 2fsk rssi=-61 lqi=12 crc=1 crcen=1 len=5 [addr=N] 48656C6C6F`.
On timeout `pkt recv` prints `pkt recv: timeout` and fails; ctrl-c aborts.

Behaviour:
- Every `pkt` operation first switches to packet mode (`ccmode` 1, `pktfmt` 0)
  and re-writes all framing registers from the stored parameters, because the
  direct (GDO0) modes used by OOK capture/replay change them.
- TX and RX refill/drain the 64-byte FIFO while the packet is on air, so the
  full 255-byte length is usable. RX is polled over SPI (no GDO line is used;
  GDO0 is tri-stated while the packet engine owns the chip).
- `pkt send` / `pkt recv` are blocking; after them the radio is idle. While a
  packet-mode monitor runs on the same interface, `pkt send` transmits and then
  re-arms the monitor; with a direct-mode monitor, stop it first. `pkt recv` is
  refused while any monitor uses the interface.
- Works with every modulation, including OOK (FREND0/PATABLE are armed for
  two-level OOK before TX).

### sweep (spectrum / waterfall source)

The CC1101 has no IQ output, so this is a **swept-tuned spectrum analyzer**:
the radio hops across a span and reads RSSI at every point. One pass = one
output line = one waterfall row. The firmware only measures; drawing,
colouring, averaging and peak-hold are done by the host.

```
radio <iface> sweep start <startHz> <stopHz> <stepHz> [rxbwHz] [lines] [dwellUs] [json|hex]
radio <iface> sweep stop
radio <iface> sweep status
```

- `startHz`..`stopHz` must lie in one band (300-348, 387-464 or 779-928 MHz);
  at most 512 points (`(stop - start) / step + 1`).
- `rxbwHz` - RX filter = resolution bandwidth. 0/omitted = auto: the narrowest
  filter >= `stepHz`, so neighbouring points overlap and nothing falls between
  them. Snapped to the CC1101 values 58035..812500 Hz.
- `lines` - number of lines, 0/omitted = until `sweep stop`.
- `dwellUs` - wait after entering RX before RSSI is read. 0/omitted = auto
  (90 us RX settling + 20/rbw s for the RSSI filter: 434 us at 58 kHz, 114 us
  at 812 kHz). Raise it if lines look smeared.
- The command returns at once; lines are streamed while the CLI stays live.

Output (JSON default, `hex` for a plain line):

```
{ "sweep":"r0", "ts":1260, "f0":433000000, "df":25000, "n":81, "rbw":58035, "rssi":"4242...C4C4..." }
sweep r0 ts=1260 f0=433000000 df=25000 n=81 rbw=58035 4242...
```

`rssi` holds 2 hex digits per point; point `i` is at `f0 + i*df` and

```
dBm = value / 2 - 138        (0.5 dB steps, -138 .. -10.5 dBm)
```

(`value` = CC1101 RSSI register XOR 0x80, i.e. the datasheet conversion with
RSSI_offset 74, shifted to an unsigned byte.)

How it works: before the first line (and every 60 s after, for temperature
drift) the synthesizer is calibrated once per point and the result (FSCAL3..1)
stored. A hop is then IDLE -> write frequency + stored calibration -> RX with
automatic calibration off, ~75 us instead of ~800 us. The per-frequency
FSCTRL0/TEST0 trim normally applied by `set freq` is applied per point too.
Everything runs as a non-blocking state machine in `loop()`.

Speed (simulated timing, real hardware will be somewhat slower): 81 points at
58 kHz rbw ~ 26 lines/s; 11 points at 812 kHz rbw ~ 600 lines/s. Line time is
roughly `points x (dwell + ~40 us)`.

Limits: one frequency is observed at a time, so short bursts (e.g. a 20 ms
OOK remote) show up only in the few points swept while they were on air, or
not at all; continuous and repeating signals show up well. There is no
demodulation or phase - the picture shows where and how strong, not what.

While a sweep runs, commands that would reconfigure the radio (`set`, `rx`,
`pkt`, `pulses`, `scan`, ...) and `monitor start` on that interface are
refused; `info` / `get` still work. `sweep stop` (or the `lines` count
running out) restores the previous frequency, RX bandwidth and MCSM0.

### scan (peak finder)

```
radio <iface> scan <startKHz> <stopKHz> [stepKHz] [thresholdDbm]
```

Blocking; any key stops it. Repeatedly sweeps the range (default 10 kHz step,
58 kHz RX filter) and prints `Signal found at Freq: <kHz> KHz  Rssi: <dBm>`
when the same frequency is the strongest point above the threshold (default
-75 dBm) in two consecutive passes. Each point is tuned with a synthesizer
calibration and RSSI is read only after the RX filter has settled; frequency
and RX bandwidth are restored afterwards. For a full spectrum use `sweep`.

### pulses (OOK raw timing)

Pulse values are durations in microseconds, stored in a shared buffer of up to
**4096** entries (`RADIO_BUFFER_MAIN` = 8192 bytes / 2).

```
radio <iface> pulses count                         number of stored pulses
radio <iface> pulses flush                          clear the buffer
radio <iface> pulses show                           print stored pulses
radio <iface> pulses grab <off> <minUs> <maxUs>     capture into the buffer
radio <iface> pulses add <v> <v> ...                append pulse values
radio <iface> pulses play <off> <n> [repeat] [gapUs]
```

`pulses play`:
- `off`, `n` - start offset and number of stored pulses to transmit. Bounds are
  checked against the **stored** pulse count (`off >= 0`, `off < count`,
  `off + n <= count`).
- `repeat` - optional, how many times to play the sequence (default 1).
- `gapUs` - optional, silent gap between repeats in microseconds (default 0).
  During the gap the radio is back in RX and does not emit.

Examples:
```
radio r0 pulses play 0 2395            # play once
radio r0 pulses play 0 2395 5 10000    # play 5 times, 10 ms gap between repeats
```

Note: `pulses play` is **blocking** - the whole sequence (all repeats plus
gaps) runs on core0, so the CLI is unresponsive for that duration. Keep the
total time short enough for the host's read timeout.

To load large pulse trains, send several `pulses add` lines (up to ~58 values
per line given the 255-char / 64-token line limits) and then `pulses play`.

### profile (named work profiles, stored on LittleFS)

A profile is a named sequence of radio commands (stripped of the `radio <iface>`
prefix) that configures the radio for a given mode. Stored as `/prof_<name>`.

```
profile list
profile show <name>
profile new  <name>
profile add  <name> <command...>      e.g. profile add ook433 set_freq 433920000
profile del  <name>
profile apply <name> <iface>          run the profile's commands on an interface
```

### script (stored scripts on LittleFS)

A script is a plain-text file `<name>.scr` on LittleFS; each line is a CLI
command, run in order. `/init.scr` (or the file named by the `init` env
variable) is executed automatically at boot, **before** the serial/USB loop
starts - handy to auto-configure the radio or apply a profile on power-up.
Blank lines and lines starting with `#` are skipped; while a script runs, each
line is echoed prefixed with `init> `.

```
script list                      list stored scripts
script show   <name>             print a script's lines
script new    <name>             create / clear an empty script
script add    <name> <command>   append a CLI command line, e.g. script add init profile apply ook433 r0
script del    <name>             delete a script
script rename <old> <new>        rename a script
script run    <name>             execute a script now
```

Script names use letters, digits, `_` and `-`, up to 24 characters; lines up to
256 characters. Example - make the radio come up on an OOK profile every boot:
```
profile new ook433
profile add ook433 set_freq 433920000
profile add ook433 set mod ook
script new init
script add init profile apply ook433 r0
# (reboot) -> init.scr runs 'profile apply ook433 r0' before the CLI starts
```

### monitor (non-blocking RX)

```
monitor start <iface> <profile> [json|hex] [minUs] [maxGapUs] [rssiGate] [direct|pkt]
monitor stop
monitor status
```

`monitor start` applies the profile (which sets frequency, modulation,
bandwidth, data rate, etc.) and then listens. The CLI stays live while the
monitor runs, so `monitor stop` and other commands work during monitoring.

- **Packet mode** (default for 2-FSK/GFSK/4-FSK/MSK; for OOK add `pkt` as the
  last argument): the hardware packet engine (see "pkt" above) drains the RX
  FIFO while each packet arrives and prints one line per packet, same format
  as `pkt recv`. `monitor status` also reports `overflows` (RX FIFO overflowed
  because the MCU drained too slowly) and `dropped` (packets the chip
  discarded - address/length filter, CRC auto-flush - or that stalled).
- `monitor status` in direct mode also shows the effective `gate`, `minUs`,
  `maxGapUs` and diagnostics: `triggers` (captures requested by the RSSI
  gate), `empty` (captures that saw no pulse on GDO0), `rssi_max` /
  `rssi_last` (what the gate read). `triggers=0` with a weak `rssi_max` means
  the signal never passed the gate; `empty` close to `triggers` means GDO0
  carried no data. `core1_loops` / `cap_started` / `cap_finished` show that
  core1 is alive and that every capture it begins also returns.
- The capture on core1 never touches the USB serial (key-abort only applies
  to `pulses grab` on core0), and core1 runs on its own 8 KB stack
  (`core1_separate_stack`).
- **Direct mode** (default for OOK; for the other modulations add `direct`):
  every entry into direct RX/TX forces sync word detection off (SYNC_MODE 0),
  PQT 0 and CRC off - RadioLib only does this the first time (cached flag),
  and the packet paths restore the configured framing in between. The
  radio is put into asynchronous direct RX (raw demodulated data on
  **GDO0**). The pulse capture is a tight GDO0 busy-wait that would starve
  core0's USB/CLI, so it runs on the **RP2040 second core** (`loop1` ->
  `monitor_core1_task`); core0 stays free for USB, CLI and SPI. A carrier-sense
  RSSI gate (default -85 dBm, tunable via the `rssiGate` argument) only triggers
  a capture when a signal is present; completed frames are handed back to core0
  via volatile flags and printed.

OOK defaults: `minUs` = 100, `maxGapUs` = 15000, `rssiGate` = -85 dBm.
After `monitor stop`, no further frames are printed.

## Parameter mapping (CLI -> RadioLib)

High-level RadioLib calls: `freq` -> setFrequency, `drate` -> setBitRate,
`dev` -> setFrequencyDeviation, `rxbw` -> setRxBandwidth, `pa` -> setOutputPower,
`mod` OOK -> setOOK. Everything else (`mod` FSK
variants, `chan`, `chsp`, `syncword`, `whitening`, `manchester`, `fec`, `syncmode`,
`pktfmt`, `pktlenmode`, `pktlen`, `crc`, `crcaf`, `dcfilteroff`, `preamble`,
`pqt`, `appendstatus`, `addr`, `addrchk`) is written straight to the CC1101
registers via RadioLib's public `SPIsetRegValue`, so the firmware keeps full
control. Use `radio r0 info` for the current parameter list and values.

`syncword` is written to SYNC1/SYNC0 directly: RadioLib's setSyncWord() would
also force `syncmode` to 16/16 and refuse sync words containing a 0x00 byte.
RSSI/LQI (`radio <iface> rssi`, `scan`, monitor carrier sense) are read live
from the chip's status registers; RadioLib's getRSSI()/getLQI() return values
cached from the last packet RadioLib itself received.

## RX / TX behaviour

- `radio <iface> send <hex>` is an alias of `pkt send <hex>`: hardware packet
  TX with the configured framing; the radio is idle afterwards. Received
  packets are printed by `pkt recv` or while the `monitor` is running.
- `radio <iface> rx` in packet mode arms the hardware packet engine (framing
  restored first); framings it cannot handle (infinite length, synchronous
  serial) get a plain RX strobe.
- `pulses play` transmits in OOK async direct mode and then returns the radio to
  packet RX.

## CLI limits

- Command line: `CMD_MAX_BUFFER_LEN` = 256 (max 255 characters per line).
- Tokens per line: `PARSER_MAX_PARAMS` = 64.

These are deliberately large so a host can send long `pulses add` lines without
truncation or parser rejection. Buffers that join a whole line
(`Parser::buffer`, the `fs write/append` text buffer) are sized to match.

## Project layout

```
src/
  cc1101-wizzard-v2.ino   main sketch: setup/loop, core1 hook (loop1), command registration, init.scr at boot
  cc1101.{h,ino}          RadioDev radio wrapper (driver-agnostic public API)
  rl_cc1101.{h,cpp}       RadioLib shim (the only RadioLib TU), flat rl_* API, hardware packet engine
  radio_handler.ino       'radio' command dispatcher
  radio_packet.{h,ino}    'radio <iface> pkt' commands, packet output format
  radio_sweep.{h,ino}     'radio <iface> sweep' swept spectrum (waterfall source)
  radio_params.{h,ino}    generic parameter table (name/range/get/set)
  radio_iface.{h,ino}     radio interface registry (r0)
  radio_pulses.{h,ino}    OOK pulse capture (core1) / replay / buffer
  radio_raw.{h,ino}       raw byte buffer helper (legacy, no longer used by 'send')
  Monitor.ino             non-blocking RX monitor (packet + OOK/core1)
  rprofile.{h,ino}        LittleFS-backed named profiles + 'profile' command
  script_handler.ino      LittleFS .scr scripts + 'script' command, init.scr runner
  info_handler.ino        'info' command (device/fw identification)
  platform_rp2040.ino     SPI0 bring-up, platform name, RX LED
  settings.h              pins, buffer sizes, firmware identity, feature flags
  Parser / Terminal / CmdHandler / Script / env / files   CLI plumbing
```

## Status

Built with PlatformIO and tested on RP2040 hardware: chip detection, `info`,
parameters, profiles, LittleFS scripts (incl. `init.scr` at boot), the
non-blocking OOK monitor (live CLI, real frames captured on core1), and OOK
pulse replay all work. The hardware packet engine (`pkt`, packet-mode monitor)
was verified against a register-level CC1101 simulator (FIFO refill/drain up to
255 bytes, fixed/variable length, address/length filtering, CRC auto-flush,
FIFO overflow recovery) - exercise it against your own signals on hardware.
The spectrum sweep and the reworked `scan` were verified by running the whole
firmware against that simulator extended with synthesizer calibration and a
frequency-dependent RSSI model (correct bin placement and levels, per-point
calibration actually used, MCSM0/frequency/RX bandwidth restored, refused
commands while sweeping); real-chip timing still needs a check on hardware. If the
chip is not detected, `info text` shows `chip_version` (a genuine CC1101
reports 20 / 0x14).
