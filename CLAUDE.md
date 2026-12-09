# CLAUDE.md: Peltier Controller Firmware

Context for Claude Code sessions on this repo (written 2026-12-09 when moving
from the Windows PC to Ubuntu). Read this first, then `VERSIONS.md`,
`COMMANDS.md` and `docs/test_observations_2026-12-09_beluga-prod008.md`.

## What this is

RP2040 Peltier temperature controller (PlatformIO, Arduino core
earlephilhower, ACAN2040 for CAN at 500 kbit/s, CAN pins RX=GPIO6 / TX=GPIO7).
Used in the Beluga machine: two boards, Peltier 0 = CAN 0x6A1, Peltier 1 = 0x6A2.

- `main` = fw 2.2.0 production (IDs 0x6A1-0x6A4).
- `feature/fan-cooldown` = fw 2.3.0 (pushed, NOT merged into main):
  fans keep running after a run until hot-side heat is gone.
  Logic is in `include/fan_cooldown.h` (pure logic, unit-tested), wired in
  `src/main.cpp`; CAN status flag 0x20 = cool-down active.
- `legacy/v1`, `legacy/v3`: older firmware generations (see `VERSIONS.md`).
- `beluga_python/`: COPY of the Beluga machine's `peltier_can.py` etc.
  for reference only.

## Build and test (Ubuntu)

```bash
pio run -e pico                 # build -> .pio/build/pico/firmware.uf2
pio test -e native              # host unit tests (36 should pass on 2.3.0)
pio run -e pico_debug -t upload # flash over SWD with a Debug Probe (CMSIS-DAP)
```

Flash over USB: 1200-baud touch on the board's serial port puts it in
BOOTSEL, then copy the `.uf2` to the RPI-RP2 drive, e.g.
`stty -F /dev/ttyACM0 1200; sleep 2; cp firmware.uf2 /media/$USER/RPI-RP2/`.
Saved settings (CAN ID, polarity, PID) survive a flash as long as
`CONFIG_MAGIC` in `include/config.h` is unchanged. Check after flashing with
serial `version` and `config` (115200 baud).

## CAN protocol v2 (cheat sheet, full list in COMMANDS.md)

Request on the unit ID (0x6A1), ACK on +0x10 (0x6B1), result/events on +0x20
(0x6C1). Frame: cmd little-endian (2 bytes) | msgType | b3..b6 | b7 param.

```bash
cansend can0 6A1#0102000000000008   # COOL to 8 C
cansend can0 6A1#FB01000000000000   # PELTIER_OFF
cansend can0 6A1#F301000000000000   # READ_STATUS -> 6C1: b3 state, b4 flags, b7 plate C
cansend can0 6A1#F901000000000000   # READ_BOARD_TEMP -> 6C1: b7 board C
cansend can0 6A1#F401000000000000   # READ_VERSION -> 6C1: b4.b5.b6 = major.minor.patch
```

States: 0 IDLE, 1 RAMP, 2 PID, 3 BANG, 5 MANUAL. Flags: 0x01 reached,
0x02 in band, 0x04 heat, 0x08 fan on, 0x10 fan manual, 0x20 cool-down.
FAN_ON (0x01FD) / FAN_OFF (0x01FC) latch manual fan mode until reboot or
serial `fan_auto`; avoid them in tests unless that is the point.

## Hardware access

- Beluga machine: `beluga-prod008.local` (LAN IPv4 192.168.1.197),
  user `beluga`. Ask the user for the password; never write it into files.
  The Pi has can-utils on `can0`.
- The Pi's `/tmp` is wiped on reboot (it rebooted mid-test on 2026-12-09):
  put long test logs in `/home/beluga`. Run long tests with `nohup`.
- Both prod008 boards run fw 2.3.0 since 2026-12-09.

## Status (2026-12-09)

Fan cool-down hardware test PASSED (details in `docs/test_observations_...md`):
- fw 2.2.0 with fans stopping at PELTIER_OFF: plate 8 C -> 34 C (hot side
  heat flowing back). Not a leak.
- fw 2.3.0: fans ran 13 min (P0) / 15.5 min (P1) after PELTIER_OFF, turned off
  by themselves; plates then held 28-29 C for 80+ min (checked until 12:31, board settled to 29 C).

## Open items (next work)

1. Cool-down end rule: the "board <= ref + 4 C" condition never fires on
   prod008 (board settles 30-31 C); fans stopped on "board - plate <= 2.5 C".
   Plan: end when the board has stopped falling (e.g. < 0.5 C over 3 min)
   and the plate is near ref. Add unit tests in `test/test_calcs.cpp`.
2. Hot-side over-temperature guard: on a warm heatsink P0 stalled at
   9-11 C at PWM 255 with board 55-56 C.
3. Optional: flash over CAN like PicoControl (Katapult bootloader at
   0x10000000, app at 0x10004000, `.bin` + `flash_can.py -u <uuid>`,
   UUID-matched jump command). Needs a linker offset for arduino-pico and a
   Katapult build for CAN pins 6/7. Each board needs one last USB/SWD flash.
4. Merge `feature/fan-cooldown` into `main` when the user says so.

## Rules from the user

- Never change or push the Beluga machine repo (`beluga_machine`). Beluga
  Python changes stay in that repo locally, marked with `[PELTIER-...]` tags;
  only copies go in `beluga_python/` here. Do not modify
  `can_utilities/can_interface.py`.
- Do not turn on the CAN heartbeat (keep it OFF); poll instead.
- When cooling both Peltiers: one by one (start the second when the first
  reaches the target); switching both off together is fine.
- Commit/push only when asked. Push remote:
  `git@github-mohan:SudhanshuMohan9368/Peltier_Control_firmware.git`
  (`github-mohan` is an SSH alias in `~/.ssh/config` for the
  SudhanshuMohan9368 key; on a new machine set up that alias or use
  `git@github.com:` with that account's key).
- Talk to the user in short, plain answers; they often ask "what's the
  temperature" during tests: read both boards (plate + board) and answer
  with a small table.
