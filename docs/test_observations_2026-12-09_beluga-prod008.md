# Peltier fan cool-down: hardware observations, Beluga prod008, 2026-12-09

Why the Peltier plates went above room temperature after a cooling run, and how
firmware 2.3.0 fixes it. Three tests on the same machine on the same day.

## Summary

- After a cooling run the plate warmed well above room (to 34 C) because the fans
  switched off together with the Peltier. Heat stored in the hot-side heatsink
  (board sensor 52-56 C while holding 8 C) flows back through the unpowered
  Peltier into the plate.
- It is **not** an electrical leak and **not** the firmware driving the Peltier:
  both boards reported IDLE with the H-bridge off during every warm-up.
- Firmware 2.3.0 keeps the fans running after a run until the hot side has cooled
  (13-15 min on this machine), then switches them off by itself. The plates
  then held at 28-29 C for 80+ min (last reading 12:31) instead of 34 C.
- Side finding: on a warm heatsink, Peltier 0 stalled at 9-11 C at full PWM.

## Setup

| Item | Value |
|---|---|
| Machine | beluga-prod008, machine software running |
| Boards | 2 new Peltier controller boards (RP2040 + 2x BTN8962), 2 fans each |
| CAN IDs | Peltier 0 = 0x6A1 (replies 0x6B1 / 0x6C1), Peltier 1 = 0x6A2 (replies 0x6B2 / 0x6C2), 500 kbit/s |
| Target | COOL 8 C (`cansend can0 6A1#0102000000000008`), PID hold, reached band 2 C |
| Readings | READ_STATUS (`F301...`) and READ_BOARD_TEMP (`F901...`) from the Pi every ~9 s, replies logged with candump |
| Room | about 25-26 C |

Temperatures are whole degrees C as reported over CAN. "Plate" = Peltier-side
NTC; "board" = board NTC, used as an indicator of hot-side heat.

## Test 1: fw 2.2.0, stop with fans kept on (manual FAN_ON)

09:30 P0 COOL 8 C (reached 09:33); 09:35 P1 COOL 8 C (reached 09:38);
09:39 FAN_ON then PELTIER_OFF on both.

| Time | P0 plate | P0 board | P1 plate | P1 board | State |
|---|---|---|---|---|---|
| 09:30 | 26 | 26 | 25 | 27 | idle, before start |
| 09:38 | 8 | 52 | 9 | 47 | both holding 8 C |
| 09:39 | 12 | 50 | 11 | 47 | Peltiers off, fans on |
| 09:42 | 22 | 36 | 21 | 34 | fans on |
| 09:54 | 27 | 29 | 26 | 28 | fans on |
| 10:01 | 27 | 28 | 26 | 28 | fans on, steady |

## Test 2: fw 2.2.0, stop with fans off (PELTIER_OFF + FAN_OFF)

10:02 both COOL 8 C. 10:10:43 P1 at 8 C -> PELTIER_OFF + FAN_OFF. P0 never
reached 8 C; switched off manually at 9 C at 10:16:55.

| Time | P0 plate | P0 board | P1 plate | P1 board | State |
|---|---|---|---|---|---|
| 10:06 | 11 | 50 | 8 | 49 | P1 holding, P0 in RAMP |
| 10:10 | 11 | 56 | 8 | 54 | P1 off, fan off |
| 10:12 | 10 | 55 | 21 | 51 | |
| 10:14 | 10 | 55 | 29 | 48 | |
| 10:16 | 9 | 55 | 32 | 45 | P0 off, fan off |
| 10:18 | 21 | 52 | 33 | 43 | both off |
| 10:20 | 29 | 49 | 33 | 42 | |
| 10:24 | 32 | 44 | 34 | 39 | |
| 10:29 | 34 | 40 | 34 | 38 | |
| 10:37 | 34 | 36 | 34 | 36 | steady |

The plates passed room temperature about 2-2.5 min after switch-off.
P0 stall: from 10:06 to 10:14 in RAMP at PWM 255, plate stuck at 10-11 C while
its board went 50 -> 56 C; PID hold at 10:15, reached 9 C, not 8 C.

## Test 3: fw 2.3.0, stop with PELTIER_OFF only (no fan commands)

Both boards flashed with `dist/firmware_NEW_board_2.3.0_fan_cooldown.uf2` over
USB (saved CAN ID / polarity / PID kept). One by one: 10:59:09 P0 COOL 8 C
(reached 8 C at 11:06:20, 430 s); then P1 COOL 8 C while P0 kept holding
(reached 8 C after 325 s); 11:11:45 PELTIER_OFF to both together. No fan
command was sent at any point. `cd` = status flag 0x20 (cool-down active).

| Time | P0 plate | P0 board | P0 fan | P1 plate | P1 board | P1 fan |
|---|---|---|---|---|---|---|
| 11:11:45 | 8 | 54 | on | 8 | 52 | on |
| 11:11:53 | 9 | 54 | on (cd) | 9 | 52 | on (cd) |
| 11:12:47 | 16 | 46 | on (cd) | 16 | 44 | on (cd) |
| 11:14:00 | 20 | 39 | on (cd) | 20 | 38 | on (cd) |
| 11:16:06 | 24 | 34 | on (cd) | 24 | 34 | on (cd) |
| 11:17:54 | 26 | 32 | on (cd) | 26 | 32 | on (cd) |
| 11:20:01 | 27 | 31 | on (cd) | 27 | 31 | on (cd) |
| 11:22:43 | 28 | 31 | on (cd) | 28 | 31 | on (cd) |
| 11:24:50 | 28 | 31 | **off** | 28 | 31 | on (cd) |
| 11:27:14 | 28 | 31 | off | 28 | 31 | **off** |
| 11:29:57 | 29 | 31 | off | 28 | 31 | off |
| 11:59:55 | 29 | 30 | off | 28 | 30 | off |
| 12:05:35 | 29 | 30 | off | 28 | 30 | off |
| 12:16:46 | 29 | 29 | off | 28 | 30 | off |
| 12:31:15 | 29 | 29 | off | 28 | 29 | off |

- Fan ran after Peltier off: P0 about 13 min, P1 about 15.5 min, then switched
  off by the firmware.
- Both ended by the "board - plate <= 2.5 C" rule. The "plate <= ref + 1 C and
  board <= ref + 4 C" rule (ref 26 C -> board <= 30 C) never fired: on this
  machine the board settles at 30-31 C.
- No idle re-wake was needed: the board stayed within 3 C of the plate.
- The Pi rebooted at 11:41:32 (not triggered by the test; the boards restarted
  too), so the detailed log from 11:30 to 11:41 was lost. Readings at 11:59 and
  12:05, 12:16 and 12:31 were taken by hand.

## Comparison (time after Peltier off)

| After stop | Test 1: fans kept on | Test 2: fans off | Test 3: fw 2.3.0 |
|---|---|---|---|
| at stop | 8 | 8-9 | 8 |
| ~1 min | 11-12 | 13-14 | 12 |
| ~3 min | 21-22 | 27-29 | 18-19 |
| ~6 min | - | 32 | 26 |
| ~10 min | - | 33 | 28 |
| ~15 min | 26-27 | 34 | 28 |
| ~22 min | 26-27 steady | 34 steady | 28 |
| ~48 min | - | - | 28-29 steady |
| ~80 min | - | - | 28-29 steady (board 29) |

Board (hot side): at stop 47-52 / 54-56 / 52-54 C; steady 28 / 36 / 30 C.

## Conclusions

1. The overshoot comes from hot-side heat flowing back when the fan stops with
   the Peltier. In fw 2.2.0 auto mode the fan follows the run state, so every
   normal stop behaved like Test 2.
2. fw 2.3.0 fixes it on hardware: plates 28-29 C instead of 34 C, fans stop by
   themselves after 13-15 min.
3. Plates end 1-2 C warmer than Test 1 (fans on throughout) because the fans
   stop while the board is still about 31 C.

## Open items

- Cool-down end rule: replace the fixed "board <= ref + 4 C" with "board has
  stopped falling (e.g. < 0.5 C over 3 min) and plate near ref" so it fits
  machines whose enclosure runs warmer than the room.
- Hot-side over-temperature guard for the P0 stall at 9-11 C on a warm heatsink.
- Optional: CAN flashing (Katapult + UUID, as in PicoControl) so boards can be
  updated without opening the panel.
