# Peltier Controller Firmware v2

PlatformIO project for the RP2040-based bidirectional Peltier (TEC) controller.
CAN over PIO (MCP2562E transceiver) + 2x BTN8962 half-bridge H-bridge.

## Build

```
pio run
```

## Upload

Assumed method: **USB mass-storage (BOOTSEL/UF2)** — hold BOOTSEL, plug in
USB, then:

```
pio run -t upload
```

If you're using a picotool or SWD debug probe (picoprobe/CMSIS-DAP) instead,
tell Claude/update `platformio.ini` with the matching `upload_protocol`
(`picotool` or `cmsis-dap`) — this project currently assumes UF2 drag-and-drop
via the default `mbed`/RP2040 bootloader upload path.

## Serial monitor

```
pio device monitor -b 115200
```

## File layout

```
include/
  config.h        — pins, PWM/ramp/PID constants, CAN bitrate/pins/queue sizes,
                    autotune + adaptive-tuning constants (includes can_protocol.h)
  can_protocol.h  — CAN protocol v2: IDs (+0x10 ACK / +0x20 response), command
                    codes, status block, events, versions (pure, native-testable)
  reached_math.h  — target-reached band + 2 s dwell detector (pure, native-testable)
  types.h         — State/Mode enums, Config struct, stateName()/modeName() helpers
  ntc_math.h      — pure Steinhart-Hart conversion (no Arduino dep, native-testable)
  ntc.h           — readTemp() declaration (ADC sampling + ntc_math.h)
  autotune_math.h — pure relay-feedback Ziegler-Nichols gain calc (native-testable)
  adaptive.h      — pure hysteresis-band self-tuning step/clamp (native-testable)
  state.h         — extern decls for shared FSM/temperature/fan/cfg globals
  bridge.h        — disableBridge() / applyPWM()
  control.h       — startRun/stopRun, PID, ramp, bang-bang hold, PID autotune
  storage.h       — loadConfig()/saveConfig() (flash EEPROM)
  can_bus.h       — CAN transport globals, canInit(), canService(), counters
  serial_cmd.h    — checkSerial()

src/
  main.cpp      — setup() + loop() only, wires the modules together
  ntc.cpp, bridge.cpp, control.cpp, storage.cpp, can_bus.cpp, serial_cmd.cpp
  state.cpp     — global variable definitions

test/
  test_calcs.cpp — native Unity tests: ntc_math.h, types.h helpers,
                   autotune_math.h, adaptive.h, can_protocol.h, reached_math.h
```

`state.h`/`state.cpp` hold FSM, temperature, fan, and `cfg` — CAN-transport
globals (`canBus`, the RX/TX queues, counters, `lastHeartbeat`, etc.) live in
`can_bus.h`/`can_bus.cpp` instead, since they're specific to the ACAN2040
driver rather than the controller's own state.

### Native tests (no board needed)

```
pio test -e native
```

Requires a host C/C++ toolchain (MinGW gcc/g++ on Windows — if `pio test`
fails with `'gcc' is not recognized`, add your MinGW `bin/` dir to `PATH` for
that shell). Exercises `ntc_math.h`'s ADC→temperature conversion (room-temp
reference point, open/shorted-probe sentinel), the `stateName()`/
`modeName()` string helpers, `autotune_math.h`'s Ziegler-Nichols gain
calculation (known-value check + zero-amplitude/zero-period rejection), and
`adaptive.h`'s hysteresis-band step/clamp logic — all otherwise only
reachable by flashing hardware, running a real thermal cycle, and reading
serial output.

## Notes / assumptions made during migration

- **Board:** stock Raspberry Pi Pico (`board = pico`). If this is actually a
  custom RP2040 board with a different pinout, the pin `#define`s in
  `include/config.h` and/or a custom `boards/*.json` will need updating.
- **Core:** `earlephilhower` (arduino-pico), pulled via
  `maxgerhardt/platform-raspberrypi` — required for PIO-based CAN.
- **CAN library:** `obdevel/ACAN2040` (pinned via git URL in `platformio.ini`).
  Note: this is the correct/only maintained `ACAN2040` for RP2040 — there is
  no `khoih-prog/ACAN2040` package, despite a similar naming convention used
  by that author's other libraries.
- **F_CPU:** resolves to 125 MHz (RP2040 default under earlephilhower core),
  confirmed non-zero — CAN bit timing (`CAN_SYSCLK = F_CPU`) is sane.
- **analogWrite():** arduino-pico defaults to 8-bit resolution (0-255) at
  1 kHz, matching the sketch's `PWM_MAX_VAL = 250` assumption. No ramp/PID
  timing behavior changes vs. the original Arduino IDE build.
- Build verified with `pio run`: 0 errors, RAM 3.8%, Flash 4.1%.

## Temperature signal filtering

Raw NTC reads carry ~0.3-0.5 C of sample-to-sample noise. Everything that
consumes `tempPeltier`/`tempBoard` (both hold loops, autotune, CAN temp
reports, the status line) reads an exponential-moving-average-smoothed
value instead — `emaFilter()` in `include/ntc_math.h` (native-tested),
applied once per `loop()` with `TEMP_FILTER_ALPHA` (`config.h`, default
0.1). A bad read (`-999` sentinel) passes straight through so the
`tempPeltier > -500` validity guards still trip. Before this, unfiltered
noise false-triggered the bang-bang turn-off and let the relay autotune
"measure" a sub-second (i.e. fake) limit cycle.

## Runtime config (no reflash needed)

CAN ID, H-bridge polarity, PID gains, hold strategy, and the adaptive
hysteresis band are all runtime-configurable over serial (115200 baud) and
persisted in flash-emulated EEPROM. Nothing is written to flash until you
explicitly `save`.

Full serial + CAN command reference (including run/heat/stop/temp/fan,
manual `kp`/`ki`/`kd`/`band`, and the complete CAN frame/payload layout):
see [COMMANDS.md](COMMANDS.md).

| Command          | Effect                                                        |
|-------------------|----------------------------------------------------------------|
| `can_id <id>`     | Set CAN ID in RAM. Accepts decimal or `0x`-hex, range 0x6A1-0x6A4 |
| `invert_on`       | Swap COOL/HEAT H-bridge polarity (RAM only)                   |
| `invert_off`      | Restore normal H-bridge polarity (RAM only)                   |
| `hold_bangbang`   | Use bang-bang (hysteresis) hold once ramp reaches target       |
| `hold_pid`        | Use PID hold, with `cfg.kp/ki/kd` (default)                    |
| `adapt_on`        | Enable adaptive hysteresis-band tuning (default on)            |
| `adapt_off`       | Disable it — band stays fixed at its current value            |
| `adapt_reset`     | Reset hysteresis band back to the 1.0C default                |
| `autotune cool <C>` / `autotune heat <C>` | Run relay-feedback PID autotune (see below) |
| `pid_default`     | Reset Kp/Ki/Kd to the compile-time defaults (30 / 1.0 / 0), RAM only |
| `save`            | Persist current config to flash                               |
| `config`          | Print current (in-RAM) CAN ID, polarity, hold mode, PID gains, band |

Defaults on first boot / blank flash: CAN ID `0x6A1`, polarity NORMAL,
hold **PID**, Kp=30 Ki=1.0 Kd=0, hysteresis band 1.0C, adaptive tuning ON.

**Config struct versioning:** `CONFIG_MAGIC` was bumped
(`0xC0FFEE02` → `0xC0FFEE03` → `0xC0FFEE04`) so a stale saved config is
detected and rewritten with clean defaults on the first boot after
updating, rather than carrying old values forward. The `…04` bump has an
unchanged struct layout — it exists to wipe a unit that had bad autotune
gains persisted and to pick up the new hold-mode / gain defaults. Re-`save`
after flashing to keep a deliberate CAN ID or polarity.

## PID Autotune (relay-feedback / Astrom-Hagglund)

`autotune cool <C>` or `autotune heat <C>` puts the controller into a
dedicated `AUTOTUNE` state: it drives a 0/full-PWM relay around the target
temperature (small deadband so ADC noise can't chatter it), and measures
the resulting oscillation once it settles into a steady limit cycle:

1. First cycle is discarded (startup transient).
2. Any cycle shorter than `AUTOTUNE_MIN_PERIOD_S` (5 s) is rejected as
   noise/relay-chatter rather than a real thermal limit cycle — the run
   throws away what it has measured and restarts.
3. The next `AUTOTUNE_MIN_CYCLES` (6, in `config.h`) settled cycles' period
   and peak-to-peak/2 amplitude are averaged.
4. Ziegler-Nichols closed-loop tuning derives base `Kp`/`Ki`/`Kd`
   (`include/autotune_math.h`, native-tested).
5. A thermal-system boost multiplier (`Kp x8`, `Ki x4` — the same
   correction the v1 firmware found necessary on real TEC hardware, since
   raw ZN under-tunes systems with a long thermal time constant) is
   applied, and the result is written to `cfg.kp/ki/kd`.
6. The controller returns to `IDLE`. Nothing is persisted — `save` to keep
   the new gains after reboot.

Safety:
- An **8-minute timeout** aborts the run if oscillation never settles.
- A **period sanity check** (`AUTOTUNE_MIN_PERIOD_S`) rejects a run whose
  averaged period is implausibly short — this is what stops a noisy sensor
  from yielding `Kp~1900 / Ki~15000`. The relay switching deadband
  (`AUTOTUNE_NOISE_BAND`, now 0.5 C) must stay above the filtered noise
  floor for the same reason.
- An **amplitude-too-small** check refuses gains computed from a plant that
  isn't really oscillating (stuck sensor, dead bridge).
- A **physical-range backstop** (`AUTOTUNE_MAX_KP` / `AUTOTUNE_MAX_KI`)
  discards the result if the post-boost gains come out absurd; nothing is
  applied and `cfg.kp/ki/kd` are left untouched.

If autotune ever writes bad gains anyway, `pid_default` restores
Kp=30 / Ki=1.0 / Kd=0 in RAM (then `save`).

Autotune finds gains for **PID hold**, which is the default hold strategy —
its output takes effect on the next `run`/`heat`. If you have switched to
bang-bang (`hold_bangbang`), autotune's gains sit unused until you switch
back with `hold_pid`.

## PID hold loop

`computePID()` (`src/control.cpp`) is a plain positional PID on the
filtered temperature with these guard rails:

- **Conditional integration (anti-windup):** the integrator stops
  accumulating whenever the output is already railed and the error would
  push it further into the rail. Without this, the integrator wound up
  during ramp-in and held full power for a minute past the setpoint.
- **`PID_I_TERM_LIMIT`** (250, PWM counts): the integrator is clamped by
  how much PWM its term may command (`PID_I_TERM_LIMIT / Ki`), not by a raw
  bound — so a small Ki still has authority to close a large steady-state
  offset. A raw cap here is what left the plate stuck ~8 C above target at
  half power.
- **`PID_DT_MAX`** (1 s) caps the timestep so a stalled loop iteration
  can't lurch the integrator.
- **Filtered derivative:** the D term is low-passed (`PID_D_LPF_ALPHA`) on
  top of the already-smoothed temperature. Default `Kd = 0`.
- **`PID_DELTA_MAX`** (25) rate-limits PWM change per `PID_INTERVAL`
  (500 ms) to bound thermal/electrical shock.
- A bad sensor read holds the last PWM output instead of feeding a `-999`
  into the math.

## Bang-bang hold + Adaptive Hysteresis Tuning

Bang-bang hold (`hold_bangbang`; PID is the default) uses a deadband
**centered on the setpoint**: for COOL it turns full ON at `target + band/2`
and OFF at `target - band/2` (HEAT mirrored). Centering makes the setpoint
the *average* of the oscillation rather than its floor, and the margin on
the OFF edge stops filtered sensor noise from chattering the turn-off.

When bang-bang is in use, its band self-tunes. Every hold cycle, the
controller tracks the peak (COOL) or trough (HEAT)
temperature reached during the full-power ON phase, and on the ON→OFF
transition compares how far the plant overshot the trigger point
(`target ± band/2`) before reversing:

- Overshoot **> 0.3C** (`ADAPT_OVERSHOOT_HIGH`) → the band was too tight
  for this plant's actual thermal lag → widen it by 0.1C (`ADAPT_STEP`),
  capped at 3.0C.
- Overshoot **< 0.05C** (`ADAPT_OVERSHOOT_LOW`) → there's headroom for
  tighter control → narrow it by 0.1C, capped at 0.3C.
- In between (the dead zone) → leave it alone.

This is real iterative learning control — not a trained model, no
training data required, fully explainable from the printed
`Adaptive: hysteresis band X.XC -> Y.YC (overshoot Z.ZC)` serial line each
time it adjusts. `adapt_off` freezes the band at its current value;
`adapt_reset` puts it back to the 1.0C default. Like everything else here,
adjustments are RAM-only until `save`.

## CAN (protocol v2)

Each unit uses three IDs, and every ID has exactly one transmitter:
requests to `cfg.canId` (`0x6A1`), ACK from the board on `cfg.canId +
0x10` (`0x6B1`), and PROCESSED replies, the `TARGET_REACHED` event and
the optional heartbeat on `cfg.canId + 0x20` (`0x6C1`). The second unit is
`0x6A2` / `0x6B2` / `0x6C2`. Unit IDs are limited to `0x6A1`-`0x6A4`.

- **Target reached event:** once a run's Peltier temperature has been
  within the reached band (default 2.0 C) for 2 s, the board sends one
  `TARGET_REACHED` frame. The host can wait for it instead of polling.
  The result is also latched in `CMD_READ_STATUS`.
- **Robust receive:** the CAN interrupt keeps only frames addressed to
  this unit and queues 16 of them. Other devices' traffic can no longer
  overwrite a pending request. Replies are queued too, so no `delay()` in
  the CAN path stalls the control loop.
- **Retry-safe:** a repeated cool/heat with the same target doesn't
  restart the ramp.
- **Version / status:** `CMD_READ_VERSION` (firmware 2.2.0, protocol 2) and
  a one-frame `CMD_READ_STATUS`.
- **Discovery:** fixed ID `0x6A0` accepts only `CMD_SET_CAN_ID` /
  `CMD_SET_POLARITY` and answers on `0x6B0` / `0x6C0`.

Not compatible with protocol v1 hosts. Update `beluga_machine/peltier/`
and `tools/gui/peltier_gui.py` together with the firmware. Full frame
layout, every command and examples: [COMMANDS.md](COMMANDS.md#can-protocol-v2-firmware-210).

All CAN settings are RAM-only. Send `save` over serial to persist; there
is no CAN command that writes flash (deliberate: flash writes stay an
explicit serial action).
