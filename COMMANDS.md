# Command Reference — Serial + CAN

Full protocol reference for both transports the firmware accepts commands
on. Source of truth is the code — this file should be kept in sync with
`src/serial_cmd.cpp`, `src/can_bus.cpp`, and `include/config.h`.

Both transports write into the same runtime `cfg` struct / FSM `state` —
a change made over CAN is immediately visible to `status`/`config` over
serial, and vice versa. Nothing is written to flash by either transport
except the serial `save` command (deliberate — protects flash write
endurance during tuning/bring-up).

---

## Serial

115200 baud, 8N1, on **both** USB serial and UART0 (TX=GP0, RX=GP1) at the same time —
every command works on either and all output is mirrored to both (`console.h`).
The Debug Probe's UART header (probe RX→GP0, TX→GP1, GND) shows up as a COM port. Commands are ASCII, newline-terminated (`\n` or `\r`),
case-insensitive (the parser lowercases the whole line before matching —
so any `<C>`/`<val>` argument is parsed as a plain number regardless of
case). Max line length 64 chars. See `checkSerial()` in
`src/serial_cmd.cpp`.

### Run / stop

| Command | Args | Effect |
|---|---|---|
| `run <C>` | target temp, degC, `-10`-`100` | Start a COOL run to `<C>` (ramp → hold). Out-of-range targets are rejected |
| `heat <C>` | target temp, degC, `-10`-`100` | Start a HEAT run to `<C>` |
| `stop` | — | Disable bridge, return to `IDLE` |
| `temp <C>` | target temp, degC | Change the target of the *current* run in place (resets PID integral + derivative, new run id, clears "reached"). Rejected with a message if not running |
| `status` | — | Print `State=.. Mode=.. PWM=.. Target=..C P=..C B=..C Run=.. Reached=YES/NO InBand=YES/NO` |
| `reached_band <C>` | `0.1`-`10.0` | How close counts as "target reached" (default 2.0 C, RAM only). See *Target reached* under CAN |

When a run reaches its target the firmware prints
`TARGET REACHED run=<n> T=<C>C target=<C>C` (and sends the CAN event).

### Fan

| Command | Effect |
|---|---|
| `fan_on` | Force fan on, disables auto mode |
| `fan_off` | Force fan off, disables auto mode |
| `fan_auto` | Automatic fan (default): on during a run, then kept on after it (cool-down, fw 2.3.0+) |

**Cool-down (fw 2.3.0+, auto mode only).** After a run stops, the fans keep running until the
stored hot-side heat is gone, so it cannot flow back into the plate and push it above room
temperature. Room reference = plate temperature at run start, clamped 18-26 C. The fans turn off
when plate <= room + 1 C and board <= room + 4 C, or when board - plate <= 2.5 C (after at least
2 min), or after 30 min at most. While idle with the fans off, if the plate climbs above room + 2 C
while the board is more than 3 C hotter than the plate, the fans come back on (same rules).
Serial shows `Fan:ON(cool-down)`; CAN status flag `0x20`. A manual `fan_on` / `fan_off` overrides it.

### Device config (CAN ID / polarity)

| Command | Args | Effect |
|---|---|---|
| `can_id <id>` | decimal or `0x`-hex, `0x6A1`-`0x6A4` | Set CAN ID in RAM. Replies then go out on ID+0x10 / ID+0x20 |
| `invert_on` | — | Swap COOL/HEAT H-bridge polarity (RAM only). Only while `IDLE` |
| `invert_off` | — | Restore normal H-bridge polarity (RAM only). Only while `IDLE` |
| `version` | — | Print firmware version and CAN protocol version |

### CAN diagnostics

| Command | Effect |
|---|---|
| `can_stats` | Print RX/TX counts, RX-queue overflows, TX drops, bus-error count, and this unit's request / ACK / response IDs |
| `can_debug_on` / `can_debug_off` | Print every CAN frame for this unit as `RX ...` / `TX ...` lines (on by default) |
| `heartbeat_on` / `heartbeat_off` | 1 Hz CAN status heartbeat on/off (RAM only, default off) |

### PID / hold tuning

| Command | Args | Effect |
|---|---|---|
| `kp <val>` | float | Set proportional gain, RAM only |
| `ki <val>` | float | Set integral gain, RAM only |
| `kd <val>` | float | Set derivative gain, RAM only |
| `pid_default` | — | Reset Kp/Ki/Kd to compile-time defaults (`30` / `1.0` / `0`) and clear integrator/derivative state, RAM only |
| `band <val>` | float, `0.3`-`3.0` | Set bang-bang hysteresis band, degC (full band, applied as `±band/2` around target). Out-of-range values are rejected (no change) |
| `hold_bangbang` | — | Use ON/OFF hysteresis hold once ramp reaches target. **Note:** only takes effect on the *next* `run`/`heat` — see caveat below |
| `hold_pid` | — | Use PID hold, with `cfg.kp/ki/kd` (**default**). Same next-`run` caveat |
| `adapt_on` | — | Enable adaptive hysteresis-band self-tuning (default on) |
| `adapt_off` | — | Disable it — band stays fixed at its current value |
| `adapt_reset` | — | Reset hysteresis band back to the 1.0C default |
| `autotune cool <C>` | target temp, degC | Run relay-feedback PID autotune in COOL direction (see below) |
| `autotune heat <C>` | target temp, degC | Same, HEAT direction |

**Caveat:** `hold_bangbang`/`hold_pid` only flip the `cfg.useBangBangHold`
flag — they don't force an FSM transition. If sent while already holding
(`BANG_HOLD` or `PID_HOLD`), the switch is silently deferred until the
next `run`/`heat` re-enters `RAMPING` and reads the flag on the way back
to a hold state.

### Persistence

| Command | Effect |
|---|---|
| `save` | Persist current in-RAM config (CAN ID, polarity, gains, band, hold mode, adaptive flag) to flash |
| `config` | Print CAN ID, polarity, hold mode, PWM cap, heartbeat, reached band, PID gains, hysteresis band, adaptive-tuning state |

Defaults on first boot / blank flash: CAN ID `0x6A1`, polarity NORMAL,
hold **PID**, Kp=30 Ki=1.0 Kd=0, hysteresis band 1.0C, adaptive tuning
ON. (`CONFIG_MAGIC` in `config.h` gates this — bumping it forces clean
defaults instead of reading a stale/undersized struct off old flash. Last
bumped `0xC0FFEE03` → `0xC0FFEE04` to wipe persisted bad autotune gains
and adopt the PID-default / 30-1-0 change; re-`save` after flashing to keep
a deliberate CAN ID / polarity.)

### Autotune (relay-feedback / Astrom-Hagglund)

`autotune cool <C>` / `autotune heat <C>` puts the controller into a
dedicated `AUTOTUNE` FSM state: drives a 0/full-PWM relay around the
target (`AUTOTUNE_NOISE_BAND` = 0.5 C switching deadband, which must stay
above the filtered sensor noise floor), discards the first (transient)
oscillation cycle, averages the next `AUTOTUNE_MIN_CYCLES` (6) settled
cycles' period + amplitude, derives `Kp`/`Ki`/`Kd` via Ziegler-Nichols
closed-loop tuning, applies an empirical thermal-system boost (`Kp x8`,
`Ki x4`), and writes the result to `cfg.kp/ki/kd` — printed as
`New PID gains -> Kp=.. Ki=.. Kd=..`.

Rejections (nothing applied, `cfg.kp/ki/kd` left untouched):

- **8-minute timeout** if oscillation never settles.
- Any measured cycle shorter than `AUTOTUNE_MIN_PERIOD_S` (5 s) — treated
  as relay chatter on noise, not a thermal limit cycle; the run discards
  its samples and restarts. `finalizeAutotune()` also rejects the whole
  run if the *averaged* period is that short.
- Measured amplitude below `AUTOTUNE_MIN_AMPLITUDE` (0.3 C) — stuck sensor
  / bridge not driving current.
- Post-boost `Kp > AUTOTUNE_MAX_KP` (1000) or `Ki > AUTOTUNE_MAX_KI` (200)
  — physical-plausibility backstop against a garbage measurement.

Returns to `IDLE` when done. Nothing persisted — `save` to keep after
reboot. Autotune computes gains for **PID hold**, which is the default, so
the result is live on the next `run`/`heat` (unless you have switched to
`hold_bangbang`). If a bad tune slips through, `pid_default` restores the
compile-time gains.

### Unrecognized command

Prints the command summary (same shape as the tables above, condensed).

---

## Status line (not a command — auto-printed)

Once per second, unconditionally, regardless of connection state:

```
[STATE|MODE] PWM:<n> P:<peltier_C>C B:<board_C>C T:<target_C|-->C Fan:<ON|OFF>
```

- `STATE` — one of `IDLE`, `RAMP`, `BANG`, `PID`, `AUTO`, `MAN` (`stateName()` in `types.h`)
- `MODE` — `COOL` or `HEAT` (`modeName()`)
- `PWM` — current H-bridge PWM, `0`-`250`
- `P` / `B` — Peltier / board temperature, 1 decimal place
- `T` — target temp, 1 decimal, or `--` while `IDLE`
- `Fan` — `ON`/`OFF`

Any GUI/logger consuming this stream should match on this exact shape —
it's also what `tools/gui/peltier_gui.py`'s `STATUS_RE` parses.

---

## CAN (protocol v2, firmware 2.2.0+, Beluga IDs 0x6Ax)

500 kbps, standard 11-bit IDs, 8-byte frames, PIO-based (`obdevel/ACAN2040`
on `CAN_TX_PIN`/`CAN_RX_PIN`). Source of truth: `include/can_protocol.h`
and `src/can_bus.cpp`.

### Addressing: three IDs per unit

Every ID has exactly **one** transmitter, so the host and the board can
never collide on the same ID (protocol v1 used one ID for both directions).

| ID | Unit 0 | Unit 1 | Direction | Carries |
|---|---|---|---|---|
| `cfg.canId` | `0x6A1` | `0x6A2` | host → board | REQUEST frames |
| `cfg.canId + 0x10` | `0x6B1` | `0x6B2` | board → host | ACK |
| `cfg.canId + 0x20` | `0x6C1` | `0x6C2` | board → host | PROCESSED, EVENT (`TARGET_REACHED`), HEARTBEAT |
| `0x6A0` | | | host → board | Discovery: only `CMD_SET_CAN_ID` / `CMD_SET_POLARITY`; answered on `0x6B0` / `0x6C0` |

- Unit IDs are limited to **`0x6A1`-`0x6A4`** (4 units). `0x6B0`-`0x6C4`
  are reply IDs and are rejected as unit IDs (`can_id` over serial,
  `CMD_SET_CAN_ID`, and at boot: a saved ID outside the range falls back
  to `0x6A1` in RAM).
- **Moved in 2.2.0.** Firmware 2.1.0 used `0x701`-`0x70F` / `0x711` / `0x721`
  (discovery `0x700`). The frame format is unchanged. At boot a saved 2.1.0
  ID is mapped across in RAM (`0x701` -> `0x6A1`, `0x702` -> `0x6A2`, up to
  `0x704`); type `save` to keep it. The range stops at `0x6A4` to stay clear
  of the miscellaneous board (`0x6A5` / `0x6B5`) and the heater (`0x6A7`).
- The discovery ID solves the chicken-and-egg problem of reconfiguring a
  unit without knowing its ID. Everything else sent to `0x6A0` is ignored,
  so a discovery frame can't start a run on every unit. Use it with **one
  board on the bus**: every board would answer on `0x6B0`/`0x6C0` at once.

**Incompatible with protocol v1.** A v1 host listens for replies on the
request ID and times out against this firmware. Update the firmware and
the host (`beluga_machine/peltier/`, `tools/gui/peltier_gui.py`)
together. `CMD_READ_VERSION` lets the host check at startup.

### Frame byte layout

| Byte | Field | Notes |
|---|---|---|
| 0 | `cmd` low byte | Command ID, little-endian |
| 1 | `cmd` high byte | |
| 2 | `msgType` | `0x00` REQUEST, `0x01` ACK, `0x02` PROCESSED, `0x03` HEARTBEAT, `0x04` EVENT |
| 3-6 | command-specific | `0x00` when unused. **`runId` is always byte 5** |
| 7 | `param` | request parameter / reply result |

Result codes in byte 7: `0xEE` = rejected (unknown command, value out of
range, or wrong state), `0xFF` = invalid temperature reading / no target.

### Receive / transmit path

- The CAN interrupt keeps only standard, 8-byte frames addressed to
  `cfg.canId` or `0x6A0` and queues them (16 deep). can2040 has no
  hardware filter, so before this every other frame on the bus (motors,
  pipettes) could overwrite a pending request.
- Replies go into a 16-deep TX queue that feeds can2040's own 4-frame
  queue. Nothing blocks the control loop (the old 20 ms TX gap and 2 ms
  ACK→PROCESSED delay are gone).
- Counters: serial `can_stats` (rx, tx, RX overflow, TX drop, bus errors).
  `can_debug_off` stops the per-frame `RX`/`TX` console lines.

### Request/response flow

For every valid REQUEST the board immediately sends an **ACK** on
`ID+0x10` (same `cmd`, `param` echoed), then a **PROCESSED** on `ID+0x20`
with the result. Unknown `cmd` values still get ACK, then PROCESSED with
`param = 0xEE`.

**Retry-safe run commands:** `CMD_COOL_SIDE` / `CMD_HOT_SIDE` with the same
mode and target as the run already in progress do **not** restart the
ramp; they are answered with the current `runId`. The same applies to
`CMD_SET_TEMPERATURE` with the current target. So a host retrying after a
lost PROCESSED does no harm.

### Commands

| Command | ID | Request payload | PROCESSED reply | Effect |
|---|---|---|---|---|
| `CMD_COOL_SIDE` | `0x0201` | `[7]` = target degC, `0`-`100` | `[7]` echo, `[5]` = runId; `0xEE` if > 100 | `startRun(target, COOL)`; new runId |
| `CMD_HOT_SIDE` | `0x0200` | `[7]` = target degC, `0`-`100` | `[7]` echo, `[5]` = runId; `0xEE` if > 100 | `startRun(target, HEAT)`; new runId |
| `CMD_SET_TEMPERATURE` | `0x01FE` | `[7]` = new target degC | `[7]` echo, `[5]` = runId; `0xEE` if not running or > 100 | Retargets the run in place (resets PID integral + derivative); new runId, reached latch cleared |
| `CMD_FAN_ON` | `0x01FD` | — | `0x01` | Fan on, manual mode |
| `CMD_FAN_OFF` | `0x01FC` | — | `0x00` | Fan off, manual mode |
| `CMD_PELTIER_OFF` | `0x01FB` | — | `0x00` | `stopRun()`: bridge off, `IDLE` |
| `CMD_READ_TEMPERATURE` | `0x01FA` | — | `[7]` = Peltier degC, rounded, `0`-`254` (`0xFF` invalid) | Read-only |
| `CMD_READ_BOARD_TEMP` | `0x01F9` | — | `[7]` = board degC (`0xFF` invalid) | Read-only |
| `CMD_SET_CAN_ID` | `0x01F8` | `[3..4]` = new ID LE, `0x6A1`-`0x6A4` | `0x01` / `0xEE` | Sets `cfg.canId` in RAM. PROCESSED goes out on the **old** reply IDs, then the new ID applies. Also on `0x6A0` |
| `CMD_SET_POLARITY` | `0x01F7` | `[7]` = `0` normal / nonzero inverted | echo; `0xEE` unless `IDLE` | Sets `cfg.polarityInverted` in RAM. Also on `0x6A0` |
| `CMD_SET_HOLD_MODE` | `0x01F6` | `[7]` = `0` bang-bang / nonzero PID | resulting mode `0`/`1` | Sets `cfg.useBangBangHold`; takes effect on the next run (see serial caveat) |
| `CMD_SET_HEARTBEAT` | `0x01F5` | `[7]` = `0` off / nonzero on | `0`/`1` | 1 Hz HEARTBEAT (status block) on/off, RAM only, default off |
| `CMD_READ_VERSION` | `0x01F4` | — | `[3]` major, `[4]` minor, `[5]` patch, `[7]` = protocol (`2`) | Read-only |
| `CMD_READ_STATUS` | `0x01F3` | — | status block (below) | Read-only |
| `CMD_SET_REACHED_BAND` | `0x01F2` | `[7]` = band in 0.1 degC, `1`-`100` | echo; `0xEE` if out of range | How close counts as "reached" (default 2.0 C), RAM only |
| *(unrecognized)* | any other | — | `0xEE` | No-op |

All of these are RAM-only, like their serial equivalents. There is no CAN
command that writes flash; send `save` over serial to keep changes.

### Status block (`CMD_READ_STATUS` reply and HEARTBEAT payload)

| Byte | Meaning |
|---|---|
| 3 | FSM state: `0` IDLE, `1` RAMPING, `2` PID_HOLD, `3` BANG_HOLD, `4` AUTOTUNE, `5` MANUAL |
| 4 | flags: `0x01` reached (latched for this run), `0x02` in band now, `0x04` HEAT mode, `0x08` fan on, `0x10` fan manual, `0x20` fan cool-down after a run (fw 2.3.0+) |
| 5 | runId |
| 6 | target degC (`0xFF` while not running) |
| 7 | Peltier temperature degC (`0xFF` invalid) |

The HEARTBEAT frame (`cmd = 0x0000`, `msgType = 0x03`) carries the same
block once a second when enabled.

### Target reached event

The host doesn't have to poll the temperature to know when a run arrives.
The board tells it.

- **Rule:** the run counts as reached once the filtered Peltier temperature
  has stayed inside the band for **2 s** without a break:
  COOL `temp <= target + band`, HEAT `temp >= target - band`. The band
  defaults to **2.0 C** (`reached_band <C>` / `CMD_SET_REACHED_BAND`).
  A COOL run that starts already below its target counts as reached
  straight away. Same rule as the old host-side `wait_for_temperature`.
- **Once per run:** the board sends one EVENT frame on `ID+0x20`:

  | Byte | Meaning |
  |---|---|
  | 0-1 | `0x0300` (`EVT_TARGET_REACHED`) |
  | 2 | `0x04` EVENT |
  | 3 | target degC |
  | 4 | status flags |
  | 5 | runId |
  | 7 | Peltier temperature degC |

- **Latched:** status flag `0x01` stays set for the rest of the run, even
  if the temperature later leaves the band. A host that missed the event
  sees it in `CMD_READ_STATUS`.
- **runId** (byte 5 everywhere) changes on every new run, retarget,
  manual drive and autotune, and wraps 255 → 1. `0` means nothing has been
  started since boot. The host keeps the runId from the PROCESSED reply of
  its own cool/heat/set_temperature and accepts only a matching event, so
  a stale event from an earlier target can't end its wait. A runId of 0
  or a state of IDLE while waiting means the board rebooted or was stopped.

Recommended host wait (what `PeltierClient.wait_until_reached()` does):
wait for the event, and as a safety net read `CMD_READ_STATUS` once at
the start and every ~10 s.

### Example: cool to 4 C and wait

```
host  0x6A1  01 02 00 00 00 00 00 04    COOL_SIDE, target 4
board 0x6B1  01 02 01 00 00 00 00 04    ACK
board 0x6C1  01 02 02 00 00 07 00 04    PROCESSED, runId 7
          ... silence while it cools ...
board 0x6C1  00 03 04 04 01 07 00 06    EVENT TARGET_REACHED: target 4, reached, run 7, temp 6 C
```

### Example: read Peltier temperature

```
host  0x6A1  FA 01 00 00 00 00 00 00    READ_TEMPERATURE
board 0x6B1  FA 01 01 00 00 00 00 00    ACK
board 0x6C1  FA 01 02 00 00 00 00 17    PROCESSED, 0x17 = 23 C
```

### Example: reassign CAN ID from the discovery address

One board on the bus. Host → `0x6A0`:

```
host  0x6A0  F8 01 00 A2 06 00 00 00    SET_CAN_ID, new ID 0x06A2 LE
board 0x6B0  F8 01 01 A2 06 00 00 00    ACK on the discovery ACK ID
board 0x6C0  F8 01 02 00 00 00 00 01    PROCESSED 0x01, then the board switches to 0x6A2
```

From then on, send requests to `0x6A2` and listen on `0x6B2` / `0x6C2`.
`save` over serial keeps the ID after a reboot.
