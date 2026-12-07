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
| `run <C>` | target temp, degC | Start a COOL run to `<C>` (ramp → hold) |
| `heat <C>` | target temp, degC | Start a HEAT run to `<C>` |
| `stop` | — | Disable bridge, return to `IDLE` |
| `temp <C>` | target temp, degC | Change target temp of the *current* run in place (resets PID integral + derivative state). No effect if `IDLE`. |
| `status` | — | Print `State=.. Mode=.. PWM=.. Target=..C P=..C B=..C` snapshot |

### Fan

| Command | Effect |
|---|---|
| `fan_on` | Force fan on, disables auto mode |
| `fan_off` | Force fan off, disables auto mode |
| `fan_auto` | Fan follows FSM state (on whenever not `IDLE`) — default |

### Device config (CAN ID / polarity)

| Command | Args | Effect |
|---|---|---|
| `can_id <id>` | decimal or `0x`-hex, `0x001`-`0x7FF` | Set CAN ID in RAM |
| `invert_on` | — | Swap COOL/HEAT H-bridge polarity (RAM only) |
| `invert_off` | — | Restore normal H-bridge polarity (RAM only) |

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
| `config` | Print CAN ID, polarity, hold mode, PID gains, hysteresis band, adaptive-tuning state |

Defaults on first boot / blank flash: CAN ID `0x701`, polarity NORMAL,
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

- `STATE` — one of `IDLE`, `RAMP`, `BANG`, `PID`, `AUTO` (`stateName()` in `types.h`)
- `MODE` — `COOL` or `HEAT` (`modeName()`)
- `PWM` — current H-bridge PWM, `0`-`250`
- `P` / `B` — Peltier / board temperature, 1 decimal place
- `T` — target temp, 1 decimal, or `--` while `IDLE`
- `Fan` — `ON`/`OFF`

Any GUI/logger consuming this stream should match on this exact shape —
it's also what `tools/gui/peltier_gui.py`'s `STATUS_RE` parses.

---

## CAN

500 kbps, standard 11-bit IDs, 8-byte frames, PIO-based (`obdevel/ACAN2040`
on `CAN_TX_PIN`/`CAN_RX_PIN`). Minimum 20ms gap enforced between
device-originated transmits (`CAN_TX_GAP`). See `can_bus.cpp`.

### Addressing

| ID | Meaning |
|---|---|
| `cfg.canId` (default `0x701`) | The unit's own operating ID — accepts every command below |
| `0x700` (`CAN_ID_BROADCAST`) | Fixed discovery ID, **always** listened to in addition to `cfg.canId`. Only `CMD_SET_CAN_ID` / `CMD_SET_POLARITY` are honored here — everything else addressed to `0x700` is silently ignored, so a discovery frame can't trigger a run on every unit sharing the bus |

Solves the chicken-and-egg problem of reconfiguring a deployed unit's CAN
ID without already knowing it: address `0x700`, set the ID, then talk to
the unit on its new ID from then on.

### Frame byte layout

| Byte | Field | Notes |
|---|---|---|
| 0 | `cmd` low byte | Command ID, little-endian |
| 1 | `cmd` high byte | |
| 2 | `msgType` | `0x00` REQUEST (host→device), `0x01` ACK, `0x02` PROCESSED, `0x03` HEARTBEAT (device→host only) |
| 3 | reserved / `CMD_SET_CAN_ID` new-ID low byte | `0x00` for every other command |
| 4 | reserved / `CMD_SET_CAN_ID` new-ID high byte | `0x00` for every other command |
| 5 | reserved | always `0x00` |
| 6 | reserved | always `0x00` |
| 7 | `param` | command-specific single byte |

Incoming frames are only processed if `dlc == 8` and `data[2] ==
MSG_REQUEST (0x00)` — anything else (including the device's own
ACK/PROCESSED/HEARTBEAT frames, if looped back) is ignored.

### Request/response flow

For every recognized-address, valid REQUEST frame (including unknown
`cmd` values), the device immediately replies **ACK** (`msgType=0x01`,
same `cmd`/`param` echoed), then after processing replies **PROCESSED**
(`msgType=0x02`) with a command-specific result `param`. An unrecognized
`cmd` still gets ACK, then PROCESSED with `param = 0xEE`.

The device can broadcast a **HEARTBEAT** every ~1000ms on its own
`cfg.canId` (`cmd=0x0000`, `msgType=0x03`, `param=0x00`), but this is **off by
default** (`CAN_HEARTBEAT_ENABLED = false` in `config.h`); the device then only
sends the ACK/PROCESSED replies to host requests.

### Commands

| Command | ID | Request payload | PROCESSED `param` | Effect |
|---|---|---|---|---|
| `CMD_COOL_SIDE` | `0x0201` | `data[7]` = target temp, degC (uint8) | echoes `param` | `startRun(param, COOL)` |
| `CMD_HOT_SIDE` | `0x0200` | `data[7]` = target temp, degC (uint8) | echoes `param` | `startRun(param, HEAT)` |
| `CMD_SET_TEMPERATURE` | `0x01FE` | `data[7]` = new target temp, degC (uint8) | echoes `param` | Retargets the current run in place (resets PID integral + derivative state); no FSM state change |
| `CMD_FAN_ON` | `0x01FD` | `data[7]` ignored | `0x01` | Fan on, manual mode |
| `CMD_FAN_OFF` | `0x01FC` | `data[7]` ignored | `0x00` | Fan off, manual mode |
| `CMD_PELTIER_OFF` | `0x01FB` | `data[7]` ignored | `0x00` | `stopRun()` — disable bridge, `IDLE` |
| `CMD_READ_TEMPERATURE` | `0x01FA` | `data[7]` ignored | Peltier temp, degC, rounded (uint8, `0`-`254`); `0xFF` if reading invalid (`< -50C` or NaN) | Read-only |
| `CMD_READ_BOARD_TEMP` | `0x01F9` | `data[7]` ignored | Board temp, degC, rounded (uint8, `0`-`254`); `0xFF` if invalid | Read-only |
| `CMD_SET_CAN_ID` | `0x01F8` | `data[3..4]` = new ID, little-endian, `0x001`-`0x7FF` | `0x01` success / `0xEE` out of range | Sets `cfg.canId` in RAM. **PROCESSED is sent on the OLD id first** (host is still listening there), then the ID is applied |
| `CMD_SET_POLARITY` | `0x01F7` | `data[7]` = `0` normal / nonzero inverted | echoes `param` | Sets `cfg.polarityInverted` in RAM |
| `CMD_SET_HEARTBEAT` | `0x01F5` | `data[7]` = `0` off / nonzero on | `0` off / `1` on | Turns the 1 Hz HEARTBEAT frame on/off at runtime (RAM only; power-on default is `CAN_HEARTBEAT_ENABLED = false`). Serial: `heartbeat_on` / `heartbeat_off`. **Not** honored on the `0x700` broadcast ID |
| `CMD_SET_HOLD_MODE` | `0x01F6` | `data[7]` = `0` bang-bang / nonzero PID | `0` bang-bang / `1` PID (the resulting mode) | Sets `cfg.useBangBangHold` in RAM. Mirrors serial `hold_bangbang`/`hold_pid` — only flips the flag; takes effect on the next `run`/`heat` (see the serial caveat). **Not** honored on the `0x700` broadcast ID |
| *(unrecognized)* | any other | — | `0xEE` | No-op |

All of the above are RAM-only, same as their serial equivalents — there
is currently no CAN command that persists to flash. Send `save` over
serial (or wire up a physical/serial connection briefly) to keep changes
across a reboot.

### Example: read Peltier temperature

Host → device on `cfg.canId` (e.g. `0x701`):

```
data = FA 01 00 00 00 00 00 00      # cmd=0x01FA, msgType=REQUEST, param unused
```

Device → host, immediately:

```
data = FA 01 01 00 00 00 00 00      # ACK, same cmd/param
```

Device → host, after reading the sensor:

```
data = FA 01 02 00 00 00 00 17      # PROCESSED, param=0x17=23 -> 23C
```

### Example: reassign CAN ID from the broadcast address

Host → device on `0x700` (unit's real ID unknown):

```
data = F8 01 00 02 07 00 00 00      # cmd=CMD_SET_CAN_ID, new ID = 0x0702 LE
```

Device replies ACK then PROCESSED **on 0x700** (the ID the host is still
listening on), *then* switches to `0x702` internally. All subsequent
frames must address `0x702`.
