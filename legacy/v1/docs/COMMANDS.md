# Peltier Controller v1 — Command Reference

Board: RP2040 · Serial baud: **115200** · CAN: **500 kbps standard frame**  
Default CAN ID: **0x700** (changeable to 0x701, saved to flash)

---

## Serial Commands (USB)

Connect via USB, open any serial monitor at 115200 baud. Commands are plain text, terminated with `\n`.

| Command | Example | What it does |
|---------|---------|-------------|
| `run <temp>` | `run 4.0` | Target temperature in °C. Auto-selects COOL if current > target, HEAT otherwise. Starts PWM ramp. |
| `stop` | `stop` | Disable bridge immediately → IDLE. |
| `status` | `status` | Print temperatures, PWM, state, mode, fault reason. |
| `kp <N>` | `kp 10.5` | Set Kp live. |
| `ki <N>` | `ki 0.8` | Set Ki live. |
| `kd <N>` | `kd 2.0` | Set Kd live. |
| `autotune` | `autotune` | Start relay-feedback PID autotune. Must be in PID_HOLD first (`run <temp>`). |
| `autotune_cancel` | | Abort autotune. |
| `save_pid` | | Write Kp/Ki/Kd + CAN ID to flash. |
| `clear_flash` | | Wipe flash → restore firmware defaults. |
| `canid <id>` | `canid 701` | Change CAN ID to 700 or 701. Saves immediately. |
| `fan_on` / `fan_off` / `fan_auto` | | Manual fan control or follow FSM state. |
| `fault_clear` | | Clear FAULT → IDLE. Fix overtemp cause first. |
| `ntc_raw` | | Print raw ADC, computed resistance, and °C for all 3 NTC channels. |
| `polarity` | | Show `POLARITY_INVERTED` flag. Change in `config.h` + reflash to swap bridge direction. |
| `help` | | Print command list. |

**Auto status line** (printed every 1 s while running):
```
PWM:185,PELTIER:6.3,BOARD:31.2,AMBIENT:24.1,TARGET:4.0,STATE:PID
```

---

## CAN Bus — Complete Protocol Reference

### Physical Layer

| Parameter | Value |
|-----------|-------|
| Bit rate | 500 kbps |
| Frame type | Standard (11-bit ID) |
| Transceiver | MCP2562E on GPIO 2 (TX) / 3 (RX) |
| Termination | 120 Ω at each end of the bus |
| CAN ID board A | 0x700 (default) |
| CAN ID board B | 0x701 |

---

### Frame Layout — 8 bytes, all fields little-endian

```
Byte  Field           Type     Notes
────  ──────────────  ───────  ────────────────────────────────────────────
0     cmd_lo          uint8    Low byte of command code
1     cmd_hi          uint8    High byte of command code
2     msg_type        uint8    0x00=COMMAND  0x01=ACK  0x02=PROCESSED
                               0x03=HEARTBEAT  0x04=STATUS
3     temp_lo         uint8    Low byte of (peltier_temp × 10) as int16
4     temp_hi         uint8    High byte of (peltier_temp × 10) as int16
5     pwm             uint8    Current PWM duty 0–230
6     fsm_state       uint8    0=IDLE  1=RAMPING  2=PID_HOLD  3=FAULT
7     param           uint8    Command-specific value (see each command)
```

**Direction rule:**
- Host → Board: set `msg_type = 0x00` (COMMAND). Bytes 3–6 are ignored by firmware; fill with `0x00`.
- Board → Host: `msg_type` tells you what kind of reply it is. Bytes 3–6 always carry live board state.

---

### Encoding a Command Frame

To build 8 bytes for any command:

```
[cmd & 0xFF] [(cmd >> 8) & 0xFF] [0x00] [0x00] [0x00] [0x00] [0x00] [param]
     B0              B1            B2     B3     B4     B5     B6      B7
```

**cansend syntax** (Linux SocketCAN):
```
cansend can0 <ID>#<B0><B1><B2><B3><B4><B5><B6><B7>
```

---

### Command: CMD_SET_TARGET — `0x0100`

Set the target temperature. The board stores the value and resets the PID integrator.  
`param` = target °C encoded as **signed int8** → range −128 °C to +127 °C.

| Target | param (hex) | Calculation |
|--------|-------------|-------------|
| +4 °C  | `0x04`      | 4 |
| +37 °C | `0x25`      | 37 |
| −4 °C  | `0xFC`      | (int8_t)−4 → 256−4 = 252 = 0xFC |
| −10 °C | `0xF6`      | (int8_t)−10 → 256−10 = 246 = 0xF6 |
| 0 °C   | `0x00`      | 0 |

**Examples:**

```bash
# Set target to +4 °C on board 0x700
cansend can0 700#0001000000000004

# Set target to −4 °C
cansend can0 700#00010000000000FC

# Set target to 37 °C
cansend can0 700#0001000000000025

# Same command to board 0x701
cansend can0 701#0001000000000004
```

> This command only sets the temperature. Send `CMD_SET_MODE` next to actually start the board.

---

### Command: CMD_SET_MODE — `0x0101`

Start cooling, start heating, or stop.

| param | Meaning |
|-------|---------|
| `0x00` | STOP — disable bridge → IDLE |
| `0x01` | COOL — start PWM ramp in cooling direction |
| `0x02` | HEAT — start PWM ramp in heating direction |

```bash
# Start cooling (toward target already set with CMD_SET_TARGET)
cansend can0 700#0101000000000001

# Start heating
cansend can0 700#0101000000000002

# Stop
cansend can0 700#0101000000000000
```

**Full startup sequence (host side):**
```bash
# Step 1 — set target temperature (4 °C)
cansend can0 700#0001000000000004

# Step 2 — start cooling
cansend can0 700#0101000000000001

# Board replies: ACK → PROCESSED → enters RAMPING → enters PID_HOLD
```

---

### Command: CMD_FAN — `0x0102`

| param | Meaning |
|-------|---------|
| `0x00` | OFF — force fan off |
| `0x01` | ON — force fan on |
| `0x02` | AUTO — fan follows FSM (on during RAMPING/PID_HOLD) |

```bash
cansend can0 700#0102000000000001   # fan ON
cansend can0 700#0102000000000000   # fan OFF
cansend can0 700#0102000000000002   # fan AUTO
```

---

### Command: CMD_READ_STATE — `0x0215`

Request a STATUS frame. Board replies immediately with live temperatures, PWM, and FSM state.

```bash
cansend can0 700#1502000000000000
```

---

### Command: CMD_SET_CANID — `0x0104`

Change the board's CAN ID. ACK and PROCESSED are sent on the **old** ID before switching.  
Saves to flash — persists across power cycles.

| param | New CAN ID |
|-------|-----------|
| `0x00` | 0x700 |
| `0x01` | 0x701 |

```bash
# Change board from 0x700 → 0x701
cansend can0 700#0104000000000001

# Board responds on 0x700:  ACK → PROCESSED
# Board then switches — all future frames use ID 0x701
```

---

### Command: CMD_AUTOTUNE_START — `0x01F4`

Start relay-feedback PID autotune. Board must already be in PID_HOLD state  
(`CMD_SET_TARGET` + `CMD_SET_MODE` first). Takes ~10 minutes.

```bash
# First bring board to PID_HOLD at your target temperature, then:
cansend can0 700#F401000000000000
```

---

### Command: CMD_AUTOTUNE_STATUS — `0x01F3`

Query autotune progress. Board replies with `param` = number of completed oscillation cycles.  
`param = 0xFF` means autotune is not running.

```bash
cansend can0 700#F301000000000000
# Reply param: 0x00 = 0 cycles done, 0x03 = 3 cycles done, 0xFF = not running
```

---

### Decoding a Response Frame

Every frame the board sends back has the same 8-byte layout. Here is how to read each field:

```
Raw bytes (hex):   15  02  04  2A  00  B9  02  02
                   ──  ──  ──  ─────────  ──  ──  ──
Byte 0–1 (cmd):    0x0215         → CMD_READ_STATE
Byte 2 (msgType):  0x04           → MSG_STATUS
Byte 3–4 (temp):   0x002A = 42   → 42 ÷ 10 = 4.2 °C
Byte 5 (PWM):      0xB9 = 185    → PWM = 185
Byte 6 (state):    0x02           → FSM_PID_HOLD
Byte 7 (param):    0x02           → echoes fsmState
```

**Decoding temperature** (int16, little-endian, signed):
```
temp_raw = data[3] | (data[4] << 8)   ← treat as int16 (signed)
temp_°C  = temp_raw / 10.0

Example positive:  data[3]=0x9B, data[4]=0x00 → 0x009B = 155 → 15.5 °C
Example negative:  data[3]=0xD8, data[4]=0xFF → 0xFFD8 = −40 → −4.0 °C
```

**FSM state values in byte 6:**

| Value | State | Meaning |
|-------|-------|---------|
| 0x00 | IDLE | Bridge off, not running |
| 0x01 | RAMPING | PWM stepping up (soft-start) |
| 0x02 | PID_HOLD | PID loop running, at or near target |
| 0x03 | FAULT | Overtemp — bridge off, needs `fault_clear` |

---

### Response Sequence for Every Command

```
Host  ──[COMMAND]──────────────────────────────────►  Board
Board ──[ACK      | same cmd, msgType=0x01]─────────►  Host   (immediate)
Board ──[PROCESSED| same cmd, msgType=0x02]─────────►  Host   (after action done)
```

For `CMD_READ_STATE`, the reply is a STATUS frame instead of PROCESSED:
```
Host  ──[CMD_READ_STATE]──────────────────────────►  Board
Board ──[STATUS | cmd=0x0215, msgType=0x04]────────►  Host
```

For `CMD_SET_CANID`, responses go on the **old** ID:
```
Host  ──[CMD_SET_CANID param=0x01]── to 0x700 ────►  Board
Board ──[ACK]         ── on 0x700 ────────────────►  Host
Board ──[PROCESSED]   ── on 0x700 ────────────────►  Host
Board now listens on 0x701 only
```

---

### Heartbeat (automatic — no request needed)

The board sends a HEARTBEAT every 1 second automatically:

```
Frame:  00 00 03 <temp_lo> <temp_hi> <pwm> <state> <state>
CAN ID: board's own ID (0x700 or 0x701)
```

```
Raw example while cooling at 6.3 °C, PWM=185, PID_HOLD:
  00  00  03  3F  00  B9  02  02
  ──  ──  ──  ─────────  ──  ──  ──
  cmd=0x0000  MSG_HEARTBEAT
  temp: 0x003F = 63 → 6.3 °C
  pwm:  185
  state: 2 (PID_HOLD)
  param: 2 (echoes state)
```

**Bus-loss safety:** if 5 consecutive heartbeat transmissions fail to get a CAN ACK  
(cable pulled, host powered off, bus broken), the board automatically goes IDLE  
and disables the bridge. Reconnecting the bus restores normal operation.

---

### candump Examples

Monitor all traffic on the bus:
```bash
candump can0
```

Typical output during operation:
```
  can0  700   [8]  00 00 03 3F 00 B9 02 02   # heartbeat — 6.3°C, PID, PWM=185
  can0  700   [8]  00 01 01 3F 00 B9 02 04   # ACK for CMD_SET_TARGET
  can0  700   [8]  00 01 02 3F 00 B9 02 04   # PROCESSED for CMD_SET_TARGET
  can0  700   [8]  15 02 04 2A 00 B9 02 02   # STATUS reply — 4.2°C, PID
```

Filter only frames from board 0x700:
```bash
candump can0,700:7FF
```

---

### Python Encode / Decode

```python
import struct
import can   # pip install python-can

# ── Constants ───────────────────────────────────────────────────────────────
CMD_SET_TARGET     = 0x0100
CMD_SET_MODE       = 0x0101
CMD_FAN            = 0x0102
CMD_SET_CANID      = 0x0104
CMD_READ_STATE     = 0x0215
CMD_AUTOTUNE_START = 0x01F4
CMD_AUTOTUNE_STATUS= 0x01F3

MSG_COMMAND   = 0x00
MSG_ACK       = 0x01
MSG_PROCESSED = 0x02
MSG_HEARTBEAT = 0x03
MSG_STATUS    = 0x04

FSM = {0: "IDLE", 1: "RAMPING", 2: "PID_HOLD", 3: "FAULT"}

# ── Encode a command frame ───────────────────────────────────────────────────
def encode_cmd(cmd: int, param: int) -> bytes:
    """
    Build 8-byte COMMAND frame.
    param must already be an int 0–255 (cast negative temps yourself).
    """
    return struct.pack('<HBhBBB',
                       cmd,      # bytes 0-1: command LE
                       MSG_COMMAND,  # byte 2
                       0,        # bytes 3-4: temp (don't-care for commands)
                       0,        # byte 5: PWM (don't-care)
                       0,        # byte 6: state (don't-care)
                       param)    # byte 7: param

# ── Decode a response frame ──────────────────────────────────────────────────
def decode_frame(data: bytes) -> dict:
    """Parse an 8-byte frame from the board."""
    cmd, msg_type, temp_raw, pwm, state, param = struct.unpack('<HBhBBB', data)
    return {
        'cmd':       hex(cmd),
        'msg_type':  msg_type,
        'temp_c':    temp_raw / 10.0,   # signed int16 → °C
        'pwm':       pwm,
        'state':     FSM.get(state, str(state)),
        'param':     param,
    }

# ── Examples ────────────────────────────────────────────────────────────────
bus = can.Bus(channel='can0', bustype='socketcan', bitrate=500000)
BOARD_ID = 0x700

def send(cmd, param):
    frame = encode_cmd(cmd, param)
    msg = can.Message(arbitration_id=BOARD_ID, data=frame, is_extended_id=False)
    bus.send(msg)

# Set target to 4 °C and start cooling
send(CMD_SET_TARGET, 4)          # positive temp: param = 4
send(CMD_SET_MODE, 1)            # 1 = COOL

# Set target to −4 °C
send(CMD_SET_TARGET, (-4) & 0xFF)   # negative: (-4 & 0xFF) = 0xFC = 252

# Request status
send(CMD_READ_STATE, 0)

# Read one response
reply = bus.recv(timeout=1.0)
if reply:
    print(decode_frame(bytes(reply.data)))
    # {'cmd': '0x215', 'msg_type': 4, 'temp_c': 4.2, 'pwm': 185, 'state': 'PID_HOLD', 'param': 2}
```

---

### Quick Reference — All cansend Commands

Replace `700` with `701` for the second board.

```bash
# ── Temperature & mode ──────────────────────────────────────────────────────
cansend can0 700#0001000000000004   # Set target  +4 °C
cansend can0 700#0001000000000019   # Set target +25 °C
cansend can0 700#0001000000000025   # Set target +37 °C
cansend can0 700#00010000000000FC   # Set target  -4 °C  (0xFC = int8(-4))
cansend can0 700#00010000000000F6   # Set target -10 °C  (0xF6 = int8(-10))

cansend can0 700#0101000000000001   # Start COOL
cansend can0 700#0101000000000002   # Start HEAT
cansend can0 700#0101000000000000   # Stop

# ── Fan ─────────────────────────────────────────────────────────────────────
cansend can0 700#0102000000000001   # Fan ON
cansend can0 700#0102000000000000   # Fan OFF
cansend can0 700#0102000000000002   # Fan AUTO

# ── Status & diagnostics ────────────────────────────────────────────────────
cansend can0 700#1502000000000000   # Request STATUS frame
cansend can0 700#F301000000000000   # Query autotune cycle count

# ── Autotune ────────────────────────────────────────────────────────────────
cansend can0 700#F401000000000000   # Start autotune (must be in PID_HOLD first)

# ── CAN ID change ───────────────────────────────────────────────────────────
cansend can0 700#0104000000000001   # Change board ID to 0x701
cansend can0 701#0104000000000000   # Change board ID back to 0x700
```

---

## FSM State Reference

```
         run / CMD_SET_MODE(COOL|HEAT)
IDLE ──────────────────────────────► RAMPING ──ramp done──► PID_HOLD
 ▲                                                               │
 └───────────── stop / CMD_SET_MODE(STOP) ◄─────────────────────┘

Any state ──overtemp──► FAULT ──fault_clear──► IDLE
```

| State | Bridge | Fan (AUTO) | PID |
|-------|--------|-----------|-----|
| IDLE | Off | Off | Off |
| RAMPING | On — PWM steps 40→220 over 5 s | On | Off |
| PID_HOLD | On — PID controlled | On | Running every 500 ms |
| FAULT | Off | Off | Off |

**Fault thresholds:** Peltier > 85 °C · Board PCB > 70 °C  
**Watchdog:** board hard-resets if `loop()` stalls > 8 s
