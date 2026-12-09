# Peltier controller firmware: versions

The repo root is the current production firmware. Older versions are kept in folders and tags.

| Version | Where | Tag | Notes |
|---|---|---|---|
| 2.3.0 (branch `feature/fan-cooldown`, not yet on main) | branch | - | 2.2.0 + fan cool-down: fans keep running after a run until the hot-side heat is gone, and restart if the idle plate warms from stored heat. Status flag 0x20. Build: `dist/firmware_NEW_board_2.3.0_fan_cooldown.uf2`. Flashed on both prod008 boards and hardware-tested 2026-12-09: plates 28-29 C after stop instead of 34 C, see `docs/test_observations_2026-12-09_beluga-prod008.md`. |
| **2.2.0 (production, Beluga)** | repo root | `v2.2.0` | CAN protocol v2, Beluga IDs 0x6A1-0x6A4 (ACK +0x10, response +0x20, discovery 0x6A0). 2.1.0 IDs 0x701-0x704 move to 0x6A1-0x6A4 automatically at boot. |
| 2.1.0 | history | - | Same protocol on IDs 0x701-0x70F. Use `tools/gui/peltier_gui.py` for these boards. |
| v2 baseline (2026-10-16) | history | `v2-baseline` | CAN reply fix, UART console, SWD debug env, CAN-capable GUI. |
| v3 (two fans) | `legacy/v3/` | `v3-two-fans` | v2 + board rev 3 with FAN1 GPIO16 / FAN2 GPIO17. Fans are now part of the root firmware (`src/fans.cpp`). |
| Old boards (old command set, PWM 255) | `snapshots/old_board_flashed_2026-12-04/` | - | What is flashed on the two old boards: Peltier NTC on A0 (100k), board NTC on A1 (10k). Replies on the request ID, not compatible with the v2 Python client. |
| Old-board snapshot as found | `snapshots/v2_dual_halfbridge_2026-11-18/` | - | Same old command set, Peltier NTC on A2. |
| v1 | `legacy/v1/` | `v1` | First version. |

## Ready-made builds (`dist/`)

| File | Board |
|---|---|
| `firmware_NEW_board_2.2.0_ids6Ax.uf2` | new boards, production (flashed on both, IDs 0x6A1 / 0x6A2) |
| `firmware_OLD_board_oldcmds_pwm255_A0-100k_A1-10k.uf2` | old boards (flashed on both) |
| other `firmware_*` | earlier test builds, kept for reference |

## Tools

- `tools/gui/peltier_gui2.py`: GUI for firmware 2.2.0 (Device ID dropdown: 0x6A1 Peltier 0, 0x6A2 Peltier 1).
- `tools/gui/peltier_gui.py`: GUI for firmware 2.1.0 (0x701...).
- `beluga_python/`: copy of the Beluga machine's Peltier client (`peltier_can.py`) with its changes listed in its README.
  The Beluga repo itself is not changed from here.
