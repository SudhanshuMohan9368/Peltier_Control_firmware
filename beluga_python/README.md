# Beluga Python client for this firmware (copy only)

Reference copy of the Peltier files from the Beluga machine code
(`CambrianBioworks/beluga_machine`, branch `prodv2.0` + local Peltier changes, 2026-12-07).
The Beluga repo itself is NOT changed or pushed from here: copy these files to the machine by hand.

| File | Status vs prodv2.0 | Copy to the Pi? |
|---|---|---|
| `peltier/peltier_can.py` | changed (see tags below) | yes: `~/beluga_backend/beluga_machine/peltier/peltier_can.py` |
| `peltier/peltier_command_list.py` | unchanged (prodv2.0) | no, reference only |
| `peltier/peltier_ll_routines.py` | unchanged (prodv2.0) | no, reference only |

Changes in `peltier_can.py`, each marked in the code:

- `[PELTIER-ROBUST-RX]` - restarts can_interface's RX thread if it died with
  `queue.Full` (pipette heartbeats filling an idle queue), so Peltier replies are received again.
- `[PELTIER-6AX-IDS]` - accepts firmware 2.2.0 IDs 0x6A1-0x6A4 and 2.1.0 IDs 0x701-0x70F.
  The ID blocks live in peltier_can.py, so peltier_command_list.py stays as in prodv2.0.
- `[PELTIER-WAIT-TEMP]` - `wait_for_temperature()` uses the board's real target and mode
  (READ_STATUS each poll) instead of a fixed 8 C and the object's own mode; a missed reply
  no longer raises. Same name/arguments/result.

Config on the machine (`beluga_machine_config/config.py`, edit the two lines only):

```python
PELTIER_0 = 0x6A1   # fw 2.2.0 boards; use 0x701 for boards still on 2.1.0
PELTIER_1 = 0x6A2   # fw 2.2.0 boards; use 0x702 for boards still on 2.1.0
```
