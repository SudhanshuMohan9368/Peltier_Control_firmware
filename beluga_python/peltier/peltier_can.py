import logging
import queue
import struct
import threading
import time

from peltier.peltier_command_list import *

from beluga_machine_config.config import CanNodeID, peltier_label

# ==================================================================
# [PELTIER-6AX-IDS] BEGIN  (2026-12-07, Peltier-only change)
# Unit-ID blocks this client accepts. Kept HERE so peltier_command_list.py
# stays exactly as in prodv2.0 (its PELTIER_UNIT_ID_MIN/MAX / 0x700 still
# describe the 2.1.0 block and are not used for validation any more).
# The frame format is the same for both firmware versions; which board
# generation the machine talks to is decided only by CanNodeID.PELTIER_0/1
# in beluga_machine_config/config.py.
# ==================================================================
_PELTIER_ID_BLOCKS = (
    ("fw 2.2.0", 0x6A1, 0x6A4),     # Beluga block, next to miscellaneous board 0x6A5 / 0x6B5
    ("fw 2.1.0", 0x701, 0x70F),
)
_PELTIER_ID_RANGES_TEXT = " or ".join(f"0x{lo:X}-0x{hi:X} ({name})" for name, lo, hi in _PELTIER_ID_BLOCKS)


def _peltier_id_block(node_id: int):
    """Name of the ID block node_id belongs to ("fw 2.2.0" / "fw 2.1.0"), or None if invalid."""
    for name, lo, hi in _PELTIER_ID_BLOCKS:
        if lo <= node_id <= hi:
            return name
    return None
# [PELTIER-6AX-IDS] END
# ==================================================================


class _PeltierRxQueue(queue.Queue):
    """The client's ``rx_msgs`` queue.

    ``can_if``'s RX thread calls ``put_nowait()`` for every frame routed to this
    board. TARGET_REACHED events and heartbeats are taken out right here, in
    the RX thread, and never enter the queue: ``_transact()`` drains the queue
    before every request, and an event sitting in it would be thrown away.
    Heartbeats would also fill the queue while nobody is reading it.
    """

    def __init__(self, client, maxsize: int = 64):
        super().__init__(maxsize=maxsize)
        self._client = client

    def put(self, item, block=True, timeout=None):     # put_nowait() calls put(block=False)
        if self._client._intercept(item):
            return
        super().put(item, block, timeout)


class PeltierClient:
    """CAN client for one Peltier controller board (firmware CAN protocol v2).

    Same structure as MotorClient: the client owns an ``rx_msgs`` queue, sends
    through the shared ``can_if`` and the setup code registers its response IDs
    with ``can_if.register()`` before ``can_if.start()``.

    IDs (every ID has exactly one transmitter):
      * ``base_id``    = node_id         requests, host -> board  (0x6A1)
      * ``resp_id``    = node_id + 0x10  ACK,       board -> host (0x6B1)
      * ``process_id`` = node_id + 0x20  PROCESSED replies, TARGET_REACHED events,
                                          heartbeat, board -> host (0x6C1)
    [PELTIER-6AX-IDS] fw 2.2.0 uses 0x6A1-0x6A4. A 2.1.0 board (0x701 / 0x711 /
    0x721) works the same way; CanNodeID in config.py picks which one.

    Every request is answered with an ACK and then a PROCESSED frame. All
    methods below wait for the PROCESSED frame and return its result.
    Temperatures travel as whole degrees C in one byte (0-254, 0xFF = invalid).
    Values below 0 C read back as 0.

    Typical use::

        peltier = PeltierClient(node_id=CanNodeID.PELTIER_0)
        can_if.register(peltier.response_ids, peltier.rx_msgs)
        can_if.start()

        peltier.check_version()                  # fail fast on old firmware
        peltier.cool(4)                          # run the cold side to 4 C and hold
        peltier.wait_until_reached(timeout=900)  # board tells us when it gets there
        peltier.stop()
    """

    # Largest target accepted, same limit as the firmware (RUN_TARGET_MAX_C).
    MAX_TARGET_C = 100

    def __init__(self, node_id: int = CanNodeID.PELTIER_0, can_if=None):
        if _peltier_id_block(node_id) is None:
            raise ValueError(f"Invalid Peltier node id 0x{node_id:X} "
                             f"({_PELTIER_ID_RANGES_TEXT})")       # [PELTIER-6AX-IDS]

        self.node_id = node_id
        self._set_ids(node_id)
        self.read_id = 0
        self.alarm_id = 0

        self.rx_msgs = _PeltierRxQueue(self, maxsize=64)

        self._can_if = can_if
        self._lock = threading.RLock()      # one request/reply at a time per board
        self._cond = threading.Condition()  # guards the run / reached / heartbeat fields below

        # Last commanded state (what the host asked for, not read back)
        self.target_temperature = None
        self.mode = None            # "COOL" / "HEAT" / None when stopped
        self.running = False

        # Target-reached tracking. runId comes from the board (PROCESSED byte 5).
        self._expected_run = None   # runId of the run this client started last
        self._reached_run = None    # runId of the last TARGET_REACHED event seen
        self.last_reached = None    # dict from the last TARGET_REACHED event
        self.last_heartbeat = None  # status dict from the last heartbeat (if enabled)
        self.last_heartbeat_time = None
        self._heartbeat_seq = 0     # counts heartbeats, so a wait can tell a new one arrived

        self.peltier_on = False

    def _set_ids(self, node_id: int):
        self.base_id = node_id                     # requests go to the board's own CAN ID
        self.resp_id = peltier_ack_id(node_id)     # ACK
        self.process_id = peltier_rsp_id(node_id)  # PROCESSED / events / heartbeat

    @property
    def response_ids(self):
        """IDs to register with ``can_if`` for this board."""
        return [self.resp_id, self.process_id]

    # ------------------------------------------------------------------
    # Plumbing
    # ------------------------------------------------------------------
    @property
    def can_if(self):
        # Imported lazily so this module can be imported (and tested with a
        # virtual bus) without creating the default socketcan interface.
        if self._can_if is None:
            from can_utilities.can_interface import can_if
            self._can_if = can_if
        return self._can_if

    @property
    def label(self) -> str:
        return peltier_label.get(self.node_id, f"PELTIER_0x{self.node_id:X}")

    def recv(self, timeout: float = 1.0):
        try:
            return self.rx_msgs.get(timeout=timeout)  # oldest frame first (FIFO)
        except queue.Empty:
            return None

    def _drain(self):
        """Drop stale frames so an old reply can never satisfy a new request."""
        while True:
            try:
                self.rx_msgs.get_nowait()
            except queue.Empty:
                return

    @staticmethod
    def _frame(cmd: int, param: int = 0, new_id: int = 0) -> bytes:
        # cmd(LE, 2) | msgType | newId(LE, 2) | 0 | 0 | param
        return struct.pack("<HBHBBB", cmd, PeltierMsgType.REQUEST, new_id, 0, 0, param & 0xFF)

    @staticmethod
    def _parse_status(data) -> dict:
        state, flags, run_id, target, temp = data[3], data[4], data[5], data[6], data[7]
        return {
            "state": state,
            "state_name": peltier_state_label.get(state, f"?{state}"),
            "running": state in PELTIER_RUN_STATES,
            "mode": "HEAT" if flags & PeltierStatusFlag.HEAT else "COOL",
            "reached": bool(flags & PeltierStatusFlag.REACHED),
            "in_band": bool(flags & PeltierStatusFlag.IN_BAND),
            "fan_on": bool(flags & PeltierStatusFlag.FAN_ON),
            "fan_manual": bool(flags & PeltierStatusFlag.FAN_MANUAL),
            "run_id": run_id,
            "target": None if target == PeltierResult.INVALID_READING else target,
            "temperature": None if temp == PeltierResult.INVALID_READING else temp,
        }

    def _intercept(self, msg) -> bool:
        """Called in can_if's RX thread for every frame routed to this board.
        Returns True if the frame was consumed (event / heartbeat)."""
        if not hasattr(msg, "arbitration_id") or msg.arbitration_id != self.process_id:
            return False
        if len(msg.data) < 8:
            return False
        d = msg.data
        msg_type = d[2]
        cmd = d[0] | (d[1] << 8)

        if msg_type == PeltierMsgType.EVENT and cmd == PeltierEvent.TARGET_REACHED:
            info = {
                "run_id": d[5],
                "target": None if d[3] == PeltierResult.INVALID_READING else d[3],
                "temperature": None if d[7] == PeltierResult.INVALID_READING else d[7],
                "time": time.time(),
            }
            with self._cond:
                self._reached_run = info["run_id"]
                self.last_reached = info
                self._cond.notify_all()
            logging.info("%s TARGET_REACHED: %s C (target %s C, run %d)",
                         self.label, info["temperature"], info["target"], info["run_id"])
            return True

        if msg_type == PeltierMsgType.EVENT:
            logging.info("%s event 0x%04X ignored (unknown to this client)", self.label, cmd)
            return True

        if msg_type == PeltierMsgType.HEARTBEAT:
            with self._cond:
                self.last_heartbeat = self._parse_status(d)
                self.last_heartbeat_time = time.time()
                self._heartbeat_seq += 1
                self._cond.notify_all()     # lets a waiting wait_*() report the reading
            return True

        return False

    # ==================================================================
    # [PELTIER-ROBUST-RX] BEGIN  (added 2026-12-05, Peltier-only change)
    # can_interface.py's RX thread dies silently with queue.Full when any
    # device's rx queue fills up (e.g. pipette heartbeats while idle), and
    # then NO device receives anything. We cannot change can_interface.py,
    # so the Peltier client detects the dead thread itself, empties the full
    # queues (stale frames only) and restarts it with the existing public
    # start_rx(). Nothing outside peltier/ is modified.
    # ==================================================================
    _rx_recover_lock = threading.Lock()     # shared by all Peltier clients

    def _ensure_rx_alive(self) -> bool:
        """Return True if the RX thread was dead and has been restarted."""
        can_if = self.can_if
        thread = getattr(can_if, "_rx_thread", None)
        if thread is None or thread.is_alive():
            return False
        with PeltierClient._rx_recover_lock:
            thread = getattr(can_if, "_rx_thread", None)
            if thread is None or thread.is_alive():
                return False                # another Peltier client already fixed it
            dropped = 0
            for q in list(getattr(can_if, "_routes", {}).values()):
                if q.full():
                    while True:             # empty it, otherwise the next frame kills the thread again
                        try:
                            q.get_nowait()
                            dropped += 1
                        except queue.Empty:
                            break
            logging.error("%s: CAN RX thread was dead (queue.Full in can_interface). "
                          "Cleared %d stale frames and restarted it.", self.label, dropped)
            can_if.start_rx()
            return True
    # [PELTIER-ROBUST-RX] END
    # ==================================================================

    def _transact_frame(self, cmd: int, param: int = 0, new_id: int = 0, timeout: float = 1.0,
                        retries: int = 3, check_error: bool = True):
        """Send one request and wait for its PROCESSED reply. Returns the reply frame.

        Raises RuntimeError if the board rejects the command (param 0xEE, unless
        ``check_error`` is False for reads whose byte 7 is a value) and
        TimeoutError if no PROCESSED frame arrives after ``retries`` attempts.
        Resending on a timeout is safe: the firmware treats a repeated
        cool/heat/set_temperature with the same target as "already running".
        """
        name = peltier_command_label.get(cmd, f"0x{cmd:04X}")
        frame = self._frame(cmd, param, new_id)

        with self._lock:
            for attempt in range(retries):
                self._ensure_rx_alive()     # [PELTIER-ROBUST-RX] revive a dead can-rx thread before sending
                self._drain()
                self.can_if.send(self.base_id, frame)
                logging.info("%s command sent to %s with value %d", name, self.label, param)

                deadline = time.time() + timeout
                while time.time() < deadline:
                    msg = self.recv(timeout=0.1)

                    if msg is None or not hasattr(msg, 'arbitration_id'):
                        continue
                    if len(msg.data) < 8:
                        continue

                    rx_cmd = msg.data[0] | (msg.data[1] << 8)
                    msg_type = msg.data[2]
                    if rx_cmd != cmd:
                        continue        # a reply to something else

                    if msg.arbitration_id == self.resp_id and msg_type == PeltierMsgType.ACK:
                        logging.info("%s command acknowledgement received from %s", name, self.label)
                        continue
                    if msg.arbitration_id != self.process_id or msg_type != PeltierMsgType.PROCESSED:
                        continue

                    result = msg.data[7]
                    if check_error and result == PeltierResult.ERROR:
                        logging.error("%s rejected command %s", self.label, name)
                        raise RuntimeError(f"{self.label} rejected command {name}")
                    logging.info("%s processed command %s, result %d", self.label, name, result)
                    return msg

                if attempt < retries - 1:
                    logging.warning("Response to command %s not received from %s. Retrying...", name, self.label)

        logging.error("Timeout waiting for response to command %s on %s", name, self.label)
        raise TimeoutError(f"Timeout waiting for response to command {name} on {self.label} "
                           f"(request 0x{self.base_id:X}, replies 0x{self.resp_id:X}/0x{self.process_id:X})")

    def _transact(self, cmd: int, param: int = 0, new_id: int = 0, timeout: float = 1.0,
                  retries: int = 3, check_error: bool = True) -> int:
        """Like ``_transact_frame`` but returns only the reply's param (byte 7)."""
        return self._transact_frame(cmd, param, new_id, timeout, retries, check_error).data[7]

    def _check_target(self, temperature: float) -> int:
        target = int(round(temperature))
        if not 0 <= target <= self.MAX_TARGET_C:
            raise ValueError(f"{self.label}: target {temperature} C out of range 0-{self.MAX_TARGET_C} C")
        if abs(target - temperature) > 1e-6:
            logging.warning("%s: target %s C rounded to %d C (the board takes whole degrees)",
                            self.label, temperature, target)
        return target

    def _start(self, cmd: int, target: int) -> int:
        """Send a run/retarget command and remember the board's runId for it."""
        with self._cond:
            # Forget any earlier event: after a board reboot runIds start over,
            # so an old event could carry the same number as the new run.
            self._expected_run = None
            self._reached_run = None
            self._cond.notify_all()
        msg = self._transact_frame(cmd, target)
        with self._cond:
            self._expected_run = msg.data[5]
        return msg.data[5]

    # ------------------------------------------------------------------
    # Run control
    # ------------------------------------------------------------------
    def cool(self, temperature: float) -> bool:
        """Start cooling toward ``temperature`` (whole degC, 0-100) and hold it.

        The board ramps to full power, then hands over to its PID hold near
        the target. Returns once the board has accepted the command. Use
        ``wait_until_reached()`` to block until it gets there."""
        target = self._check_target(temperature)
        self._start(PeltierCommand.COOL_SIDE, target)
        self.target_temperature, self.mode, self.running = target, "COOL", True
        return True

    def heat(self, temperature: float) -> bool:
        """Start heating toward ``temperature`` (whole degC, 0-100) and hold it."""
        target = self._check_target(temperature)
        self._start(PeltierCommand.HOT_SIDE, target)
        self.target_temperature, self.mode, self.running = target, "HEAT", True
        return True

    def set_target_temperature(self, temperature: float) -> bool:
        """Change the target of a run that is already in progress.

        Starts a new run on the board (new runId), so ``wait_until_reached()``
        then waits for the new target. Raises RuntimeError if the board is not
        running."""
        target = self._check_target(temperature)
        self._start(PeltierCommand.SET_TEMPERATURE, target)
        self.target_temperature = target
        return True

    def stop(self) -> bool:
        """Stop the run and switch the H-bridge off."""
        self._transact(PeltierCommand.PELTIER_OFF)
        with self._cond:
            self._expected_run = None
            self._cond.notify_all()
        self.target_temperature, self.mode, self.running = None, None, False
        return True

    # ------------------------------------------------------------------
    # Waiting for the target
    # ------------------------------------------------------------------
    def _wait_snapshot(self, expected: int, seen_hb: int):
        """Read the wait state under the lock. Returns
        (reached_info or None, replaced, new heartbeat status or None, heartbeat seq)."""
        with self._cond:
            info = None
            if self._reached_run == expected:
                info = self.last_reached if (self.last_reached and self.last_reached["run_id"] == expected) else {}
            replaced = self._expected_run != expected
            hb = self.last_heartbeat if self._heartbeat_seq != seen_hb else None
            return info, replaced, hb, self._heartbeat_seq

    def wait_until_reached(self, timeout: float = 900.0, poll: float = 10.0, on_reading=None) -> bool:
        """Block until the board reports that the current run reached its target.

        Event driven: the board sends TARGET_REACHED once the Peltier has been
        inside the reached band for 2 s (COOL: <= target + band, HEAT: >=
        target - band; band 2 C by default, see ``set_reached_band()``). No
        CAN traffic is needed while waiting.

        As a safety net it also reads the board status at the start and every
        ``poll`` seconds, so a lost event costs at most ``poll`` seconds.

        ``on_reading(current, target)`` is called (outside any lock) with every
        temperature this wait sees: each status read, each heartbeat (if
        enabled with ``enable_heartbeat()``) and finally the reached reading.
        ``current`` is whole degC, or None when the reading is invalid.

        Returns True when reached, False on timeout. Raises RuntimeError if no
        run was started by this client, or if the board is no longer running
        this run (stopped, or rebooted).
        """
        with self._cond:
            expected = self._expected_run
            seen_hb = self._heartbeat_seq
        if expected is None:
            raise RuntimeError(f"{self.label}: no run in progress; call cool()/heat() first")
        target = self.target_temperature

        deadline = time.time() + timeout
        next_poll = time.time()          # check the status right away
        while True:
            info, replaced, hb, seen_hb = self._wait_snapshot(expected, seen_hb)
            if info is not None:
                logging.info("%s reached target (run %d)", self.label, expected)
                if on_reading:
                    on_reading(info.get("temperature"), target)
                return True
            if replaced:
                raise RuntimeError(f"{self.label}: run {expected} was stopped or replaced while waiting")
            if hb is not None and hb["run_id"] == expected and on_reading:
                on_reading(hb["temperature"], target)

            now = time.time()
            if now >= deadline:
                logging.warning("%s did not reach %s C within %.0f s", self.label, target, timeout)
                return False

            if now >= next_poll:
                next_poll = now + poll
                try:
                    status = self.get_status()
                except TimeoutError as exc:
                    logging.warning("%s status check failed (%s); still waiting for the event", self.label, exc)
                else:
                    if status["run_id"] != expected or not status["running"]:
                        raise RuntimeError(
                            f"{self.label} is no longer running run {expected} "
                            f"(state {status['state_name']}, run {status['run_id']}): stopped or rebooted?")
                    if on_reading:
                        on_reading(status["temperature"], target)
                    if status["reached"]:
                        with self._cond:
                            if self._reached_run != expected:
                                # Event was lost: record the status reading in its place.
                                self._reached_run = expected
                                self.last_reached = {"run_id": expected, "target": status["target"],
                                                     "temperature": status["temperature"],
                                                     "time": time.time(), "source": "status"}
                        logging.info("%s reached target (run %d, from status)", self.label, expected)
                        return True

            with self._cond:
                if (self._reached_run != expected and self._expected_run == expected
                        and self._heartbeat_seq == seen_hb):
                    self._cond.wait(max(0.0, min(deadline, next_poll) - time.time()))

    def wait_for_reached_event(self, timeout: float = 900.0, on_reading=None):
        """Wait for the board's TARGET_REACHED message. Sends NOTHING on the bus.

        Use after ``cool()`` / ``heat()`` / ``set_target_temperature()``. Returns
        the Peltier temperature (whole degC) the board reported in the message,
        as soon as it arrives. If the board already sent it before this call,
        it returns at once.

        ``on_reading(current, target)`` is called (outside any lock) with the
        reached reading, and with every heartbeat while waiting. Heartbeats are
        sent by the board itself once a second after ``enable_heartbeat()``, so
        live readings still need nothing sent from this side while waiting.
        Without the heartbeat, the only call is the final reached reading.

        Returns None on timeout. Because nothing is asked, a lost message or a
        board stopped/rebooted by something else is only noticed as that
        timeout; ``wait_until_reached()`` checks the status every 10 s instead.
        Note: a reading of 0 C is a valid return value, so test with ``is None``.
        Raises RuntimeError if no run was started by this client, or if this
        client's ``stop()`` / a new ``cool()`` replaces the run while waiting.
        """
        with self._cond:
            expected = self._expected_run
            seen_hb = self._heartbeat_seq
        if expected is None:
            raise RuntimeError(f"{self.label}: no run in progress; call cool()/heat() first")
        target = self.target_temperature

        deadline = time.time() + timeout
        while True:
            with self._cond:
                self._cond.wait_for(lambda: (self._reached_run == expected or self._expected_run != expected
                                             or self._heartbeat_seq != seen_hb),
                                    timeout=max(0.0, deadline - time.time()))
            info, replaced, hb, seen_hb = self._wait_snapshot(expected, seen_hb)
            if info is not None:
                temperature = info.get("temperature")
                logging.info("%s reached target (run %d) at %s C", self.label, expected, temperature)
                if on_reading:
                    on_reading(temperature, target)
                return temperature
            if replaced:
                raise RuntimeError(f"{self.label}: run {expected} was stopped or replaced while waiting")
            if hb is not None and hb["run_id"] == expected and on_reading:
                on_reading(hb["temperature"], target)
            if time.time() >= deadline:
                logging.warning("%s: no TARGET_REACHED within %.0f s", self.label, timeout)
                return None

    # ==================================================================
    # [PELTIER-WAIT-TEMP] BEGIN  (changed 2026-12-07, Peltier-only change)
    # The old version compared against a fixed default of 8 C and only used
    # this Python object's own self.mode. After a Pi restart, or with no
    # cool()/heat() on this object, the mode was None and a plate already
    # BELOW target (e.g. 5 C vs 8 C) failed the +/-1 C window and waited the
    # full timeout. A missed READ_TEMPERATURE reply raised TimeoutError out of
    # the wait. Now every poll reads READ_STATUS (temp + mode + target +
    # running in one frame), the target and mode come from the board when
    # this object doesn't know them, and a missed reply just polls again.
    # Same name, arguments and True/False result: callers need no change.
    # ==================================================================
    def wait_for_temperature(self, temperature: float = None, tolerance: float = 1.0,
                             timeout: float = 900.0, poll: float = 2.0, on_reading=None) -> bool:
        """Polling wait: block until the Peltier side reaches its target.

        ``temperature``: the target to wait for. Leave it None (recommended) to
        use the target the board is actually running, or else the last
        ``cool()`` / ``heat()`` target of this object.

        Reached means, with readings in whole degC:
          * COOL: current <= target + tolerance  (anything colder counts)
          * HEAT: current >= target - tolerance  (anything hotter counts)
          * mode unknown (board idle and no cool()/heat() here): |current - target| <= tolerance
        The mode is taken from the board while it is running, so it is right
        even if this object never called cool() (e.g. after a Pi restart).

        Reads the board status every ``poll`` seconds. A missed reply is logged
        and the next poll tries again; it never raises TimeoutError.
        ``on_reading(current, target)`` is called with every reading (current is
        None when invalid). Returns True when reached, False on timeout or when
        no target is known at all. ``wait_until_reached()`` is the event-driven
        alternative (board decides, 2 C band by default)."""
        deadline = time.time() + timeout
        warned = set()                      # log each warning only once per wait

        def warn_once(key, msg, *args):
            if key not in warned:
                warned.add(key)
                logging.warning(msg, *args)

        while True:
            try:
                status = self.get_status()
            except TimeoutError as exc:
                warn_once("timeout", "%s: status read failed (%s); still waiting", self.label, exc)
                status = None

            if status is not None:
                current = status["temperature"]
                if status["running"]:
                    mode, board_target = status["mode"], status["target"]
                    if self.mode != mode or self.target_temperature != board_target:
                        # This object lost track (Pi restart / other client): follow the board.
                        logging.info("%s: following board run: %s to %s C (object had %s / %s)",
                                     self.label, mode, board_target, self.mode, self.target_temperature)
                        self.mode, self.target_temperature, self.running = mode, board_target, True
                else:
                    mode, board_target = self.mode, None
                    if self.running:
                        warn_once("idle", "%s: board is IDLE but a %s run was expected "
                                  "(stopped or rebooted?); it will not drive the temperature",
                                  self.label, self.mode)

                target = temperature
                if target is None:
                    target = board_target if board_target is not None else self.target_temperature
                elif board_target is not None and abs(target - board_target) > tolerance:
                    warn_once("mismatch", "%s: waiting for %s C but the board is running to %s C",
                              self.label, target, board_target)

                if on_reading:
                    on_reading(current, target)

                if target is None:
                    logging.error("%s: no target known (board idle, no cool()/heat() on this "
                                  "object and no temperature given); not waiting", self.label)
                    return False

                if current is not None:
                    if mode == "COOL":
                        reached = current <= target + tolerance
                    elif mode == "HEAT":
                        reached = current >= target - tolerance
                    else:
                        reached = abs(current - target) <= tolerance
                    if reached:
                        logging.info("%s reached %d C (target %s C, %s)", self.label, current, target, mode)
                        return True

            remaining = deadline - time.time()
            if remaining <= 0:
                logging.warning("%s did not reach %s C within %.0f s",
                                self.label, temperature if temperature is not None else self.target_temperature,
                                timeout)
                return False
            time.sleep(min(poll, remaining))
    # [PELTIER-WAIT-TEMP] END
    # ==================================================================

    def set_reached_band(self, band_c: float) -> bool:
        """Set how close counts as "reached" (0.1-10.0 C, 0.1 C steps; default 2.0).
        RAM only: a board reboot returns to 2.0 C."""
        param = int(round(band_c * 10))
        if not 1 <= param <= 100:
            raise ValueError(f"{self.label}: reached band {band_c} C out of range 0.1-10.0 C")
        self._transact(PeltierCommand.SET_REACHED_BAND, param)
        return True

    # ------------------------------------------------------------------
    # Fan
    # ------------------------------------------------------------------
    def fan_on(self) -> bool:
        """Force the fan(s) on (manual mode; sequenced soft-start on v3 boards)."""
        self._transact(PeltierCommand.FAN_ON)
        return True

    def fan_off(self) -> bool:
        """Force the fan(s) off (manual mode)."""
        self._transact(PeltierCommand.FAN_OFF)
        return True

    # ------------------------------------------------------------------
    # Readings
    # ------------------------------------------------------------------
    def get_temperature(self):
        """Peltier-side temperature in whole degC, or None if the sensor reading is invalid."""
        value = self._transact(PeltierCommand.READ_TEMPERATURE, check_error=False)
        return None if value == PeltierResult.INVALID_READING else value

    def get_board_temperature(self):
        """Controller-board temperature in whole degC, or None if the reading is invalid."""
        value = self._transact(PeltierCommand.READ_BOARD_TEMP, check_error=False)
        return None if value == PeltierResult.INVALID_READING else value

    def get_status(self) -> dict:
        """One-frame snapshot of the board.

        Keys: state (int), state_name, running, mode ("COOL"/"HEAT"), reached,
        in_band, fan_on, fan_manual, run_id, target (degC or None),
        temperature (degC or None)."""
        msg = self._transact_frame(PeltierCommand.READ_STATUS, check_error=False)
        return self._parse_status(msg.data)

    def read_version(self) -> dict:
        """Firmware and CAN protocol version: {"protocol", "firmware", "major", "minor", "patch"}."""
        msg = self._transact_frame(PeltierCommand.READ_VERSION)
        major, minor, patch, protocol = msg.data[3], msg.data[4], msg.data[5], msg.data[7]
        return {"protocol": protocol, "firmware": f"{major}.{minor}.{patch}",
                "major": major, "minor": minor, "patch": patch}

    def check_version(self) -> dict:
        """Raise RuntimeError unless the board speaks CAN_PROTOCOL_VERSION. Call once at startup."""
        try:
            version = self.read_version()
        except TimeoutError as exc:
            raise RuntimeError(
                f"{self.label}: no reply on 0x{self.resp_id:X}/0x{self.process_id:X}. Either the board "
                f"is not connected, or it runs firmware with CAN protocol v1 (which replies on "
                f"0x{self.base_id:X} itself), or its ID block differs (fw 2.2.0 = 0x6A1-0x6A4, "
                f"fw 2.1.0 = 0x701-0x70F; check CanNodeID in config.py).") from exc   # [PELTIER-6AX-IDS]
        except RuntimeError as exc:
            raise RuntimeError(f"{self.label}: firmware does not know READ_VERSION; "
                               f"flash Peltier firmware 2.1.0 or newer") from exc
        if version["protocol"] != CAN_PROTOCOL_VERSION:
            raise RuntimeError(f"{self.label}: board speaks CAN protocol v{version['protocol']}, "
                               f"this client speaks v{CAN_PROTOCOL_VERSION}")
        logging.info("%s firmware %s, CAN protocol v%d", self.label, version["firmware"], version["protocol"])
        return version

    # ------------------------------------------------------------------
    # Configuration (held in the board's RAM; serial 'save' makes it permanent)
    # ------------------------------------------------------------------
    def set_polarity(self, inverted: bool) -> bool:
        """Swap which output drives COOL and HEAT. Board must be stopped (else RuntimeError)."""
        self._transact(PeltierCommand.SET_POLARITY, 1 if inverted else 0)
        return True

    def set_hold_mode(self, use_pid: bool = True) -> bool:
        """Choose the hold strategy: PID (True) or bang-bang (False). Applies on the next cool()/heat()."""
        self._transact(PeltierCommand.SET_HOLD_MODE, 1 if use_pid else 0)
        return True

    def enable_heartbeat(self) -> bool:
        """Make the board send a 1 Hz status frame (off by default). The latest one
        is kept in ``last_heartbeat`` / ``last_heartbeat_time``."""
        self._transact(PeltierCommand.SET_HEARTBEAT, 1)
        return True

    def disable_heartbeat(self) -> bool:
        self._transact(PeltierCommand.SET_HEARTBEAT, 0)
        return True

    def set_can_id(self, new_id: int) -> bool:
        """Change the board's CAN ID (RAM only; serial 'save' keeps it) and follow it.

        The board answers on the OLD IDs, then switches. This client then
        switches to the new IDs and registers them with the CAN interface."""
        new_block = _peltier_id_block(new_id)
        if new_block is None:
            raise ValueError(f"Invalid CAN ID 0x{new_id:X} "
                             f"({_PELTIER_ID_RANGES_TEXT})")       # [PELTIER-6AX-IDS]
        # [PELTIER-6AX-IDS] a board only accepts IDs of its own generation
        # (2.2.0: 0x6A1-0x6A4, 2.1.0: 0x701-0x70F); say so instead of a bare 0xEE.
        if new_block != _peltier_id_block(self.node_id):
            raise ValueError(f"CAN ID 0x{new_id:X} is not in the same block as 0x{self.node_id:X} "
                             f"({_PELTIER_ID_RANGES_TEXT})")

        with self._lock:
            if self._transact(PeltierCommand.SET_CAN_ID, new_id=new_id) != 0x01:
                raise RuntimeError(f"{self.label} did not accept CAN ID 0x{new_id:X}")

            old_id = self.node_id
            self.node_id = new_id
            self._set_ids(new_id)
            for aid in self.response_ids:
                try:
                    self.can_if.register([aid], self.rx_msgs)
                except ValueError:
                    pass    # already routed
        logging.info("%s CAN ID changed 0x%X -> 0x%X", self.label, old_id, new_id)
        return True
