"""One capstan joint: drum-degree interface, soft limits, safe moves."""
from __future__ import annotations

import threading
import time

from .config import JointCfg
from .drive import CLOSED_LOOP, DriveError, Reading

STATE_NAMES = {1: "IDLE", 8: "CLOSED_LOOP"}
POLL_S = 0.02
SETTLE_S = 0.15


class Joint:
    def __init__(self, cfg: JointCfg, drive):
        self.cfg = cfg
        self.drive = drive
        self.serial: str | None = None
        self.zero: float | None = None   # motor turns at the reference stop
        self.last_stop: float | None = None  # where the last successful home found the stop
        self.target_deg: float | None = None
        self.history: list[dict] = []
        self.abort = threading.Event()   # set by stop() from another thread
        self.busy = threading.Lock()     # one move at a time per joint

    # ---- connection / units
    def ensure_connected(self) -> None:
        if self.serial is None:
            self.serial = self.drive.connect()
            self.zero = None  # new connection = encoder count may have reset
            self.last_stop = None

    def to_deg(self, turns: float) -> float | None:
        if self.zero is None:
            return None
        c = self.cfg
        return c.stop_deg + (turns - self.zero) * c.direction / c.gear_ratio * 360.0

    def to_turns(self, deg: float) -> float:
        c = self.cfg
        return self.zero + c.direction * c.deg_to_turns(deg - c.stop_deg)

    def read(self) -> Reading:
        self.ensure_connected()
        try:
            return self.drive.read()
        except DriveError:
            raise
        except Exception as e:  # USB unplugged, board rebooted, ...
            self.serial = None
            self.zero = None
            raise DriveError(f"lost connection to ODrive ({e}); reference cleared") from e

    # ---- user-facing operations
    def status(self) -> dict:
        r = self.read()
        deg = self.to_deg(r.pos)
        return {
            "joint": self.cfg.name,
            "serial": self.serial,
            "state": STATE_NAMES.get(r.state, str(r.state)),
            "angle_deg": None if deg is None else round(deg, 2),
            "zeroed": self.zero is not None,
            "limits_deg": [self.cfg.min_deg, self.cfg.max_deg],
            "current_a": round(r.iq, 2),
            "vbus_v": round(r.vbus, 1),
            "errors": r.errors,
            "last_disarm": r.disarm,
        }

    def zero_here(self) -> dict:
        r = self.read()
        if r.state == CLOSED_LOOP:
            raise DriveError("disable the motor first, then hold the joint on its reference stop")
        self.zero = r.pos
        self.target_deg = None
        return {"joint": self.cfg.name, "zero_turns": round(r.pos, 4),
                "msg": f"reference stop = {self.cfg.stop_deg} deg. Valid range "
                       f"{self.cfg.min_deg}..{self.cfg.max_deg} deg."}

    def enable(self) -> dict:
        self._need_zero()
        r = self.read()
        if r.errors:
            raise DriveError(f"ODrive has errors {r.errors}; check the cause, then clear_errors")
        deg = self.to_deg(r.pos)
        lo = min(self.cfg.min_deg, self.cfg.stop_deg) - 2
        hi = max(self.cfg.max_deg, self.cfg.stop_deg) + 2
        if not lo <= deg <= hi:
            raise DriveError(f"drum at {deg:.1f} deg is outside limits; the zero is probably wrong. Re-zero.")
        self.drive.enable(hold_at=r.pos)
        t0 = time.monotonic()
        while time.monotonic() - t0 < 3.0:
            r = self.read()
            if r.state == CLOSED_LOOP:
                self.target_deg = deg
                return {"joint": self.cfg.name, "enabled": True, "holding_deg": round(deg, 2)}
            if r.errors:
                break
            time.sleep(0.05)
        self.drive.disable()
        raise DriveError(f"did not enter closed loop. errors={r.errors} disarm={r.disarm}")

    def disable(self) -> dict:
        self.abort.set()
        self.ensure_connected()
        self.drive.disable()
        self.target_deg = None
        return {"joint": self.cfg.name, "enabled": False}

    def check_target(self, deg: float) -> None:
        c = self.cfg
        if not c.min_deg <= deg <= c.max_deg:
            raise DriveError(f"{deg} deg is outside {c.name} limits {c.min_deg}..{c.max_deg}")

    def move_to(self, deg: float, timeout_s: float | None = None) -> dict:
        if not self.busy.acquire(blocking=False):
            raise DriveError(f"{self.cfg.name} is already moving")
        try:
            return self._move_to(deg, timeout_s)
        finally:
            self.busy.release()

    def _move_to(self, deg: float, timeout_s: float | None) -> dict:
        self._need_zero()
        self.check_target(deg)
        r = self.read()
        if r.state != CLOSED_LOOP:
            raise DriveError("motor is not enabled; call enable first")

        start = self.to_deg(r.pos)
        dist = abs(deg - start)
        c = self.cfg
        expected = dist / c.speed_dps + c.speed_dps / c.accel_dps2
        timeout_s = timeout_s or 2.0 * expected + 2.0

        self.abort.clear()
        self.drive.set_target(self.to_turns(deg))
        self.target_deg = deg
        t0 = time.monotonic()
        over_since = None
        peak = 0.0
        done_since = None
        result = "timeout"
        while True:
            now = time.monotonic()
            r = self.read()
            peak = max(peak, abs(r.iq))
            if self.abort.is_set():
                result = "stopped by stop(); motor OFF"
                break
            if r.state != CLOSED_LOOP:
                result = f"motor turned off: errors={r.errors} disarm={r.disarm}"
                break
            if abs(r.iq) > c.overload_a:
                over_since = over_since or now
                if now - over_since >= c.overload_s:
                    self.drive.disable()
                    self.target_deg = None
                    result = f"overload {abs(r.iq):.1f} A > {c.overload_a} A: jammed or hit something. Motor OFF."
                    break
            else:
                over_since = None
            err = abs(self.to_deg(r.pos) - deg)
            if r.traj_done and err <= c.tolerance_deg:
                done_since = done_since or now
                if now - done_since >= SETTLE_S:
                    result = "arrived"
                    break
            else:
                done_since = None
            if now - t0 > timeout_s:
                break
            time.sleep(POLL_S)

        final = self.to_deg(r.pos)
        rec = {
            "joint": c.name,
            "result": result,
            "from_deg": round(start, 2),
            "target_deg": deg,
            "final_deg": round(final, 3),
            "error_deg": round(final - deg, 3),
            "time_s": round(time.monotonic() - t0, 2),
            "peak_current_a": round(peak, 2),
        }
        self.history.append(rec)
        return rec

    # ---- automatic reference: creep into the reference stop and zero there
    def home(self) -> dict:
        if not self.busy.acquire(blocking=False):
            raise DriveError(f"{self.cfg.name} is already moving")
        try:
            return self._home()
        finally:
            self.busy.release()

    def _home(self) -> dict:
        c = self.cfg
        self.ensure_connected()
        r = self.read()
        if r.errors:
            raise DriveError(f"ODrive has errors {r.errors}; check the cause, then clear_errors")

        toward = 1 if c.stop_deg >= c.max_deg else -1   # side of the stop, in joint degrees
        sign = c.direction * toward                      # same side, in motor turns
        span = max(c.stop_deg, c.max_deg) - min(c.stop_deg, c.min_deg)
        max_travel = c.deg_to_turns(span + 20.0)         # never search further than this
        timeout_s = (span + 20.0) / c.homing_speed_dps + 15.0
        contact_vel = 0.5 * c.dps_to_tps(c.homing_speed_dps)
        preload = c.deg_to_turns(c.homing_preload_deg)
        slip_tol = c.deg_to_turns(3.0)

        self.zero = None          # reference is invalid until homing succeeds
        self.target_deg = None
        self.abort.clear()
        start = origin = r.pos
        t0 = time.monotonic()
        peak = 0.0
        stop_pos = None
        contacts = 0
        result = "timeout: did not reach the stop. Motor OFF."

        def bad(r) -> str | None:
            if self.abort.is_set():
                return "stopped by stop(); motor OFF"
            if r.state != CLOSED_LOOP:
                return f"motor turned off: errors={r.errors} disarm={r.disarm}"
            return None

        try:
            self.drive.set_motion_limits(c.dps_to_tps(c.homing_speed_dps), c.homing_current_a)
            self.drive.enable(hold_at=start)
            while self.read().state != CLOSED_LOOP:
                if time.monotonic() - t0 > 3.0:
                    raise DriveError("did not enter closed loop for homing")
                time.sleep(0.05)

            while stop_pos is None and result.startswith("timeout") and contacts < 5:
                # phase 1: creep toward the stop until the joint clearly slows down (contact)
                self.drive.set_motion_limits(c.dps_to_tps(c.homing_speed_dps), c.homing_current_a)
                self.drive.set_target(start + sign * max_travel)
                t1 = time.monotonic()
                slow_since = None
                contact_pos = None
                while contact_pos is None:
                    now = time.monotonic()
                    r = self.read()
                    peak = max(peak, abs(r.iq))
                    why = bad(r)
                    if why:
                        result = why
                        break
                    if r.traj_done and abs(r.pos - start) >= max_travel * 0.98:
                        result = (f"no stop found within {span + 20.0:.0f} deg: cable slipped or "
                                  "wrong direction? Motor OFF.")
                        break
                    if now - t1 > 0.5 and abs(r.vel) < contact_vel:
                        slow_since = slow_since or now
                        if now - slow_since >= c.homing_stall_s:
                            contact_pos = r.pos
                    else:
                        slow_since = None
                    if now - t0 > timeout_s:
                        break
                    time.sleep(POLL_S)
                if contact_pos is None:
                    break
                contacts += 1

                # phase 2: breakaway push FIRST. A stiff spot gives way; the real stop doesn't.
                # Even a catch just short of the stop is pushed onto it before anything is measured.
                if not self._push(c.homing_breakaway_current_a, contact_pos + sign * preload,
                                  c.homing_breakaway_s, bad):
                    result = self._push_result
                    break
                peak = max(peak, self._push_peak)
                moved = self.read().pos
                if abs(moved - contact_pos) > slip_tol:
                    max_travel -= abs(moved - start)
                    start = moved  # broke free of a stiff spot: creep on from here
                    continue

                # phase 3: then the same gentle push every time, for the same time, and measure
                if not self._push(c.homing_push_current_a, moved + sign * preload, c.homing_push_s, bad):
                    result = self._push_result
                    break
                peak = max(peak, self._push_peak)
                stop_pos = sum(self.read().pos for _ in range(5)) / 5
                result = "homed"
        finally:
            self.drive.disable()
            self.drive.set_motion_limits(c.dps_to_tps(c.speed_dps), c.current_limit_a)

        if stop_pos is None and contacts >= 5 and result.startswith("timeout"):
            result = "slowed down 5 times but never settled on the stop: check for binding. Motor OFF."
        rec = {
            "joint": c.name,
            "result": result,
            "travel_deg": round(abs(r.pos - origin) / c.gear_ratio * 360.0, 2),
            "time_s": round(time.monotonic() - t0, 2),
            "peak_current_a": round(peak, 2),
            "contacts": contacts,
        }
        if stop_pos is not None and self.last_stop is not None                 and abs(stop_pos - self.last_stop) > slip_tol:
            jump = abs(stop_pos - self.last_stop) / c.gear_ratio * 360.0
            result = rec["result"] = (
                f"REJECTED: stop found {jump:.1f} deg away from the last home. A stiff spot or a "
                "slipped cable? Check the joint by hand. Motor OFF, no reference. Homing again "
                "will accept the new position.")
            self.last_stop = None
            stop_pos = None
        if stop_pos is not None:
            self.zero = stop_pos
            self.last_stop = stop_pos
            time.sleep(0.3)  # let the joint settle with the motor off
            rec["reference_stop_deg"] = c.stop_deg
            rec["stop_motor_turns"] = round(stop_pos, 4)
            rec["settled_deg"] = round(self.to_deg(self.read().pos), 2)
        self.history.append(rec)
        return rec

    def _push(self, current_a: float, target: float, duration_s: float, bad) -> bool:
        """Push toward target with the current capped, for a fixed time. False if interrupted."""
        c = self.cfg
        self._push_peak = 0.0
        self.drive.set_motion_limits(c.dps_to_tps(c.homing_speed_dps), current_a)
        self.drive.set_target(target)
        t = time.monotonic()
        while time.monotonic() - t < duration_s:
            r = self.read()
            self._push_peak = max(self._push_peak, abs(r.iq))
            why = bad(r)
            if why:
                self._push_result = why
                return False
            time.sleep(POLL_S)
        return True

    def current_deg(self) -> float | None:
        """Commanded angle if holding, else measured; None if not zeroed."""
        if self.target_deg is not None:
            return self.target_deg
        if self.zero is None:
            return None
        return self.to_deg(self.read().pos)

    def clear_errors(self) -> dict:
        self.ensure_connected()
        self.drive.clear_errors()
        return self.status()

    def _need_zero(self) -> None:
        self.ensure_connected()
        if self.zero is None:
            raise DriveError(
                f"{self.cfg.name} has no reference. With the motor OFF, hold the joint on "
                f"its reference stop ({self.cfg.stop_deg} deg) and call zero_here."
            )
