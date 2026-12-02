"""Motor drivers. Everything here is in MOTOR turns; joint.py converts to drum degrees.

ODriveDrive talks to a real ODrive S1 (fw 0.6.x) over USB.
SimDrive is a fake motor so the whole server can be tested with no hardware.
"""
from __future__ import annotations

import time
from dataclasses import dataclass

from mcp.server.mcpserver.exceptions import ToolError

from .config import JointCfg

IDLE = 1
CLOSED_LOOP = 8


@dataclass
class Reading:
    pos: float          # motor turns
    vel: float          # motor turns/s
    iq: float           # A
    state: int          # ODrive AxisState number
    errors: list[str]   # active error names, [] = OK
    disarm: list[str]   # why it last turned off
    vbus: float
    traj_done: bool


class DriveError(ToolError):
    """Expected failure; the message is shown to Claude as the tool result."""


# ---------------------------------------------------------------- real ODrive
class ODriveDrive:
    def __init__(self, cfg: JointCfg):
        self.cfg = cfg
        self.dev = None

    def connect(self) -> str:
        import odrive
        from odrive.enums import ControlMode, InputMode

        try:
            self.dev = odrive.find_any(serial_number=self.cfg.serial or None, timeout=5)
        except TimeoutError:
            raise DriveError(
                f"no ODrive found (serial '{self.cfg.serial or 'any'}'). "
                "Check USB, 24 V, WinUSB driver, and that the Web GUI/odrivetool is closed."
            ) from None

        ax, c = self.dev.axis0, self.cfg
        ax.requested_state = IDLE
        ax.controller.config.control_mode = ControlMode.POSITION_CONTROL
        ax.controller.config.input_mode = InputMode.TRAP_TRAJ
        ax.controller.config.vel_limit = c.dps_to_tps(c.vel_limit_dps)
        ax.controller.config.pos_gain = c.pos_gain
        ax.controller.config.vel_gain = c.vel_gain
        ax.controller.config.vel_integrator_gain = c.vel_integrator_gain
        ax.config.motor.current_soft_max = c.current_limit_a
        ax.trap_traj.config.vel_limit = c.dps_to_tps(c.speed_dps)
        ax.trap_traj.config.accel_limit = c.dps_to_tps(c.accel_dps2)
        ax.trap_traj.config.decel_limit = c.dps_to_tps(c.accel_dps2)
        # settings are NOT saved to flash; they are re-applied on every connect
        return f"{self.dev.serial_number:X}"

    def read(self) -> Reading:
        from odrive.enums import ODriveError

        ax = self._ax()
        try:
            iq = ax.motor.foc.Iq_measured
        except AttributeError:
            iq = float("nan")
        return Reading(
            pos=ax.pos_estimate,
            vel=ax.vel_estimate,
            iq=iq,
            state=int(ax.current_state),
            errors=_flags(ODriveError, ax.active_errors),
            disarm=_flags(ODriveError, ax.disarm_reason),
            vbus=self.dev.vbus_voltage,
            traj_done=bool(ax.controller.trajectory_done),
        )

    def enable(self, hold_at: float) -> None:
        ax = self._ax()
        ax.controller.input_pos = hold_at
        ax.requested_state = CLOSED_LOOP

    def disable(self) -> None:
        self._ax().requested_state = IDLE

    def set_target(self, turns: float) -> None:
        self._ax().controller.input_pos = turns

    def set_motion_limits(self, speed_tps: float, current_a: float) -> None:
        """Trajectory cruise speed and motor current cap (used to creep gently while homing)."""
        ax = self._ax()
        ax.trap_traj.config.vel_limit = speed_tps
        ax.config.motor.current_soft_max = current_a

    def clear_errors(self) -> None:
        self._ax()
        self.dev.clear_errors()

    def _ax(self):
        if self.dev is None:
            raise DriveError("not connected")
        return self.dev.axis0


def _flags(enum_cls, value: int) -> list[str]:
    value = int(value)
    return [e.name for e in enum_cls if e.value & value]


# ---------------------------------------------------------------- simulator
class SimDrive:
    """Fake motor: moves toward the target at cruise speed (no accel ramp)."""

    def __init__(self, cfg: JointCfg):
        self.cfg = cfg
        self.pos = 0.37 * cfg.direction  # arbitrary power-on encoder value
        self.target = self.pos
        self.state = IDLE
        self.t = time.monotonic()
        self.connected = False
        self.stall_at: float | None = None  # tests: motor jams at this position
        self.jammed = False
        self.speed_tps = cfg.dps_to_tps(cfg.speed_dps)
        self.current_cap = cfg.current_limit_a
        self.sticky_at: float | None = None  # tests: stiff spot at this position ...
        self.sticky_hold_a = 0.0             # ... that holds unless the current cap is above this
        self._side: dict[str, float] = {}    # which side of each obstacle the motor is on

    def connect(self) -> str:
        self.connected = True
        return "SIM-" + self.cfg.name

    def _step(self) -> float:
        now = time.monotonic()
        dt, self.t = now - self.t, now
        self.jammed = False
        if self.state != CLOSED_LOOP or dt <= 0:
            return 0.0
        v = self.speed_tps
        step = max(-v * dt, min(v * dt, self.target - self.pos))
        new = self.pos + step
        if self.stall_at is not None and step and self._into(new, self.stall_at, "stall"):
            self.pos, self.jammed = self.stall_at, True  # hit an obstacle
            return 0.0
        if (self.sticky_at is not None and step and self.current_cap <= self.sticky_hold_a
                and self._into(new, self.sticky_at, "sticky")):
            self.pos, self.jammed = self.sticky_at, True  # caught on a stiff spot
            return 0.0
        self.pos = new
        return step / dt

    def _into(self, new: float, at: float, key: str) -> bool:
        """True if moving to `new` runs into the obstacle at `at` from the side we are on."""
        if self.pos != at:
            self._side[key] = 1.0 if self.pos > at else -1.0
        side = self._side.get(key, 1.0 if self.pos >= at else -1.0)
        return (new - at) * side <= 0

    def read(self) -> Reading:
        vel = self._step()
        on = self.state == CLOSED_LOOP
        return Reading(
            pos=self.pos,
            vel=vel,
            iq=5.0 if self.jammed else (0.8 if vel else 0.3) * on,
            state=self.state,
            errors=[],
            disarm=[],
            vbus=24.0,
            traj_done=abs(self.target - self.pos) < 1e-6,
        )

    def enable(self, hold_at: float) -> None:
        self._step()
        self.target = hold_at
        self.state = CLOSED_LOOP

    def disable(self) -> None:
        self._step()
        self.state = IDLE

    def set_target(self, turns: float) -> None:
        self._step()
        self.target = turns

    def set_motion_limits(self, speed_tps: float, current_a: float) -> None:
        self._step()
        self.speed_tps = speed_tps
        self.current_cap = current_a

    def clear_errors(self) -> None:
        pass
