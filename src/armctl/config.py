"""Load arm.toml into plain dataclasses."""
from __future__ import annotations

import tomllib
from dataclasses import dataclass, fields
from pathlib import Path


@dataclass
class JointCfg:
    name: str
    serial: str = ""
    min_deg: float = 0.0
    max_deg: float = 90.0
    home_deg: float = 0.0
    stop_deg: float = 0.0      # joint angle when held on the reference hard stop
    gear_ratio: float = 8.0
    direction: int = 1
    speed_dps: float = 45.0
    accel_dps2: float = 90.0
    vel_limit_dps: float = 135.0
    current_limit_a: float = 6.0
    pos_gain: float = 35.0
    vel_gain: float = 0.5
    vel_integrator_gain: float = 2.5
    overload_a: float = 3.5
    overload_s: float = 0.3
    tolerance_deg: float = 0.5
    homing_speed_dps: float = 10.0   # creep speed toward the reference stop
    homing_current_a: float = 2.0    # current cap while creeping toward the stop
    homing_stall_s: float = 0.1      # below half creep speed this long = contact
    homing_push_current_a: float = 1.0  # after contact: same gentle push every time ...
    homing_push_s: float = 1.0          # ... for this long, then zero
    homing_preload_deg: float = 5.0     # push target past contact (keeps the push at the cap)
    homing_breakaway_current_a: float = 2.5  # then a firmer push: a stiff spot gives, a stop doesn't
    homing_breakaway_s: float = 0.3

    def deg_to_turns(self, deg: float) -> float:
        """Drum degrees -> motor turns relative to the zero (before direction)."""
        return deg / 360.0 * self.gear_ratio

    def dps_to_tps(self, dps: float) -> float:
        return dps / 360.0 * self.gear_ratio


@dataclass
class Coupling:
    a: str
    b: str
    min_diff: float
    max_diff: float


@dataclass
class ArmCfg:
    joints: dict[str, JointCfg]
    couplings: list[Coupling]


def load(path: str | Path) -> ArmCfg:
    data = tomllib.loads(Path(path).read_text(encoding="utf-8"))
    defaults = data.get("defaults", {})
    known = {f.name for f in fields(JointCfg)}

    joints: dict[str, JointCfg] = {}
    for name, block in data.get("joints", {}).items():
        merged = {**defaults, **block}
        bad = set(merged) - known
        if bad:
            raise ValueError(f"joint {name}: unknown keys {sorted(bad)}")
        j = JointCfg(name=name, **merged)
        if j.direction not in (1, -1):
            raise ValueError(f"joint {name}: direction must be +1 or -1")
        if not j.min_deg <= j.home_deg <= j.max_deg:
            raise ValueError(f"joint {name}: home_deg outside min/max")
        joints[name] = j
    if not joints:
        raise ValueError("no [joints.*] blocks in config")

    blank = [j.name for j in joints.values() if not j.serial]
    if len(joints) > 1 and blank:
        raise ValueError(f"set serial for {blank}: needed when more than one joint")

    couplings = [Coupling(**c) for c in data.get("couplings", [])]
    for c in couplings:
        for n in (c.a, c.b):
            if n not in joints:
                raise ValueError(f"coupling refers to unknown joint {n}")
    return ArmCfg(joints, couplings)
