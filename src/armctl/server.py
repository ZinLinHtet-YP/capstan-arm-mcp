"""armctl MCP server: exposes the capstan joints to Claude as tools.

Run:  armctl-mcp --config arm.toml          (real ODrives over USB)
      armctl-mcp --config arm.toml --sim    (fake motors, no hardware)
stdout is the MCP channel, so this file never print()s; logs go to stderr.
"""
from __future__ import annotations

import argparse
import csv
import logging
import sys
import time
from pathlib import Path

from mcp.server.mcpserver import MCPServer

from . import config
from .drive import DriveError, ODriveDrive, SimDrive
from .joint import Joint

log = logging.getLogger("armctl")

INSTRUCTIONS = """\
You control real capstan-drive robot joints (Group 26K66). A person is next to the hardware.
Rules:
- Angles are joint degrees. Call status before the first move and read limits_deg.
- After every reconnect a joint has no reference. Prefer home: it creeps the joint into its
  reference stop by itself, zeros there, then moves to home_deg. It MOVES the joint, so say
  so and wait for the user's go-ahead (hands clear) before calling it.
- zero_here is the manual fallback. Only call it after the user says the joint is ON its
  reference stop and the motor is off. Never assume this.
- Move in small steps the first time on a joint; say what you will move before moving.
- If a move result is not "arrived", stop, report the result, and do not retry until the
  user has checked the hardware.
- If the user says stop, call stop immediately.
- Finish a session with park.
"""


class Arm:
    def __init__(self, cfg: config.ArmCfg, sim: bool, log_dir: Path):
        drive_cls = SimDrive if sim else ODriveDrive
        self.joints = {n: Joint(c, drive_cls(c)) for n, c in cfg.joints.items()}
        self.couplings = cfg.couplings
        self.sim = sim
        self.log_path = log_dir / "moves.csv"

    def get(self, name: str) -> Joint:
        if name not in self.joints:
            raise DriveError(f"unknown joint '{name}'. Joints: {list(self.joints)}")
        return self.joints[name]

    def pick(self, name: str) -> list[Joint]:
        return list(self.joints.values()) if name in ("", "all") else [self.get(name)]

    def check_couplings(self, name: str, deg: float) -> None:
        for c in self.couplings:
            if name not in (c.a, c.b):
                continue
            other = c.b if name == c.a else c.a
            other_deg = self.get(other).current_deg()
            if other_deg is None:
                raise DriveError(f"{other} has no reference, so the {c.a}-{c.b} limit can't be checked")
            a, b = (deg, other_deg) if name == c.a else (other_deg, deg)
            if not c.min_diff <= a - b <= c.max_diff:
                raise DriveError(
                    f"{c.a}-{c.b} would be {a - b:.1f} deg; allowed {c.min_diff}..{c.max_diff}. "
                    f"Move {other} first."
                )

    def move(self, name: str, deg: float) -> dict:
        j = self.get(name)
        j.check_target(deg)
        self.check_couplings(name, deg)
        rec = j.move_to(deg)
        self._log(rec)
        return rec

    def _log(self, rec: dict) -> None:
        try:
            self.log_path.parent.mkdir(parents=True, exist_ok=True)
            new = not self.log_path.exists()
            with self.log_path.open("a", newline="") as f:
                w = csv.DictWriter(f, fieldnames=["time", "sim", *rec])
                if new:
                    w.writeheader()
                w.writerow({"time": time.strftime("%Y-%m-%d %H:%M:%S"), "sim": self.sim, **rec})
        except OSError as e:
            log.warning("could not write %s: %s", self.log_path, e)


def build(arm: Arm) -> MCPServer:
    server = MCPServer("armctl", instructions=INSTRUCTIONS)

    @server.tool()
    def joints() -> list[dict]:
        """List the configured joints with their limits, home angle and reference stop. Does not touch hardware."""
        return [
            {"joint": n, "limits_deg": [j.cfg.min_deg, j.cfg.max_deg], "home_deg": j.cfg.home_deg,
             "reference_stop_deg": j.cfg.stop_deg, "simulated": arm.sim}
            for n, j in arm.joints.items()
        ]

    @server.tool()
    def status(joint: str = "all") -> list[dict]:
        """Read joint state without moving: on/off, angle (deg), current (A), bus voltage, ODrive errors."""
        out = []
        for j in arm.pick(joint):
            try:
                out.append(j.status())
            except DriveError as e:
                out.append({"joint": j.cfg.name, "error": str(e)})
        return out

    @server.tool()
    def zero_here(joint: str) -> dict:
        """Set the angle reference. ONLY after the user confirms the motor is off and they are
        holding the joint on its reference hard stop. Needed after every ODrive power-up."""
        return arm.get(joint).zero_here()

    @server.tool()
    def home(joint: str) -> dict:
        """Find the reference automatically: creep slowly (current-limited) into the reference
        stop, zero there, then enable and move to home_deg. MOVES the joint: get the user's
        go-ahead first. Works from any starting position; stop() aborts it."""
        j = arm.get(joint)
        rec = {"homing": j.home()}
        if rec["homing"]["result"] == "homed":
            j.enable()
            rec["move"] = arm.move(joint, j.cfg.home_deg)
        return rec

    @server.tool()
    def enable(joint: str) -> dict:
        """Turn the motor on (closed loop). It holds the current angle; nothing moves yet."""
        return arm.get(joint).enable()

    @server.tool()
    def disable(joint: str = "all") -> list[dict]:
        """Turn the motor off (goes limp; a loaded joint may drop)."""
        return [j.disable() for j in arm.pick(joint)]

    @server.tool()
    def stop() -> str:
        """Emergency software stop: every motor off now, aborting any move in progress."""
        msgs = []
        for j in arm.joints.values():
            try:
                j.disable()
            except DriveError as e:
                msgs.append(f"{j.cfg.name}: {e}")
        return "all motors off" + (f" (problems: {msgs})" if msgs else "")

    @server.tool()
    def move(joint: str, deg: float) -> dict:
        """Move a joint to an absolute angle in degrees and wait until it arrives.
        Returns result ('arrived' or the reason it stopped), final angle, error and peak current."""
        return arm.move(joint, deg)

    @server.tool()
    def jog(joint: str, delta_deg: float) -> dict:
        """Move a joint by a relative amount (max 30 deg per call) from where it is holding."""
        if abs(delta_deg) > 30:
            raise DriveError("jog is limited to 30 deg per call; use move for larger moves")
        j = arm.get(joint)
        now = j.current_deg()
        if now is None:
            raise DriveError(f"{joint} has no reference; zero it first")
        return arm.move(joint, round(now + delta_deg, 3))

    @server.tool()
    def park(joint: str = "all") -> list[dict]:
        """Move joint(s) to their home angle, then turn the motor off. Use at the end of a session.
        With 'all', joints are parked in reverse config order (wrist side first)."""
        out = []
        for j in reversed(arm.pick(joint)):
            if j.target_deg is None:
                out.append({"joint": j.cfg.name, "result": "skipped: motor not enabled"})
                continue
            rec = arm.move(j.cfg.name, j.cfg.home_deg)
            if rec["result"] == "arrived":
                j.disable()
            out.append(rec)
        return out

    @server.tool()
    def clear_errors(joint: str) -> dict:
        """Clear ODrive error flags. Only after the cause is understood. Returns fresh status."""
        return arm.get(joint).clear_errors()

    @server.tool()
    def history(last: int = 10) -> dict:
        """Recent move results plus accuracy summary (mean / max absolute error of arrived moves)."""
        recs = [r for j in arm.joints.values() for r in j.history]
        ok = [abs(r["error_deg"]) for r in recs if r["result"] == "arrived"]
        return {
            "moves": len(recs),
            "arrived": len(ok),
            "mean_abs_error_deg": round(sum(ok) / len(ok), 3) if ok else None,
            "max_abs_error_deg": round(max(ok), 3) if ok else None,
            "last": recs[-last:],
            "csv_log": str(arm.log_path),
        }

    return server


def main() -> None:
    ap = argparse.ArgumentParser(prog="armctl-mcp")
    ap.add_argument("--config", default="arm.toml", help="path to arm.toml")
    ap.add_argument("--sim", action="store_true", help="fake motors, no hardware")
    a = ap.parse_args()

    logging.basicConfig(stream=sys.stderr, level=logging.INFO, format="armctl %(levelname)s %(message)s")
    cfg_path = Path(a.config).resolve()
    arm = Arm(config.load(cfg_path), sim=a.sim, log_dir=cfg_path.parent / "logs")
    log.info("config %s, joints %s, sim=%s", cfg_path, list(arm.joints), a.sim)
    build(arm).run("stdio")


if __name__ == "__main__":
    main()
