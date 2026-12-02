"""armctl command line: drive the arm and run the test suite with no Claude in the loop.

    python -m armctl.cli                      interactive prompt (recommended)
    python -m armctl.cli home "test 1-10" park   run commands in order, then exit
    python -m armctl.cli --sim                fake motor, for trying it out

It is ONE program that stays open: the reference from `home` lives only while it runs.
Ctrl+C at any time = STOP: motor off immediately (the arm goes limp and may drop).
Close Claude Code / VS Code first (or disable the armctl MCP server): only one program
can talk to the ODrive at a time.
"""
from __future__ import annotations

import argparse
import csv
import random
import shlex
import sys
import time
from pathlib import Path

from . import config
from .drive import DriveError
from .server import Arm

CURRENT_ABORT_A = 3.3   # a test stops if any move peaks above this


class TestAbort(Exception):
    pass


class Cli:
    def __init__(self, arm: Arm, joint: str, log_dir: Path):
        self.arm = arm
        self.name = joint
        self.j = arm.get(joint)
        self.log_dir = log_dir
        self.rows: list[dict] = []   # results of the test being run

    # ------------------------------------------------------------ basic commands
    def status(self) -> None:
        s = self.j.status()
        ang = "not zeroed (run: home)" if s["angle_deg"] is None else f"{s['angle_deg']:.2f} deg"
        print(f"  {s['joint']}: {s['state']}, angle {ang}, current {s['current_a']} A, "
              f"{s['vbus_v']} V, limits {s['limits_deg'][0]}..{s['limits_deg'][1]} deg, "
              f"errors {s['errors'] or 'none'}")

    def home(self) -> dict:
        print("  homing: creeping into the bottom stop, then to level ...")
        h = self.j.home()
        print(f"  {h['result']}  (travel {h['travel_deg']} deg, {h['time_s']} s, "
              f"peak {h['peak_current_a']} A, contacts {h['contacts']})")
        if h["result"] != "homed":
            raise DriveError("homing failed; motor is OFF. Check the arm, then try home again.")
        self.j.enable()
        m = self.move(self.j.cfg.home_deg, quiet=True)
        print(f"  at level: {m['final_deg']:.3f} deg")
        return h

    def move(self, deg: float, quiet: bool = False) -> dict:
        self._ready()
        r = self.arm.move(self.name, deg)
        if not quiet:
            print(f"  {r['result']}: {r['final_deg']:.3f} deg (error {r['error_deg']:+.3f}), "
                  f"{r['time_s']} s, peak {r['peak_current_a']} A")
        if r["result"] != "arrived":
            raise DriveError(f"move did not arrive: {r['result']}. Check the hardware.")
        return r

    def jog(self, delta: float) -> dict:
        now = self.j.current_deg()
        if now is None:
            raise DriveError("no reference: run home first")
        return self.move(round(now + delta, 3))

    def park(self) -> None:
        if self.j.target_deg is None:
            print("  motor already off")
            return
        self.move(self.j.cfg.home_deg, quiet=True)
        self.j.disable()
        print("  parked at level, motor OFF")

    def stop(self) -> None:
        for j in self.arm.joints.values():
            try:
                j.disable()
            except DriveError:
                pass
        print("  STOP: motor OFF")

    def _ready(self) -> None:
        if self.j.zero is None:
            raise DriveError("no reference: run home first")
        if self.j.target_deg is None:
            self.j.enable()

    # ------------------------------------------------------------ tests
    def t(self, test: int, label: str, deg: float) -> dict:
        r = self.move(deg, quiet=True)
        self.rows.append({"test": test, "step": label, **r})
        flag = "  <-- HIGH CURRENT" if r["peak_current_a"] > 3.0 else ""
        print(f"    {label:<22} {r['final_deg']:9.3f} deg  err {r['error_deg']:+.3f}  "
              f"{r['time_s']:5.2f} s  {r['peak_current_a']:4.2f} A{flag}")
        if r["peak_current_a"] > CURRENT_ABORT_A:
            raise TestAbort(f"peak current {r['peak_current_a']} A > {CURRENT_ABORT_A} A")
        return r

    def run_tests(self, which: list[int]) -> None:
        self._ready()
        stamp = time.strftime("%Y%m%d-%H%M%S")
        self.rows = []
        try:
            for n in which:
                fn = getattr(self, f"test{n}", None)
                if fn is None:
                    print(f"  no test {n} (tests are 1-10)")
                    continue
                print(f"\n== Test {n}: {fn.__doc__}")
                fn()
            print("\nALL REQUESTED TESTS PASSED")
        except TestAbort as e:
            print(f"\nTEST STOPPED: {e}. Arm is holding where it is; check the hardware.")
        finally:
            self._save(stamp)

    def _save(self, stamp: str) -> None:
        if not self.rows:
            return
        self.log_dir.mkdir(parents=True, exist_ok=True)
        path = self.log_dir / f"tests-{stamp}.csv"
        keys = sorted({k for r in self.rows for k in r}, key=lambda k: (k not in ("test", "step"), k))
        with path.open("w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=keys)
            w.writeheader()
            w.writerows(self.rows)
        print(f"  results saved: {path}")

    @staticmethod
    def _spread(vals: list[float]) -> float:
        return max(vals) - min(vals)

    def test1(self):
        """homing repeatability (5 homes from different starts)"""
        c = self.j.cfg
        stops = []
        for i, start in enumerate([None, 0.0, 0.0, -20.0, -20.0], 1):
            if start is not None:
                self.move(start, quiet=True)
            h = self.home()
            stops.append(h["stop_motor_turns"])
            self.rows.append({"test": 1, "step": f"home {i}", **h})
        spread = self._spread(stops) / c.gear_ratio * 360.0
        print(f"    stop positions (motor turns): {stops}")
        print(f"    spread: {spread:.2f} deg")

    def test2(self):
        """position accuracy (6 targets)"""
        errs = [abs(self.t(2, f"to {d}", d)["error_deg"]) for d in (-20, -10, 0, 20, 40, 50)]
        print(f"    largest error: {max(errs):.3f} deg")

    def test3(self):
        """repeatability (5 round trips 0 <-> 40)"""
        self.t(3, "start 0", 0)
        a, b = [], []
        for i in range(1, 6):
            a.append(self.t(3, f"trip {i} to 40", 40)["final_deg"])
            b.append(self.t(3, f"trip {i} to 0", 0)["final_deg"])
        print(f"    spread at 40: {self._spread(a):.3f} deg, at 0: {self._spread(b):.3f} deg")

    def test4(self):
        """speed and current (-20 <-> 50, twice)"""
        for i, d in enumerate((-20, 50, -20, 50), 1):
            self.t(4, f"move {i} to {d}", d)

    def test5(self):
        """holding at 40 deg for 30 s"""
        self.t(5, "to 40", 40)
        for s in (0, 10, 20, 30):
            if s:
                time.sleep(10)
            st = self.j.status()
            self.rows.append({"test": 5, "step": f"hold {s}s", "final_deg": st["angle_deg"],
                              "peak_current_a": st["current_a"]})
            print(f"    hold {s:>2} s: {st['angle_deg']:.2f} deg, {st['current_a']} A")

    def test6(self):
        """small steps (10, 5, 2, 1, 0.5, 0.2, 0.1 deg)"""
        prev = self.t(6, "start 0", 0)["final_deg"]
        target = 0.0
        for step in (10, 5, 2, 1, 0.5, 0.2, 0.1):
            target = round(target + step, 3)
            now = self.t(6, f"step {step}", target)["final_deg"]
            print(f"      moved {now - prev:.3f} deg for a {step} deg step")
            prev = now

    def test7(self):
        """approach direction (20 deg from above and below, 3x)"""
        down, up = [], []
        for i in range(1, 4):
            self.t(7, f"set 10 ({i})", 10)
            down.append(self.t(7, f"to 20 from 10 ({i})", 20)["final_deg"])
            self.t(7, f"set 30 ({i})", 30)
            up.append(self.t(7, f"to 20 from 30 ({i})", 20)["final_deg"])
        diff = sum(up) / 3 - sum(down) / 3
        print(f"    from 10: avg {sum(down) / 3:.3f}, from 30: avg {sum(up) / 3:.3f}, difference {diff:+.3f} deg")

    def test8(self):
        """random sequence (15 targets, seed 2026)"""
        rnd = random.Random(2026)
        errs = []
        for i in range(15):
            d = round(rnd.uniform(-20, 50), 1)
            errs.append(abs(self.t(8, f"{i + 1}: to {d}", d)["error_deg"]))
        print(f"    average error {sum(errs) / len(errs):.3f} deg, largest {max(errs):.3f} deg")

    def test9(self):
        """distance vs time (70, 40, 20, 10, 5 deg moves)"""
        self.t(9, "start -17", -17)
        for d, dist in ((53, 70), (13, 40), (33, 20), (43, 10), (48, 5)):
            self.t(9, f"{dist} deg move", d)

    def test10(self):
        """endurance (20 cycles 0 <-> 30)"""
        self.t(10, "start 0", 0)
        a, b = [], []
        for i in range(1, 21):
            a.append(self.t(10, f"cycle {i} to 30", 30)["final_deg"])
            b.append(self.t(10, f"cycle {i} to 0", 0)["final_deg"])
        print(f"    at 30: {min(a):.3f}..{max(a):.3f} deg, at 0: {min(b):.3f}..{max(b):.3f} deg")

    # ------------------------------------------------------------ command dispatch
    def run(self, line: str) -> bool:
        """Run one command line. Returns False on quit."""
        parts = shlex.split(line)
        if not parts:
            return True
        cmd, args = parts[0].lower(), parts[1:]
        if cmd in ("quit", "exit", "q"):
            return False
        if cmd == "help":
            print(HELP)
        elif cmd == "status":
            self.status()
        elif cmd == "home":
            self.home()
        elif cmd == "move" and len(args) == 1:
            self.move(float(args[0]))
        elif cmd == "jog" and len(args) == 1:
            self.jog(float(args[0]))
        elif cmd == "park":
            self.park()
        elif cmd in ("stop", "off", "disable"):
            self.stop()
        elif cmd == "test" and args:
            self.run_tests(parse_tests(args))
        else:
            print(f"  unknown command: {line!r}. Type help.")
        return True


def parse_tests(args: list[str]) -> list[int]:
    out: list[int] = []
    for a in " ".join(args).replace(",", " ").split():
        if a == "all":
            out += list(range(1, 11))
        elif "-" in a:
            lo, hi = a.split("-")
            out += list(range(int(lo), int(hi) + 1))
        else:
            out.append(int(a))
    return out


HELP = """\
  status           read angle, current, errors (nothing moves)
  home             find the bottom stop by itself, then go to level (do this first)
  move <deg>       go to an angle   (0 = level, + = down, - = up)
  jog <deg>        move by an amount, e.g. jog -5
  park             go to level, then motor off (do this before unplugging)
  stop             motor off now (the arm goes limp)
  test <list>      run tests, e.g. test 1-10, test 3, test 2,4,6, test all
  quit             park (if the motor is on) and exit
  Ctrl+C           STOP at any time: motor off immediately"""


def main() -> None:
    ap = argparse.ArgumentParser(prog="armctl", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("commands", nargs="*", help='commands to run in order, e.g. home "test 1-10" park')
    ap.add_argument("--config", default="arm.toml")
    ap.add_argument("--joint", default=None, help="joint name (default: the first in the config)")
    ap.add_argument("--sim", action="store_true", help="fake motor, no hardware")
    a = ap.parse_args()

    cfg_path = Path(a.config).resolve()
    cfg = config.load(cfg_path)
    arm = Arm(cfg, sim=a.sim, log_dir=cfg_path.parent / "logs")
    joint = a.joint or next(iter(cfg.joints))
    cli = Cli(arm, joint, cfg_path.parent / "logs")
    if a.sim:  # give the fake motor a bottom stop 40 deg away so `home` has something to find
        jc = cli.j.cfg
        toward = 1 if jc.stop_deg >= jc.max_deg else -1
        cli.j.drive.stall_at = cli.j.drive.pos + jc.direction * toward * jc.deg_to_turns(40.0)
    print(f"armctl: joint '{joint}'{' (SIMULATED)' if a.sim else ''}. Type help. Ctrl+C = STOP.")

    lines = iter(a.commands) if a.commands else None
    try:
        while True:
            try:
                if lines is not None:
                    line = next(lines, None)
                    if line is None:
                        break
                    print(f"armctl> {line}")
                else:
                    line = input("armctl> ")
                if not cli.run(line):
                    break
            except KeyboardInterrupt:
                print()
                cli.stop()
                if lines is not None:
                    break
            except EOFError:
                break
            except (DriveError, ValueError) as e:
                print(f"  ERROR: {e}")
                if lines is not None:
                    break
    finally:
        try:
            if cli.j.target_deg is not None:
                print("  exiting: parking first")
                cli.park()
        except (DriveError, KeyboardInterrupt):
            cli.stop()


if __name__ == "__main__":
    sys.exit(main())
