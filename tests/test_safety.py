"""Safety paths with fake motors: jam -> motor off, stop() during a move.

    python tests/test_safety.py
"""
import threading

from armctl.config import JointCfg
from armctl.drive import IDLE, SimDrive
from armctl.joint import Joint


def make():
    cfg = JointCfg(name="t", direction=-1, min_deg=5, max_deg=105, home_deg=6)
    j = Joint(cfg, SimDrive(cfg))
    j.zero_here()
    j.enable()
    return j


def test_jam():
    j = make()
    j.drive.stall_at = j.to_turns(20.0)  # obstacle at 20 deg
    r = j.move_to(40.0)
    print("jam  ->", r["result"], "| final", r["final_deg"])
    assert r["result"].startswith("overload"), r
    assert j.drive.state == IDLE


def test_stop_during_move():
    j = make()
    threading.Timer(0.3, j.disable).start()
    r = j.move_to(100.0)
    print("stop ->", r["result"], "| final", r["final_deg"])
    assert r["result"].startswith("stopped"), r
    assert j.drive.state == IDLE and r["final_deg"] < 50


def test_units():
    cfg = JointCfg(name="u", direction=-1, gear_ratio=8, stop_deg=0)
    j = Joint(cfg, SimDrive(cfg))
    j.zero_here()
    # 111.15 drum deg = 2.47 motor turns, in the negative motor direction
    assert abs((j.to_turns(111.15) - j.zero) + 2.47) < 1e-9
    assert abs(j.to_deg(j.to_turns(37.0)) - 37.0) < 1e-9
    print("units ok")


def stand_like():
    # same geometry as the real stand: level = 0, bottom stop +55.9, down = positive
    cfg = JointCfg(name="h", direction=-1, stop_deg=55.9, min_deg=-48.5, max_deg=50.5,
                   home_deg=0.0, homing_speed_dps=40.0)
    return Joint(cfg, SimDrive(cfg))


def test_home():
    j = stand_like()
    j.drive.pos = 0.4
    stop = j.drive.pos - 0.9  # bottom stop 0.9 motor turns (40.5 deg) further down
    j.drive.stall_at = stop
    r = j.home()
    print("home ->", r)
    assert r["result"] == "homed", r
    assert abs(j.to_deg(stop) - 55.9) < 0.05
    assert j.drive.state == IDLE
    assert j.drive.speed_tps == j.cfg.dps_to_tps(j.cfg.speed_dps)  # normal speed restored
    j.drive.stall_at = None
    j.enable()
    m = j.move_to(0.0)
    assert m["result"] == "arrived", m


def test_home_no_stop():
    j = stand_like()
    r = j.home()  # nothing to hit: must give up, not run forever
    print("home, no stop ->", r["result"])
    assert r["result"].startswith("no stop found"), r
    assert j.zero is None and j.drive.state == IDLE


def test_home_stop():
    j = stand_like()
    threading.Timer(0.8, j.disable).start()
    r = j.home()
    print("home, stop() ->", r["result"])
    assert r["result"].startswith("stopped"), r
    assert j.zero is None and j.drive.state == IDLE


def test_home_stiff_spot():
    j = stand_like()
    j.drive.pos = 0.4
    stop = j.drive.pos - 0.9
    j.drive.stall_at = stop
    j.drive.sticky_at = j.drive.pos - 0.4  # catches the 1 A push, gives at 2.5 A
    j.drive.sticky_hold_a = 2.0
    r = j.home()
    print("home, stiff spot ->", r)
    assert r["result"] == "homed" and r["contacts"] == 2, r
    assert abs(r["stop_motor_turns"] - stop) < 1e-6, r


def test_home_catch_near_stop():
    j = stand_like()
    j.drive.pos = 0.4
    stop = j.drive.pos - 0.9
    j.drive.stall_at = stop
    j.drive.sticky_at = stop + 0.0444  # catch 2 deg short of the stop (0.0444 motor turns)
    j.drive.sticky_hold_a = 2.0
    r = j.home()
    print("home, catch 2 deg short ->", r["result"], r.get("stop_motor_turns"))
    assert r["result"] == "homed" and abs(r["stop_motor_turns"] - stop) < 1e-6, r


def test_home_jump_rejected():
    j = stand_like()
    j.drive.pos = 0.4
    j.drive.stall_at = j.drive.pos - 0.9
    assert j.home()["result"] == "homed"
    j.drive.stall_at -= 0.5  # the "stop" moved half a motor turn (23 deg)
    r = j.home()
    print("home, jump ->", r["result"][:60])
    assert r["result"].startswith("REJECTED") and j.zero is None, r
    assert j.home()["result"] == "homed"  # after a check, homing again accepts it


if __name__ == "__main__":
    test_units()
    test_home()
    test_home_no_stop()
    test_home_stop()
    test_home_stiff_spot()
    test_home_catch_near_stop()
    test_home_jump_rejected()
    test_jam()
    test_stop_during_move()
    print("ALL PASSED")
