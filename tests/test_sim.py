"""End-to-end test with fake motors: starts the real MCP server over stdio
(exactly how Claude Code starts it) and runs a full session.

    python tests/test_sim.py
"""
import asyncio
import json
import sys
import tempfile
from pathlib import Path

from mcp import Client, StdioServerParameters

ROOT = Path(__file__).resolve().parents[1]

ARM3 = """
[defaults]
gear_ratio = 8.0
direction = -1
speed_dps = 90.0
accel_dps2 = 180.0
[joints.J1]
serial = "A"
stop_deg = -87.0
min_deg = -85.0
max_deg = 85.0
home_deg = 0.0
[joints.J2]
serial = "B"
stop_deg = 112.0
min_deg = 0.0
max_deg = 110.0
home_deg = 80.0
[joints.J3]
serial = "C"
stop_deg = 32.0
min_deg = -95.0
max_deg = 30.0
home_deg = -10.0
[[couplings]]
a = "J3"
b = "J2"
min_diff = -125.0
max_diff = -28.0
"""


def text(res):
    return "\n".join(getattr(c, "text", "") for c in res.content)


async def call(client, tool, ok=True, **args):
    res = await client.call_tool(tool, args)
    err = res.is_error
    body = text(res)
    tag = "ERR" if err else "ok "
    print(f"  {tag} {tool}({args}) -> {body[:150].replace(chr(10), ' ')}")
    assert bool(err) != ok, f"{tool} expected {'success' if ok else 'error'}: {body}"
    if res.structured_content:
        sc = res.structured_content
        return sc.get("result", sc)
    try:
        return json.loads(body)
    except json.JSONDecodeError:
        return body


def server(cfg):
    return StdioServerParameters(
        command=sys.executable,
        args=["-m", "armctl.server", "--config", str(cfg), "--sim"],
    )


async def stand_session():
    print("== test stand (arm.toml) ==")
    async with Client(server(ROOT / "arm.toml")) as c:
        tools = sorted(t.name for t in (await c.list_tools()).tools)
        print("  tools:", tools)
        await call(c, "status")
        await call(c, "enable", ok=False, joint="stand")       # refuses: no reference
        await call(c, "move", ok=False, joint="stand", deg=30)
        await call(c, "zero_here", joint="stand")
        await call(c, "move", ok=False, joint="stand", deg=30)  # refuses: not enabled
        await call(c, "enable", joint="stand")
        await call(c, "move", ok=False, joint="stand", deg=200)  # outside limits
        r = await call(c, "move", joint="stand", deg=30)
        assert r["result"] == "arrived" and abs(r["error_deg"]) < 0.5, r
        for _ in range(3):
            await call(c, "jog", joint="stand", delta_deg=1)
        await call(c, "jog", ok=False, joint="stand", delta_deg=45)
        h = await call(c, "history")
        assert h["arrived"] == 4, h
        p = await call(c, "park")
        assert p[0]["result"] == "arrived"
        s = await call(c, "status", joint="stand")
        assert s[0]["state"] == "IDLE", s


async def arm_session(tmp):
    print("== 3-joint arm with elbow coupling ==")
    cfg = Path(tmp) / "arm3.toml"
    cfg.write_text(ARM3)
    async with Client(server(cfg)) as c:
        for j in ("J1", "J2", "J3"):
            await call(c, "zero_here", joint=j)
            await call(c, "enable", joint=j)
        # after zeroing: J2 = 112, J3 = 32  ->  J3-J2 = -80 (allowed -125..-28)
        await call(c, "move", joint="J2", deg=80)             # J3-J2 = -48  ok
        await call(c, "move", ok=False, joint="J3", deg=-50)  # -130 -> refused
        await call(c, "move", joint="J3", deg=-10)            # -90  ok
        await call(c, "move", ok=False, joint="J2", deg=10)   # -20  -> refused
        await call(c, "move", joint="J1", deg=45)
        await call(c, "park")
        s = await call(c, "status")
        assert all(x["state"] == "IDLE" for x in s), s
        await call(c, "enable", joint="J2")
        await call(c, "stop")
        s = await call(c, "status")
        assert all(x["state"] == "IDLE" for x in s), s


async def main():
    with tempfile.TemporaryDirectory() as tmp:
        await stand_session()
        await arm_session(tmp)
    print("ALL PASSED")


if __name__ == "__main__":
    asyncio.run(main())
