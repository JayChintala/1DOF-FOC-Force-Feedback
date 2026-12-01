#!/usr/bin/env python3
"""
Read and change moteus controller config over CAN, with every reply checked.

Why not moteus_tool --console / a bare moteus.Stream: on this rig the
diagnostic-stream replies sometimes arrive one behind (a leftover "OK" from
the previous command), so a reply can be matched to the wrong command, and a
failed write is silent. That is how the first `conf write` of id.id was lost
(change_log.md, 2026-11-30). Here the read queue is flushed before every
command and each set/write must answer exactly "OK".

Usage (on the Pi), N = moteus ID (1 or 2), on interface moteusN:
  python3 conf.py N get servo.max_current_A servopos.position_min
  python3 conf.py N set servo.max_current_A=5 servopos.position_min=nan
  python3 conf.py N set ... --write        # also save to flash (conf write)
  python3 conf.py N write                  # save current RAM config

Changing id.id is refused here (it moves the controller to another ID mid-
command); do that by hand, see change_log.md.
CAN-FD without bit-rate switch (1 Mbit/s), as everywhere on this rig.
"""
import argparse
import asyncio
import sys

import moteus

TIMEOUT_S = 3.0


class Conf:
    def __init__(self, mid):
        tr = moteus.PythonCan(interface="socketcan", channel=f"moteus{mid}",
                              fd=True, disable_brs=True)
        self.c = moteus.Controller(id=mid, transport=tr)
        self.s = moteus.Stream(self.c)

    async def cmd(self, text):
        await self.s.flush_read()
        r = await asyncio.wait_for(
            self.s.command(text.encode(), allow_any_response=True), TIMEOUT_S)
        return r.decode().strip()

    async def get(self, key):
        return await self.cmd(f"conf get {key}")

    async def set(self, key, value):
        r = await self.cmd(f"conf set {key} {value}")
        if r != "OK":
            raise RuntimeError(f"conf set {key} {value} -> {r!r}")

    async def write(self):
        r = await self.cmd("conf write")
        if r != "OK":
            raise RuntimeError(f"conf write -> {r!r}")


async def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("id", type=int, choices=(1, 2))
    ap.add_argument("action", choices=("get", "set", "write"))
    ap.add_argument("items", nargs="*", help="keys (get) or key=value (set)")
    ap.add_argument("--write", action="store_true", help="after set: conf write")
    a = ap.parse_args()

    conf = Conf(a.id)
    await conf.cmd("tel stop")                 # no telemetry mixed into replies

    if a.action == "get":
        for k in a.items:
            print(f"{k} = {await conf.get(k)}")
        return

    if a.action == "set":
        pairs = [it.split("=", 1) for it in a.items]
        if any(len(p) != 2 for p in pairs):
            sys.exit("set needs key=value items")
        if any(k == "id.id" for k, _ in pairs):
            sys.exit("refusing to change id.id here; see the docstring")
        for k, v in pairs:
            old = await conf.get(k)
            await conf.set(k, v)
            new = await conf.get(k)
            print(f"{k}: {old} -> {new}")
        if not a.write:
            print("(RAM only; add --write to save to flash)")
            return

    await conf.write()
    print(f"ID {a.id}: conf write OK (saved to flash)")


if __name__ == "__main__":
    asyncio.run(main())
