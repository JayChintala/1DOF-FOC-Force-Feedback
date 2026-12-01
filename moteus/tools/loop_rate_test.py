#!/usr/bin/env python3
"""
Loop-rate gate (plan step 2): how fast can the Pi cycle both moteus controllers?

The P2P law will run on the Pi, so its loop rate and per-cycle delay set how
stiff the bilateral coupling can be (the STM build ran at 1 kHz with ~1 ms
between peers). This measures, for each variant, back-to-back cycles for a
fixed time:

  query     read-only query of each controller (no command)
  current0  current-mode command with d = q = 0 A, plus query (zero torque)

each run two ways:

  seq       motor 1 then motor 2, one after the other
  par       both buses at the same time (asyncio.gather), the way the P2P loop
            will run

Nothing here produces torque. The run always ends with set_stop on both.
Frames are CAN-FD without bit-rate switch (1 Mbit/s throughout).

Usage (on the Pi):
  python3 loop_rate_test.py                  # all variants, 5 s each
  python3 loop_rate_test.py --seconds 10 --rt
Output: a summary table on stdout, and moteus/logs/loop_rate_<stamp>.json
with the full per-cycle timing arrays.
"""
import argparse
import asyncio
import json
import os
import statistics
import time
from pathlib import Path

import moteus

BUSES = {1: "moteus1", 2: "moteus2"}   # moteus ID -> SocketCAN interface


def make_controllers():
    ctrls = {}
    for mid, chan in BUSES.items():
        tr = moteus.PythonCan(interface="socketcan", channel=chan, fd=True,
                              disable_brs=True)
        ctrls[mid] = moteus.Controller(id=mid, transport=tr)
    return ctrls


async def one(c, variant):
    if variant == "query":
        return await c.query()
    # current mode, zero current: no torque, but exercises the command path
    return await c.set_current(d_A=0.0, q_A=0.0, query=True)


async def run_variant(ctrls, variant, how, seconds, timeout_s):
    """Return per-cycle durations [s] and count of missing replies."""
    durs, missing, timeouts = [], {m: 0 for m in ctrls}, 0
    t_end = time.perf_counter() + seconds
    while time.perf_counter() < t_end:
        t0 = time.perf_counter()
        try:
            if how == "par":
                res = await asyncio.wait_for(
                    asyncio.gather(*(one(c, variant) for c in ctrls.values())),
                    timeout_s)
            else:
                res = []
                for c in ctrls.values():
                    res.append(await asyncio.wait_for(one(c, variant), timeout_s))
        except asyncio.TimeoutError:
            timeouts += 1
            continue
        durs.append(time.perf_counter() - t0)
        for mid, r in zip(ctrls, res):
            if r is None:
                missing[mid] += 1
    return durs, missing, timeouts


def pct(xs, p):
    xs = sorted(xs)
    return xs[min(len(xs) - 1, int(round(p / 100 * (len(xs) - 1))))]


async def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seconds", type=float, default=5.0, help="per variant")
    ap.add_argument("--timeout", type=float, default=0.05,
                    help="per-cycle timeout [s]; counted, not fatal")
    ap.add_argument("--rt", action="store_true",
                    help="try SCHED_FIFO 50 (needs sudo or CAP_SYS_NICE)")
    args = ap.parse_args()

    rt = "off"
    if args.rt:
        try:
            os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(50))
            rt = "SCHED_FIFO 50"
        except PermissionError:
            rt = "requested, not permitted"
    cpus = sorted(os.sched_getaffinity(0))

    ctrls = make_controllers()
    for c in ctrls.values():          # also clears any latched fault
        await c.set_stop()

    results = []
    try:
        for variant in ("query", "current0"):
            for how in ("seq", "par"):
                durs, missing, tmo = await run_variant(
                    ctrls, variant, how, args.seconds, args.timeout)
                if not durs:
                    print(f"{variant:9s} {how}: no completed cycles")
                    continue
                r = {
                    "variant": variant, "how": how, "cycles": len(durs),
                    "rate_hz": len(durs) / sum(durs),
                    "p50_ms": 1e3 * statistics.median(durs),
                    "p95_ms": 1e3 * pct(durs, 95),
                    "p99_ms": 1e3 * pct(durs, 99),
                    "max_ms": 1e3 * max(durs),
                    "over_2ms": sum(d > 2e-3 for d in durs),
                    "missing_replies": missing, "timeouts": tmo,
                    "durations_ms": [round(1e3 * d, 4) for d in durs],
                }
                results.append(r)
                print(f"{variant:9s} {how}: {r['rate_hz']:7.1f} Hz  "
                      f"p50 {r['p50_ms']:.3f}  p95 {r['p95_ms']:.3f}  "
                      f"p99 {r['p99_ms']:.3f}  max {r['max_ms']:.3f} ms  "
                      f">2ms {r['over_2ms']}  missing {missing}  timeouts {tmo}",
                      flush=True)
    finally:
        for c in ctrls.values():
            await c.set_stop()

    out_dir = Path(__file__).resolve().parent.parent / "logs"
    out_dir.mkdir(exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    out = out_dir / f"loop_rate_{stamp}.json"
    out.write_text(json.dumps({
        "stamp": stamp, "seconds_per_variant": args.seconds, "rt": rt,
        "cpus": cpus, "buses": BUSES, "brs": False, "results": results,
    }, indent=1))
    print(f"rt: {rt}, cpus: {cpus}\nsaved {out}")


if __name__ == "__main__":
    asyncio.run(main())
