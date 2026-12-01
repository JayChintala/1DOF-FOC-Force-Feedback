#!/usr/bin/env python3
"""
Plan step 4c: cogging (angle-locked torque) and friction map, both motors.

Both shafts follow a slow position ramp with the controller's own position
loop (onboard PD, config gains): +--revs at --speed, then back -revs. The
torque needed to move at constant speed is cogging(theta) + friction(direction).
Mapped against the RAW encoder angle (register 0x050, absolute within one
rotor revolution, so the map survives power-ups and output re-zeroing):

  binned per direction over --bins bins/rev
  cogging(theta)  = (forward + reverse) / 2
  friction        = (forward - reverse) / 2     (mean over theta: Coulomb at --speed)

Also reports the largest cogging harmonics (cycles/rev). For the mj5208
(12 slots, 14 poles) the cogging fundamental is expected at lcm(12,14) = 84/rev;
anything else is logged as found.

Motion: up to 2 rev each way at 0.125 rev/s, maximum_torque --cap. Keep the
shafts and cables clear. Ends with a stop on both. CAN-FD without BRS.

Usage (on the Pi):  python3 cogging_map.py [--revs 2] [--speed 0.125]
Writes logs/cogging_<stamp>.csv (samples) and .json (binned maps, harmonics).
"""
import argparse
import asyncio
import csv
import json
import time
from pathlib import Path

import numpy as np
import moteus

R = moteus.Register
BUSES = {1: "moteus1", 2: "moteus2"}
ENC_POS = 0x050          # encoder 0 position [rev], absolute within a rotor rev


def make_controller(mid):
    tr = moteus.PythonCan(interface="socketcan", channel=BUSES[mid], fd=True,
                          disable_brs=True)
    return moteus.Controller(id=mid, transport=tr)


async def read_state(c):
    r = await c.custom_query({R.POSITION: moteus.F32, ENC_POS: moteus.F32})
    return r.values[R.POSITION], r.values[ENC_POS]


async def sweep(c, mid, args, rows):
    p0, _ = await read_state(c)
    seg_t = args.revs / args.speed
    t0 = time.perf_counter()
    for direction in (+1, -1):
        start = p0 if direction > 0 else p0 + args.revs
        ts = time.perf_counter()
        while (el := time.perf_counter() - ts) < seg_t:
            target = start + direction * args.speed * el
            r = await c.set_position(position=target, velocity=direction * args.speed,
                                     maximum_torque=args.cap, query=True)
            v = r.values
            if v[R.FAULT]:
                raise RuntimeError(f"ID{mid} fault {v[R.FAULT]}")
            rows.append(dict(motor=mid, dir=direction, t=time.perf_counter() - t0,
                             target=target, pos=v[R.POSITION], vel=v[R.VELOCITY],
                             torque=v[R.TORQUE], mode=v[R.MODE]))
        # brief hold at the end of each leg so the reversal is clean
        ts = time.perf_counter()
        end = start + direction * args.revs
        while time.perf_counter() - ts < 0.5:
            await c.set_position(position=end, velocity=0.0, maximum_torque=args.cap)
    await c.set_stop()
    return p0


def analyse(rows, mid, enc0, p0, bins):
    """Bin torque by encoder angle per direction; return maps and harmonics."""
    out = {}
    maps = {}
    for d in (+1, -1):
        seg = [r for r in rows if r["motor"] == mid and r["dir"] == d]
        seg = seg[len(seg) // 20:]                       # drop the start transient
        pos = np.array([r["pos"] for r in seg])
        tq = np.array([r["torque"] for r in seg])
        ok = ~np.isnan(pos) & ~np.isnan(tq)
        theta = np.mod(enc0 + (pos[ok] - p0), 1.0)       # raw encoder angle [rev]
        idx = np.minimum((theta * bins).astype(int), bins - 1)
        s = np.bincount(idx, weights=tq[ok], minlength=bins)
        n = np.bincount(idx, minlength=bins)
        with np.errstate(invalid="ignore"):
            m = s / n
        maps[d] = (m, n)
    fwd, rev = maps[+1][0], maps[-1][0]
    filled = ~np.isnan(fwd) & ~np.isnan(rev)
    cog = (fwd + rev) / 2
    fric = (fwd - rev) / 2
    cog_f = np.where(filled, cog - np.nanmean(cog), 0.0)
    spec = np.abs(np.fft.rfft(cog_f)) * 2 / bins
    top = np.argsort(spec[1:])[::-1][:10] + 1
    out.update(
        bins=bins, bins_filled=int(filled.sum()),
        cogging_rms_mNm=float(1e3 * np.sqrt(np.nanmean(cog_f[filled] ** 2))),
        cogging_pk2pk_mNm=float(1e3 * (np.nanmax(cog[filled]) - np.nanmin(cog[filled]))),
        friction_mean_mNm=float(1e3 * np.nanmean(fric)),
        friction_std_mNm=float(1e3 * np.nanstd(fric)),
        harmonics=[dict(per_rev=int(k), amp_mNm=float(1e3 * spec[k])) for k in top],
        cogging_map_Nm=[None if np.isnan(x) else float(x) for x in cog],
        friction_map_Nm=[None if np.isnan(x) else float(x) for x in fric],
    )
    return out


async def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--revs", type=float, default=2.0)
    ap.add_argument("--speed", type=float, default=0.125, help="[rev/s]")
    ap.add_argument("--cap", type=float, default=0.1, help="maximum_torque [N*m]")
    ap.add_argument("--bins", type=int, default=2048, help="per rev")
    args = ap.parse_args()

    ctrls = {m: make_controller(m) for m in BUSES}
    rows = {m: [] for m in BUSES}
    starts = {}
    try:
        for c in ctrls.values():
            await c.set_stop()
        for m, c in ctrls.items():
            starts[m] = await read_state(c)             # (position, encoder angle)
        p0s = await asyncio.gather(*(sweep(c, m, args, rows[m]) for m, c in ctrls.items()))
    finally:
        for c in ctrls.values():
            await c.set_stop()

    result = {}
    for (m, (p_start, enc_start)), p0 in zip(starts.items(), p0s):
        # anchor: encoder angle at the sweep start, relative to that position
        result[m] = analyse(rows[m], m, enc_start + (p0 - p_start), p0, args.bins)
        r = result[m]
        print(f"ID{m}: samples {len(rows[m])}, bins filled {r['bins_filled']}/{r['bins']}, "
              f"cogging rms {r['cogging_rms_mNm']:.2f} / pk-pk {r['cogging_pk2pk_mNm']:.2f} mN*m, "
              f"friction {r['friction_mean_mNm']:.2f} ± {r['friction_std_mNm']:.2f} mN*m")
        print("   top harmonics (per rev: mN*m): " + ", ".join(
            f"{h['per_rev']}: {h['amp_mNm']:.2f}" for h in r["harmonics"]))

    out_dir = Path(__file__).resolve().parent.parent / "logs"
    out_dir.mkdir(exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    allrows = rows[1] + rows[2]
    with open(out_dir / f"cogging_{stamp}.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(allrows[0].keys()))
        w.writeheader()
        w.writerows(allrows)
    (out_dir / f"cogging_{stamp}.json").write_text(json.dumps(
        dict(stamp=stamp, args=vars(args), starts=starts, result=result), indent=1))
    print(f"saved logs/cogging_{stamp}.csv/.json")


if __name__ == "__main__":
    asyncio.run(main())
