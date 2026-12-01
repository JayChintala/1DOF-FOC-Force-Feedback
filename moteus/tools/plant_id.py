#!/usr/bin/env python3
"""
Plan step 4a + 4b: torque-path check and plant identification, per motor.

Each trial, from rest:
  phase 1  torque +s*tau until |velocity| reaches --vmax (or --tmax elapses)
  phase 2  torque -s*tau for the same duration (brings the shaft back near rest)
  then     zero torque, settle
Both phases move the same way, so Coulomb friction opposes motion in both:
  J*a1 = +s*tau - s*Fc      J*a2 = -s*tau - s*Fc
  =>  J = 2*s*tau / (a1 - a2)        Fc = -J*(a1 + a2) / (2*s)
a1, a2 come from a quadratic fit of position over each phase (the first
--skip-ms of each phase is dropped: current-loop rise and command latency).

4a: every trial is run in BOTH command paths, alternating:
  pos  position mode, position=NaN, kp_scale=kd_scale=ilimit_scale=0,
       feedforward_torque=tau, maximum_torque=--cap   (the P2P path; has watchdog)
  cur  current mode, q_A = tau/Kt, d_A = 0
and the measured q current, torque register and fitted acceleration are
compared. If they agree, position mode adds nothing to the torque path.

Outputs G = 1/J [rev/s^2 per N*m] and Fc [N*m] per motor and per path.
Torques are small (default 20/30/40 mN*m; below ~15 mN*m the shaft does not break away); velocity stays under --vmax.
Everything ends with a stop command. CAN-FD without BRS (1 Mbit/s).

Usage (on the Pi):
  python3 plant_id.py                    # both motors, defaults
  python3 plant_id.py --ids 1 --levels 0.01 --reps 2
Writes logs/plant_id_<stamp>.csv (every sample) and .json (fits + summary).
"""
import argparse
import asyncio
import csv
import json
import math
import time
from pathlib import Path

import numpy as np
import moteus

R = moteus.Register
BUSES = {1: "moteus1", 2: "moteus2"}
KT = {1: 0.02650, 2: 0.02693}     # N*m/A, measured 2026-11-30 (change_log step 3)


def make_controller(mid):
    qr = moteus.QueryResolution()
    qr.position = moteus.F32
    qr.velocity = moteus.F32
    qr.torque = moteus.F32
    qr.q_current = moteus.F32
    tr = moteus.PythonCan(interface="socketcan", channel=BUSES[mid], fd=True,
                          disable_brs=True)
    return moteus.Controller(id=mid, transport=tr, query_resolution=qr)


async def command(c, path, mid, tau, cap):
    if path == "pos":
        return await c.set_position(
            position=math.nan, velocity=0.0, kp_scale=0.0, kd_scale=0.0,
            ilimit_scale=0.0, feedforward_torque=tau, maximum_torque=cap,
            query=True)
    return await c.set_current(q_A=tau / KT[mid], d_A=0.0, query=True)


async def trial(c, mid, path, tau, sign, args, rows, trial_no):
    """One +tau / -tau trial. Appends samples to rows. Returns phase-1 length."""
    t0 = time.perf_counter()

    async def sample(phase, cmd_tau):
        r = await command(c, path, mid, cmd_tau, args.cap)
        v = r.values
        row = dict(trial=trial_no, motor=mid, path=path, tau_level=tau,
                   sign=sign, phase=phase, t=time.perf_counter() - t0,
                   cmd_tau=cmd_tau, mode=v[R.MODE], fault=v[R.FAULT],
                   pos=v[R.POSITION], vel=v[R.VELOCITY], torque=v[R.TORQUE],
                   q_A=v[R.Q_CURRENT])
        rows.append(row)
        return row

    # phase 1
    ts = time.perf_counter()
    while True:
        row = await sample(1, sign * tau)
        if row["fault"]:
            raise RuntimeError(f"fault {row['fault']} in phase 1")
        dt = time.perf_counter() - ts
        if abs(row["vel"]) >= args.vmax or dt >= args.tmax:
            break
    t1 = time.perf_counter() - ts
    # phase 2, same duration
    ts = time.perf_counter()
    while time.perf_counter() - ts < t1:
        row = await sample(2, -sign * tau)
        if row["fault"]:
            raise RuntimeError(f"fault {row['fault']} in phase 2")
    # settle at zero torque in the same path, then stop
    ts = time.perf_counter()
    while time.perf_counter() - ts < args.settle:
        await sample(3, 0.0)
    await c.set_stop()
    return t1


def fit_accel(rows, phase, skip_s):
    seg = [r for r in rows if r["phase"] == phase]
    if not seg:
        return None, 0
    t_start = seg[0]["t"]
    seg = [r for r in seg if r["t"] - t_start >= skip_s]
    if len(seg) < 6:
        return None, len(seg)
    t = np.array([r["t"] for r in seg])
    p = np.array([r["pos"] for r in seg])
    ok = ~np.isnan(p)
    t, p = t[ok], p[ok]
    a2 = np.polyfit(t - t[0], p, 2)[0]
    return 2.0 * a2, len(seg)                   # rev/s^2


async def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ids", type=int, nargs="+", default=[1, 2])
    ap.add_argument("--levels", type=float, nargs="+", default=[0.02, 0.03, 0.04],
                    help="torque levels [N*m]")
    ap.add_argument("--reps", type=int, default=3, help="per level, sign and path")
    ap.add_argument("--vmax", type=float, default=3.0, help="end phase 1 at [rev/s]")
    ap.add_argument("--tmax", type=float, default=0.25, help="max phase 1 [s]")
    ap.add_argument("--skip-ms", type=float, default=10.0)
    ap.add_argument("--settle", type=float, default=0.4, help="[s] at 0 torque")
    ap.add_argument("--cap", type=float, default=0.05, help="maximum_torque [N*m]")
    args = ap.parse_args()
    if max(args.levels) > args.cap:
        raise SystemExit("a level exceeds --cap")

    rows, fits = [], []
    ctrls = {m: make_controller(m) for m in args.ids}
    trial_no = 0
    try:
        for mid, c in ctrls.items():
            await c.set_stop()
            for tau in args.levels:
                for rep in range(args.reps):
                    for sign in (+1, -1):
                        for path in (("pos", "cur") if rep % 2 == 0 else ("cur", "pos")):
                            trial_no += 1
                            mine = []
                            t1 = await trial(c, mid, path, tau, sign, args, mine, trial_no)
                            rows += mine
                            a1, n1 = fit_accel(mine, 1, args.skip_ms / 1e3)
                            a2, n2 = fit_accel(mine, 2, args.skip_ms / 1e3)
                            ph1 = [r for r in mine if r["phase"] == 1]
                            ph1 = ph1[len(ph1) // 10:]          # drop the current-loop rise
                            f = dict(trial=trial_no, motor=mid, path=path, tau=tau,
                                     sign=sign, t1=t1, n1=n1, n2=n2, a1=a1, a2=a2,
                                     q_A_mean=float(np.nanmean([r["q_A"] for r in ph1])),
                                     torque_mean=float(np.nanmean([r["torque"] for r in ph1])),
                                     n_nan=int(sum(math.isnan(r["q_A"]) for r in mine)),
                                     vpeak=max(abs(r["vel"]) for r in mine))
                            if a1 is not None and a2 is not None and a1 != a2:
                                J_rev = 2 * sign * tau / (a1 - a2)       # N*m per rev/s^2
                                f["G_rev"] = 1.0 / J_rev                  # rev/s^2 per N*m
                                f["Fc"] = -J_rev * (a1 + a2) / (2 * sign)
                            fits.append(f)
                            print(f"#{trial_no:3d} ID{mid} {path} tau={sign*tau:+.3f} "
                                  f"t1={1e3*t1:5.1f}ms n={n1}/{n2} "
                                  f"a1={a1 if a1 is None else round(a1,1)} "
                                  f"a2={a2 if a2 is None else round(a2,1)} rev/s2  "
                                  f"q={f['q_A_mean']:+.3f}A tq={f['torque_mean']:+.4f} "
                                  f"G={f.get('G_rev', float('nan')):.0f} "
                                  f"Fc={1e3*f.get('Fc', float('nan')):.2f}mNm "
                                  f"vpk={f['vpeak']:.2f} nan={f['n_nan']}", flush=True)
    finally:
        for c in ctrls.values():
            await c.set_stop()

    # summary per motor and path
    summary = {}
    for mid in args.ids:
        for path in ("pos", "cur"):
            fs = [f for f in fits if f["motor"] == mid and f["path"] == path and "G_rev" in f]
            if not fs:
                continue
            G = np.array([f["G_rev"] for f in fs])
            Fc = np.array([f["Fc"] for f in fs])
            qratio = np.array([f["q_A_mean"] * KT[mid] / (f["sign"] * f["tau"]) for f in fs])
            summary[f"{mid}_{path}"] = dict(
                n=len(fs), G_rev_median=float(np.median(G)), G_rev_std=float(np.std(G)),
                J_kgm2=float(1 / np.median(G) / (2 * math.pi)),
                Fc_mNm_median=float(1e3 * np.median(Fc)), Fc_mNm_std=float(1e3 * np.std(Fc)),
                q_over_cmd_median=float(np.median(qratio)))
    print("\nsummary:")
    for k, s in summary.items():
        print(f"  ID{k}: G {s['G_rev_median']:.0f} ± {s['G_rev_std']:.0f} rev/s^2 per N*m "
              f"(J {s['J_kgm2']:.3e} kg*m^2), Fc {s['Fc_mNm_median']:.2f} ± "
              f"{s['Fc_mNm_std']:.2f} mN*m, measured q / commanded {s['q_over_cmd_median']:.3f} "
              f"(n={s['n']})")

    out_dir = Path(__file__).resolve().parent.parent / "logs"
    out_dir.mkdir(exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    with open(out_dir / f"plant_id_{stamp}.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    (out_dir / f"plant_id_{stamp}.json").write_text(json.dumps(
        dict(stamp=stamp, args=vars(args), kt=KT, fits=fits, summary=summary), indent=1))
    print(f"saved logs/plant_id_{stamp}.csv/.json")


if __name__ == "__main__":
    asyncio.run(main())
