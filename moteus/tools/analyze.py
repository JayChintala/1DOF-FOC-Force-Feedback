#!/usr/bin/env python3
"""
Analyse p2p_moteus.py logs (CSV + JSON next to it). The moteus counterpart
of the STM rig's p2p_ab.py / p2p_compare.py / p2p_feel.py, in SI units.

Run on the Pi from moteus/ (or anywhere with numpy):
  python3 tools/analyze.py logs/p2p_..._<stamp>.csv [more.csv ...]
  python3 tools/analyze.py --rest logs/*KF100*.csv     # hands-off runs: tone table only

What it reports, per run (each part only where the run has the motion for it):

  rest     command ripple hands-off: rms and peak frequency of cmd1/cmd2,
           split into common mode (cmd1+cmd2)/2 and differential (cmd1-cmd2)/2,
           above a 25-sample moving average (so slow drift is not counted)
  feel     motor 2 is the handle (motor 1 touches nothing). Fit of the hand
           torque the observer sees, f2 = J_felt*a2 + Fc_felt*sign(v2):
           felt inertia (kg*m^2, and x the handle's own rotor) and felt
           friction (mN*m). Prediction for J_felt: 2/Kf (common mode only).
           a2 and v2 pass through the same first-order filter as the observer
           (cutoff g), so the fit is not biased by the observer's lag.
  lag      motor 1 behind motor 2 in free motion (cross-correlation of
           velocities), ms
  holds    spans >= 0.5 s with |f1| > 10 mN*m and both shafts nearly still:
           force matching |f1 + f2| / |f1| (median) and drift of |f1| (mN*m/s)
  ripple   angle-locked speed ripple of the hand-turned shaft (slow_1 /
           slow_2 phases of --guide ab): rms of the angle-binned speed about
           its mean, % of mean speed; needs >= 95 % of 64 bins covered

The STM rig's numbers for the same metrics are in Peer_to_Peer/testing.md
(2026-11-22); `compare` prints them next to these, as ratios to each rig's
own handle rotor where units differ.
"""
import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import rig  # noqa: E402

HOLD_F = 0.010          # N*m
HOLD_V = 0.05           # rev/s
HOLD_MIN_S = 0.5
FEEL_V_MIN = 0.05       # rev/s, samples slower than this are left out of the fit
RIPPLE_BINS = 64

# STM rig, 2026-11-22 (testing.md), as multiples of its handle (B) rotor
# inertia. P2P Kf 50: measured 214 vs predicted 225 (= A's rotor, 2.14x B's).
_A_OVER_B = 8.98 / 4.19            # STM rotor inertias (TEST_LOG 2026-11-23)
STM = dict(p2p_felt_x_rotor=214 / 225 * _A_OVER_B,
           teleop_felt_x_rotor=(47 / 225 * _A_OVER_B, 69 / 225 * _A_OVER_B),
           holds_match_pct=(0.6, 5.9), tap_rise_ms=dict(p2p=40.6, teleop=4.0))


def load(path):
    path = Path(path)
    with open(path, newline="") as fh:
        rd = csv.reader(fh)
        head = next(rd)
        cols = {h: [] for h in head}
        for row in rd:
            for h, v in zip(head, row):
                cols[h].append(v)
    d = {h: (np.array(v) if h == "phase" else np.array(v, dtype=float)) for h, v in cols.items()}
    js = path.with_suffix(".json")
    meta = json.loads(js.read_text()) if js.exists() else {}
    return d, meta


def hp(x, n=25):
    return x - np.convolve(x, np.ones(n) / n, "same")


def lowpass(x, t, wc):
    """First-order low-pass, cutoff wc [rad/s], same discrete form as the DOB."""
    y = np.empty_like(x)
    y[0] = x[0]
    for i in range(1, len(x)):
        a = min(1.0, wc * (t[i] - t[i - 1]))
        y[i] = y[i - 1] + a * (x[i] - y[i - 1])
    return y


def peak_hz(x, fs):
    w = np.hanning(len(x))
    s = np.abs(np.fft.rfft((x - x.mean()) * w))
    f = np.fft.rfftfreq(len(x), 1 / fs)
    j = np.argmax(s[2:]) + 2
    return f[j]


def rest(d, fs):
    c1, c2 = d["cmd1"], d["cmd2"]
    out = {}
    for name, x in (("cmd1", c1), ("cmd2", c2), ("common", (c1 + c2) / 2), ("diff", (c1 - c2) / 2)):
        h = hp(x)[25:-25]
        out[name] = dict(rms_mNm=1e3 * float(np.std(h)), peak_hz=float(peak_hz(h, fs)))
    out["gap_rms_mrev"] = 1e3 * float(np.std(d["gap"]))
    out["motion_mrev"] = 1e3 * float(max(np.ptp(d["x1"]), np.ptp(d["x2"])))
    return out


def mask_phase(d, names):
    if "phase" not in d or not any(d["phase"]):
        return np.ones(len(d["t_s"]), bool)
    return np.isin(d["phase"], names)


def feel(d, meta, m):
    t = d["t_s"]
    g = meta.get("args", {}).get("dob_g", 80.0)
    v = d["v2"]
    a = np.gradient(v, t)
    vf, af = lowpass(v, t, g), lowpass(a, t, g)
    f = d["f2"]
    sel = m & (np.abs(vf) > FEEL_V_MIN)
    if sel.sum() < 200:
        return None
    A = np.column_stack([af[sel], np.sign(vf[sel])])
    (J_rev, Fc), *_ = np.linalg.lstsq(A, f[sel], rcond=None)
    pred = f[sel] - A @ np.array([J_rev, Fc])
    r2 = 1 - np.var(pred) / np.var(f[sel])
    J = J_rev / (2 * math.pi)                         # N*m per rad/s^2 = kg*m^2
    J_handle = 1 / (2 * math.pi * rig.G[2])
    kf = meta.get("gains", {}).get("kf")
    out = dict(J_felt_kgm2=J, J_felt_x_rotor=J / J_handle, Fc_felt_mNm=1e3 * Fc, r2=r2,
               samples=int(sel.sum()), v_rms=float(np.sqrt(np.mean(v[m] ** 2))),
               a_rms=float(np.sqrt(np.mean(af[m] ** 2))))
    if kf:
        out["J_pred_x_rotor"] = (2 / kf) / (2 * math.pi) / J_handle
    return out


def lag(d, m, fs):
    v1, v2 = d["v1"][m], d["v2"][m]
    if len(v1) < 500 or np.std(v2) < 0.1:
        return None
    n = int(0.05 * fs)
    v1, v2 = v1 - v1.mean(), v2 - v2.mean()
    cc = [np.dot(v1[k:], v2[:len(v2) - k]) for k in range(n)]
    return 1e3 * int(np.argmax(cc)) / fs


def holds(d, fs):
    still = (np.abs(d["v1"]) < HOLD_V) & (np.abs(d["v2"]) < HOLD_V)
    on = (np.abs(d["f1"]) > HOLD_F) & still
    spans, i, n = [], 0, len(on)
    while i < n:
        if on[i]:
            j = i
            while j < n and on[j]:
                j += 1
            if (j - i) / fs >= HOLD_MIN_S:
                spans.append((i, j))
            i = j
        else:
            i += 1
    out = []
    for i, j in spans:
        f1, f2, t = d["f1"][i:j], d["f2"][i:j], d["t_s"][i:j]
        match = np.median(np.abs(f1 + f2) / np.abs(f1)) * 100
        slope = np.polyfit(t, np.abs(f1), 1)[0]
        sat = np.mean(np.maximum(np.abs(d["cmd1"][i:j]), np.abs(d["cmd2"][i:j]))
                      >= 0.999 * np.max(np.abs(d["cmd1"])))
        out.append(dict(t0=float(t[0]), s=float(t[-1] - t[0]), f1_mNm=1e3 * float(np.median(np.abs(f1))),
                        match_pct=float(match), slope_mNm_s=1e3 * float(slope), sat_pct=100 * float(sat)))
    return out


def ripple(d, m, k):
    th, v = d[f"th{k}"][m], d[f"v{k}"][m]
    res = []
    for sgn in (1, -1):
        s = (np.sign(v) == sgn) & (np.abs(v) > 0.05)
        if s.sum() < 500:
            continue
        b = (np.floor(th[s] % 1.0 * RIPPLE_BINS)).astype(int)
        cnt = np.bincount(b, minlength=RIPPLE_BINS)
        cover = np.mean(cnt >= 5)
        if cover < 0.95:
            res.append(dict(dir=sgn, coverage_pct=100 * cover))
            continue
        mean_b = np.bincount(b, weights=np.abs(v[s]), minlength=RIPPLE_BINS)[cnt >= 5] / cnt[cnt >= 5]
        res.append(dict(dir=sgn, coverage_pct=100 * cover,
                        ripple_pct=100 * float(np.std(mean_b) / np.mean(mean_b))))
    return res


def analyse(path, only_rest=False):
    d, meta = load(path)
    t = d["t_s"]
    fs = 1 / np.median(np.diff(t))
    a = meta.get("args", {})
    label = (f"wn {a.get('wn')} Kf {a.get('kf')} g {a.get('dob_g')} fric {a.get('fric')} cap {a.get('cap')}"
             f"{' guide ' + a['guide'] if a.get('guide') else ''}")
    print(f"\n{Path(path).name}\n  {label} | {t[-1]:.1f} s, {fs:.0f} Hz, "
          f"{meta.get('status', '?')}{': ' + meta['trip'] if meta.get('trip') else ''}")
    out = dict(file=Path(path).name, args=a, status=meta.get("status"), trip=meta.get("trip"))
    r = rest(d, fs)
    out["rest"] = r
    print("  ripple (above 25-sample mean): " + ", ".join(
        f"{k} {r[k]['rms_mNm']:.2f} mN*m @ {r[k]['peak_hz']:.0f} Hz" for k in ("common", "diff", "cmd1", "cmd2"))
        + f" | gap rms {r['gap_rms_mrev']:.2f} mrev, motion {r['motion_mrev']:.0f} mrev")
    if only_rest:
        return out
    # The fit needs motor 1 untouched: only --guide free / ab (phases free,
    # slow_2). On unguided runs with a hand on each shaft it fits nonsense
    # (tried on 2026-11-30 logs: negative inertia, R^2 < 0.2).
    mfree = mask_phase(d, ["free", "slow_2"])
    fe = feel(d, meta, mfree) if a.get("guide") in ("free", "ab") else None
    if fe:
        out["feel"] = fe
        pred = f" (predicted {fe['J_pred_x_rotor']:.2f}x)" if "J_pred_x_rotor" in fe else ""
        print(f"  feel (motor 2): J_felt {fe['J_felt_kgm2']:.2e} kg*m^2 = {fe['J_felt_x_rotor']:.2f}x the "
              f"handle rotor{pred}; friction {fe['Fc_felt_mNm']:.1f} mN*m; R^2 {fe['r2']:.2f}; "
              f"|v| rms {fe['v_rms']:.2f} rev/s")
        lg = lag(d, mfree, fs)
        if lg is not None:
            out["lag_ms"] = lg
            print(f"  lag motor 1 behind motor 2: {lg:.1f} ms")
    h = holds(d, fs)
    if h:
        out["holds"] = h
        print(f"  holds (>= {HOLD_MIN_S} s, |f1| > {1e3 * HOLD_F:.0f} mN*m, still): {len(h)}")
        for x in h:
            print(f"    t {x['t0']:5.1f} s, {x['s']:.1f} s at {x['f1_mNm']:.0f} mN*m: matching "
                  f"{x['match_pct']:.1f} %, drift {x['slope_mNm_s']:+.1f} mN*m/s, at cap {x['sat_pct']:.0f} %")
    for k, ph in ((2, "slow_2"), (1, "slow_1")):
        m = mask_phase(d, [ph])
        if m.all():
            continue
        rp = ripple(d, m, k)
        if rp:
            out[f"ripple_{ph}"] = rp
            print(f"  speed ripple, {ph}: " + "; ".join(
                f"dir {x['dir']:+d}: " + (f"{x['ripple_pct']:.1f} %" if "ripple_pct" in x
                                          else f"insufficient coverage ({x['coverage_pct']:.0f} %)") for x in rp))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", nargs="+")
    ap.add_argument("--rest", action="store_true", help="hands-off runs: ripple only")
    ap.add_argument("--json", help="write all results here")
    a = ap.parse_args()
    res = [analyse(p, a.rest) for p in a.csv]
    if a.rest and len(res) > 1:
        print("\n  Kf    g   common rms/Hz     diff rms/Hz    status")
        for r in res:
            x = r["rest"]
            print(f"  {r['args'].get('kf'):>4g} {r['args'].get('dob_g'):>4g}   "
                  f"{x['common']['rms_mNm']:5.2f} @ {x['common']['peak_hz']:3.0f}   "
                  f"{x['diff']['rms_mNm']:5.2f} @ {x['diff']['peak_hz']:3.0f}   {r['status']}")
    if any("feel" in r for r in res):
        print(f"\n  STM rig (2026-11-22), felt inertia x handle rotor: P2P Kf 50 ~{STM['p2p_felt_x_rotor']:.1f}x, "
              f"teleop ~{STM['teleop_felt_x_rotor'][0]:.1f}-{STM['teleop_felt_x_rotor'][1]:.1f}x; "
              f"hold matching {STM['holds_match_pct'][0]}-{STM['holds_match_pct'][1]} %")
    if a.json:
        Path(a.json).write_text(json.dumps(res, indent=1, default=float))


if __name__ == "__main__":
    main()
