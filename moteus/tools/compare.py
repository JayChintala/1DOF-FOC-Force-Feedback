#!/usr/bin/env python3
"""
moteus P2P vs the STM rig (P2P and teleop), with the STM benchmark's own
definitions: the moteus port of ESC_based/software/p2p_compare.py
(Peer_to_Peer/testing.md, 2026-11-22).

Run on the Pi from moteus/:
  python3 tools/compare.py logs/p2p_*_FREE_*.csv logs/p2p_*_TAPS_rigid_*.csv \\
      logs/p2p_*_CONTACT_rigid_*.csv logs/p2p_*_CONTACT_sponge_*.csv

Runs come from `p2p_moteus.py --guide free|taps|contact --surface ...`. Roles
as on the STM rig: motor 1 = A (the arm, touches the environment), motor 2 = B
(the handle the operator holds). The STM metrics, converted:

  * positions: STM 4000 counts/rev -> rev here; velocity thresholds the same
    in rev/s (impact 3000 -> 0.75, leader 1500 -> 0.375, quasi-static
    300 -> 0.075 rev/s)
  * forces at A's tip [N]: STM amps x 1.058 N/A (scale calibration,
    2026-11-15); here torque / R_TIP, with the same arm (r = 75.7 mm). The
    STM's 1.058 N/A is itself open (TEST_LOG: back-EMF Kt predicts 0.76 N/A,
    39 % apart), so STM forces may read up to 39 % high against these.
  * contact threshold 80 mA -> 0.085 N; stiffness bands 0.15 / 0.3 / 0.7 N
  * f1, f2 are the law's own logged observer forces (external torque on each
    shaft, + toward +rev); the STM script replayed its firmware observer
  * travel is reported in mm at the 75.7 mm radius (STM counts x 0.119 mm)

  free      felt dynamics: tools/analyze.py feel() (inertia as x handle rotor)
  taps      analyze_teleop_baseline.impacts(): A stops sharply while B still
            moves that way; 10-90 % rise of B's command and of the hand force
  holds     hold_eval.py: contacts |f_A| > 0.085 N for >= 0.5 s; plateau slope
            of |f_A| (0.25 s after onset to 0.1 s before the end), B velocity
            sign flips (|v| > 0.075 rev/s) in the first 0.3 s, matching
            |f_A + f_B| / |f_A|
  stiffness stiffness_eval.py: per press, A's travel between quasi-static
            samples at F < 0.3 N and F > 0.7 N -> k [N/mm]; B's travel from
            contact (F > 0.15 N) to 0.7 N
"""
import json
import math
import statistics as st
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import analyze  # noqa: E402

R_TIP = 0.0757                      # m, the STM rig's 3D-printed arm
MM_PER_REV = 2 * math.pi * R_TIP * 1e3
CONTACT_N = 0.08 * 1.058            # hold_eval CONTACT_A at the STM N/A
VMAX = 300 / 4000                   # rev/s, quasi-static (stiffness_eval)
FMIN, F_LO, F_HI = 0.15, 0.3, 0.7   # N
MIN_PRESS_S = 0.3
IMPACT_VEL_MIN = 3000 / 4000        # rev/s
IMPACT_STOP_FRAC = 0.2
IMPACT_WIN_S = 0.02
IMPACT_LEADER_MIN = 1500 / 4000
IMPACT_DEBOUNCE_S = 0.5
IMPACT_PEAK_WIN_S = 0.4
PEAK_HALF = 5
ENC_MM = MM_PER_REV / 16384         # one encoder count at the tip

# STM results, 2026-11-22 (Peer_to_Peer/testing.md): (P2P Kf 50, teleop)
STM = {
    "felt_x_rotor": (analyze.STM["p2p_felt_x_rotor"], "%.1f-%.1f" % analyze.STM["teleop_felt_x_rotor"]),
    "tap_rise_ms": ("40.6 (p25 26, p75 62)", "4.0 (p25 4, p75 34)"),
    "hold_slope": ("rigid -0.08..+0.08 A/s = -0.085..+0.085 N/s; sponge +0.023 A/s = +0.024 N/s",
                   "-0.03 / +0.02 A/s (contact spring)"),
    "hold_match_pct": ("0.6-5.9, median ~3", "n/a"),
    "onset_flips": ("median 2 (0-5)", "2"),
    "k_N_mm": ("rigid 0.53, sponge 0.17", "rigid >= 1.62, sponge 0.08"),
    "travel_B_mm": ("rigid 21 counts = 2.5 mm, sponge 65 = 7.7 mm",
                    "rigid 382 = 45 mm (no spring), 50 = 6.0 mm (spring); sponge 473 = 56 mm"),
}


def crossing_time(t, dev, i0, i1, level):
    for j in range(i0, i1):
        if dev[j] >= level:
            if j == i0:
                return t[j]
            f = (level - dev[j - 1]) / (dev[j] - dev[j - 1])
            return t[j - 1] + f * (t[j] - t[j - 1])
    return None


def impacts(t, vel_a, vel_b, y):
    """analyze_teleop_baseline.impacts(), unchanged apart from units."""
    out, last, j = [], -1e9, 0
    for i in range(len(t)):
        while t[i] - t[j] > IMPACT_WIN_S:
            j += 1
        if t[i] - last < IMPACT_DEBOUNCE_S:
            continue
        v0 = max(vel_a[j:i + 1], key=abs)
        if abs(v0) < IMPACT_VEL_MIN or abs(vel_a[i]) > IMPACT_STOP_FRAC * abs(v0):
            continue
        if vel_b[i] * v0 <= 0 or abs(vel_b[i]) < IMPACT_LEADER_MIN:
            continue
        k_imp = vel_a.index(v0, j, i + 1)
        end = k_imp
        while end < len(t) and t[end] - t[k_imp] <= IMPACT_PEAK_WIN_S:
            end += 1
        base = y[k_imp]
        sign = 1.0 if max(y[k_imp:end], key=lambda v: abs(v - base)) > base else -1.0
        dev = [sign * (v - base) for v in y[k_imp:end]]
        ts = t[k_imp:end]
        k_pk = max(range(len(dev)), key=lambda k: dev[k])
        peak = st.median(dev[max(0, k_pk - PEAK_HALF):k_pk + PEAK_HALF + 1])
        if peak <= 0:
            continue
        t10 = crossing_time(ts, dev, 0, k_pk + 1, 0.1 * peak)
        t90 = crossing_time(ts, dev, 0, k_pk + 1, 0.9 * peak)
        if t10 is not None and t90 is not None:
            out.append({"t": t[k_imp], "v0": v0, "peak": sign * peak,
                        "rise_s": t90 - t10, "lag_s": t10 - t[k_imp]})
        last = t[i]
    return out


def m_taps(d):
    w = analyze.mask_phase(d, ["taps"])
    t = list(d["t_s"][w])
    out = {}
    for name, y, unit in (("cmd_B", d["cmd2"][w], 1e3), ("hand_force", -d["f2"][w] / R_TIP, 1.0)):
        ev = impacts(t, list(d["v1"][w]), list(d["v2"][w]), list(y))
        r = [e["rise_s"] * 1e3 for e in ev]
        out[name] = dict(n=len(ev), rise_ms_median=float(np.median(r)) if r else float("nan"),
                         rise_ms_p25_p75=(float(np.percentile(r, 25)), float(np.percentile(r, 75))) if r else None,
                         peak_median=float(np.median([abs(e["peak"]) for e in ev])) * unit if ev else float("nan"))
    return out


def contacts(FA, w):
    con = (FA > CONTACT_N) & w
    edges = np.diff(np.r_[0, con.astype(int), 0])
    return list(zip(np.where(edges == 1)[0], np.where(edges == -1)[0]))


def m_holds(d, cap):
    w = analyze.mask_phase(d, ["hold_gentle", "hold_firm"])
    t, fa, fb = d["t_s"], d["f1"] / R_TIP, d["f2"] / R_TIP
    sat = np.maximum(np.abs(d["cmd1"]), np.abs(d["cmd2"])) >= 0.999 * cap
    out = []
    for s, e in contacts(np.abs(fa), w):
        if t[e - 1] - t[s] < 0.5:
            continue
        idx = np.arange(s, e)
        pl = idx[(t[idx] > t[s] + 0.25) & (t[idx] < t[e - 1] - 0.1)]
        vb = d["v2"][(t >= t[s]) & (t < t[s] + 0.3)]
        ok = len(pl) > 20
        out.append(dict(t0=float(t[s]), dur_s=float(t[e - 1] - t[s]),
                        force_N=float(np.mean(np.abs(fa[pl]))) if len(pl) else float("nan"),
                        slope_N_s=float(np.polyfit(t[pl], np.abs(fa[pl]), 1)[0]) if ok else float("nan"),
                        slope_hand_N_s=float(np.polyfit(t[pl], np.abs(fb[pl]), 1)[0]) if ok else float("nan"),
                        match_pct=100 * float(np.median(np.abs(fa[pl] + fb[pl]) / np.abs(fa[pl]))) if len(pl) else float("nan"),
                        onset_flips=int(np.sum(np.diff(np.sign(vb[np.abs(vb) > VMAX])) != 0)),
                        sat_pct=100 * float(np.mean(sat[s:e]))))
    return out


def m_stiffness(d):
    w = analyze.mask_phase(d, ["presses", "hold_gentle", "hold_firm"])
    t = d["t_s"]
    F_all = np.abs(d["f1"]) / R_TIP
    out = []
    for s, e in contacts(F_all, w):
        if t[e - 1] - t[s] < MIN_PRESS_S:
            continue
        F, PA, PB = F_all[s:e], d["x1"][s:e], d["x2"][s:e]
        q = np.abs(d["v1"][s:e]) < VMAX
        lo, hi = q & (F < F_LO), q & (F > F_HI)
        rec = dict(t0=float(t[s]), peak_N=float(F.max()))
        if lo.sum() >= 10 and hi.sum() >= 10:
            dmm = abs(np.median(PA[hi]) - np.median(PA[lo])) * MM_PER_REV
            dF = float(np.median(F[hi]) - np.median(F[lo]))
            rec.update(travel_A_mm=float(dmm), k_N_mm=dF / max(dmm, ENC_MM),
                       encoder_limited=bool(dmm <= ENC_MM))
        on, up = np.where(F > FMIN)[0], np.where(F > F_HI)[0]
        if len(on) and len(up) and up[0] > on[0]:
            rec["travel_B_mm"] = float(abs(PB[up[0]] - PB[on[0]]) * MM_PER_REV)
            rec["travel_A_mm_to_0.7N"] = float(abs(PA[up[0]] - PA[on[0]]) * MM_PER_REV)
        out.append(rec)
    return out


def med(xs):
    xs = [x for x in xs if x is not None and not (isinstance(x, float) and math.isnan(x))]
    return float(np.median(xs)) if xs else float("nan")


def analyse(path):
    d, meta = analyze.load(path)
    a = meta.get("args", {})
    res = dict(run=Path(path).name, guide=a.get("guide"), surface=a.get("surface"),
               settings={k: a.get(k) for k in ("wn", "kf", "dob_g", "fric", "cap")},
               status=meta.get("status"), trip=meta.get("trip"))
    if a.get("guide") == "free":
        res["free"] = analyze.feel(d, meta, analyze.mask_phase(d, ["free"]))
    elif a.get("guide") == "taps":
        res["taps"] = m_taps(d)
    elif a.get("guide") == "contact":
        res["holds"] = m_holds(d, a.get("cap", 0.1))
        res["presses"] = m_stiffness(d)
    return res


def report(results):
    print("moteus P2P vs STM rig (STM numbers: Peer_to_Peer/testing.md 2026-11-22; "
          "STM forces use 1.058 N/A, possibly up to 39 % high)\n")
    k = {}
    for r in results:
        print(f"=== {r['run']}  [{r['guide']}, {r['surface']}]  {r['settings']}  {r['status']}"
              + (f": {r['trip']}" if r["trip"] else ""))
        if r.get("free"):
            f = r["free"]
            print(f"  felt inertia {f['J_felt_x_rotor']:.2f}x handle rotor (R^2 {f['r2']:.2f}), friction "
                  f"{f['Fc_felt_mNm']:.1f} mN*m = {f['Fc_felt_mNm'] / 1e3 / R_TIP:.3f} N at 75.7 mm  "
                  f"(STM P2P {STM['felt_x_rotor'][0]:.1f}x, teleop {STM['felt_x_rotor'][1]}x)")
        if "taps" in r:
            for name, tp in r["taps"].items():
                q = tp["rise_ms_p25_p75"]
                unit = "mN*m" if name == "cmd_B" else "N"
                print(f"  taps ({name}): n {tp['n']}, rise median {tp['rise_ms_median']:.1f} ms"
                      + (f" (p25 {q[0]:.1f}, p75 {q[1]:.1f})" if q else "")
                      + f", peak {tp['peak_median']:.2f} {unit}")
            print(f"  (STM P2P {STM['tap_rise_ms'][0]} ms; teleop {STM['tap_rise_ms'][1]} ms)")
        if "holds" in r:
            for h in r["holds"]:
                print(f"  hold {h['dur_s']:4.1f} s at {h['force_N']:.2f} N: slope {h['slope_N_s']:+.3f} N/s "
                      f"(hand {h['slope_hand_N_s']:+.3f}), |f_A+f_B|/|f_A| {h['match_pct']:.1f} %, "
                      f"onset flips {h['onset_flips']}, at cap {h['sat_pct']:.0f} %")
            print(f"  (STM P2P slope {STM['hold_slope'][0]}; matching {STM['hold_match_pct'][0]} %; "
                  f"flips {STM['onset_flips'][0]})")
        if "presses" in r:
            ks = [p["k_N_mm"] for p in r["presses"] if "k_N_mm" in p]
            tb = [p["travel_B_mm"] for p in r["presses"] if "travel_B_mm" in p]
            ta = [p["travel_A_mm_to_0.7N"] for p in r["presses"] if "travel_A_mm_to_0.7N" in p]
            print(f"  presses: {len(r['presses'])}, with k: {len(ks)}; median k {med(ks):.2f} N/mm; "
                  f"travel contact -> 0.7 N: A {med(ta):.2f} mm, B {med(tb):.2f} mm")
            print(f"  (STM P2P k {STM['k_N_mm'][0]}; B travel {STM['travel_B_mm'][0]})")
            k[r["surface"]] = (med(ks), med(tb))
        print()
    if "rigid" in k and "sponge" in k:
        (kr, br), (ks_, bs) = k["rigid"], k["sponge"]
        print(f"rigid vs sponge: k {kr:.2f} vs {ks_:.2f} N/mm ({kr / ks_:.1f}x); handle travel to 0.7 N "
              f"{br:.2f} vs {bs:.2f} mm ({bs / br:.1f}x)   "
              f"(STM P2P: k 3.1x, travel 3.1x; teleop no spring: k 19.9x, travel 1.24x)")


def main():
    results = [analyse(p) for p in sys.argv[1:]]
    report(results)
    out = Path(__file__).resolve().parents[1] / "logs" / "compare_last.json"
    out.write_text(json.dumps(results, indent=1, default=float))


if __name__ == "__main__":
    main()
