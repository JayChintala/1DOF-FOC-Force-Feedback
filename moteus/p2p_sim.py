#!/usr/bin/env python3
"""
Offline sim (plan step 5): P2P DOB bilateral control on the moteus rig, with
the law running on the Pi. Port of ../ESC_based/software/p2p_sim.py; the law
is the same (CHANGE 9/10), the units, timing and plant are the moteus rig's.

Run:  python p2p_sim.py               comparison table at the default timing
      python p2p_sim.py --sweep       also sweep DOB cutoff, wn, zeta, Kf
      python p2p_sim.py --timing      the same gains at several loop rates

Toy model, for trends and starting gains, not a substitute for the bench.
What it models, with the value and where it came from (moteus/change_log.md):

  plant      J*a = k_tq*tau_cmd(lagged) + tau_ext - cog(theta) - friction
             G = 1/J: motor 1 2500, motor 2 2770 rev/s^2 per N*m (step 4b, vs
             measured torque); Coulomb 5 mN*m with a stiction band (step 4b)
  cogging    measured maps, 2048 bins/rev (step 4c). The PLANT uses sweep run A,
             the CONTROLLER compensates with run B: the real ~10 % mismatch
  torque     first-order current loop (--i-bw, default 1 kHz; not measured),
             k_tq = --tq-gain of the command (0.85: measured torque was ~83 %
             of command while accelerating, step 4a). The observers use the
             MEASURED torque = actual + 0.95 mN*m white noise (step 5 noise)
  sensing    position quantized to 1/16384 rev; velocity = 200 Hz low-pass of
             the true velocity (moteus PLL) + 13 mrev/s noise (step 5 noise)
  timing     ONE Pi loop for both motors, period --ts (default 1.074 ms =
             931 Hz, step 2 raw sockets) with --jitter. Each cycle: the Pi
             sends both commands; each controller applies its command and
             samples its state --d-cmd after the send; the Pi computes the
             next commands from those samples and sends them one period
             later. So every sample is one period old when it acts (both
             "own" and "peer": unlike the STM build, where own data was fresh
             and only the peer's was ~1 ms old).

The P2P law, once per Pi cycle, k in {1, 2}, j = the other motor:
  observer input  i_k  = tau_meas_k - cog_k(theta_k)          (CHANGE 10: ripple
                                                               removed from input)
  DOB   z_k += min(1, g*dt) * (i_k + (g/G_k)*v_k - z_k);  d_k = z_k - (g/G_k)*v_k
  RFOB  f_k  = -(d_k - comp*Fc_k*sat(v_k / v_sat))     external torque on k [N*m]
  modes ddx_k = 1/2 * ( Kf*(f_k + f_j) - Kp*e_k - Kv*de_k ),  e_k = x_k - x_j
  out   tau_k = clamp( ddx_k/G_k + d_k + cog_k(theta_k), +-cap )  (own cogging fed forward)
Kp = wn^2, Kv = 2*zeta*wn. Kf as a % of 2*G_ref, G_ref = max(G) (motor 2):
100 % makes the pair feel like the lighter motor alone; apparent inertia = 2/Kf.

Units: position rev, velocity rev/s, torque N*m. Scenarios are scaled from
the STM sim (0.3 A pushes there = 17.6 mN*m; here 30 mN*m, so pushes stand
above the 20 mN*m cogging peaks).
"""

import argparse
import json
import math
import random
from pathlib import Path

HERE = Path(__file__).resolve().parent

G = {1: 2500.0, 2: 2770.0}          # rev/s^2 per N*m
FC = {1: 5e-3, 2: 5e-3}             # Coulomb, N*m
STICK = {1: 6e-3, 2: 6e-3}          # breakaway (excluding cogging), N*m
V_STICK = 0.005                     # rev/s: below this the shaft can stick
V_SAT = 0.05                        # rev/s: friction-model saturation in the RFOB
CPR = 16384
VEL_LPF_HZ = 200.0
VEL_NOISE = 0.013                   # rev/s std
TQ_NOISE = 0.95e-3                  # N*m std
DT = 1.0 / 20000.0                  # plant step


def load_cogging():
    d = json.loads((HERE / "data" / "cogging_runs_2026-11-30.json").read_text())

    def clean(m):
        m = [0.0 if v is None else v for v in m]
        mean = sum(m) / len(m)
        return [v - mean for v in m]          # mean is friction-like; keep shape only
    plant = {int(k): clean(v) for k, v in d["run_a"]["maps"].items()}
    ctrl = {int(k): clean(v) for k, v in d["run_b"]["maps"].items()}
    return plant, ctrl, d["bins"]


COG_PLANT, COG_CTRL, BINS = load_cogging()


def cog(table, theta):
    """Linear interpolation of a 2048-bin map at angle theta [rev]."""
    u = (theta % 1.0) * BINS - 0.5
    i = math.floor(u)
    f = u - i
    return table[i % BINS] * (1 - f) + table[(i + 1) % BINS] * f


class P2P:
    """The law, as it will run on the Pi (p2p_moteus.py): one instance, both motors."""

    def __init__(self, p):
        self.p = p
        self.z = {1: None, 2: None}
        self.d = {1: 0.0, 2: 0.0}
        self.x0 = None

    def step(self, meas, dt):
        p = self.p
        g = p["g"]
        f, d = {}, {}
        for k in (1, 2):
            x, v, tq, th = meas[k]
            i_in = tq - p["cog"] * cog(COG_CTRL[k], th)
            kk = g / G[k]
            if self.z[k] is None:
                self.z[k] = i_in + kk * v
            self.z[k] += min(1.0, g * dt) * (i_in + kk * v - self.z[k])
            d[k] = self.z[k] - kk * v
            f[k] = -(d[k] - p["comp"] * FC[k] * max(-1.0, min(1.0, v / V_SAT)))
        self.d = d
        if self.x0 is None:
            self.x0 = {k: meas[k][0] for k in (1, 2)}
        e = (meas[1][0] - self.x0[1]) - (meas[2][0] - self.x0[2])
        de = meas[1][1] - meas[2][1]
        com = p["kf"] * (f[1] + f[2])
        ddx = {1: 0.5 * (com - p["kp"] * e - p["kv"] * de),
               2: 0.5 * (com + p["kp"] * e + p["kv"] * de)}
        out = {}
        for k in (1, 2):
            tau = ddx[k] / G[k] + d[k] + p["cog"] * cog(COG_CTRL[k], meas[k][3])
            out[k] = max(-p["cap"], min(p["cap"], tau))
        return out, f


def simulate(p, scenario, T, tm, seed=1, theta0=(0.13, 0.61)):
    rnd = random.Random(seed)
    x = {1: 0.0, 2: 0.0}
    v = {1: 0.0, 2: 0.0}
    vf = {1: 0.0, 2: 0.0}             # PLL-filtered velocity
    tq_act = {1: 0.0, 2: 0.0}
    tq_ref = {1: 0.0, 2: 0.0}
    th0 = {1: theta0[0], 2: theta0[1]}
    law = P2P(p)
    a_v = DT / (DT + 1.0 / (2 * math.pi * VEL_LPF_HZ))
    a_i = DT / (DT + 1.0 / (2 * math.pi * tm["i_bw"]))
    cmd_pending = {1: 0.0, 2: 0.0}
    next_send = 0.0
    apply_at = None
    meas = None
    last_meas_t = None
    log = []
    steps = int(T / DT)
    for s in range(steps):
        t = s * DT
        # Pi: send the commands computed from the last samples
        if t >= next_send:
            if meas is not None:
                dt = (t - last_meas_t) if last_meas_t is not None else tm["ts"]
                cmd_pending, _ = law.step(meas, max(dt, 1e-4))
                last_meas_t = t
            apply_at = t + tm["d_cmd"]
            next_send = t + max(0.3e-3, rnd.gauss(tm["ts"], tm["jitter"]))
        # controllers: apply command, sample state (reply goes back to the Pi)
        if apply_at is not None and t >= apply_at:
            apply_at = None
            for k in (1, 2):
                tq_ref[k] = cmd_pending[k]
            meas = {k: (math.floor((th0[k] + x[k]) * CPR) / CPR - th0[k],
                        vf[k] + rnd.gauss(0.0, VEL_NOISE),
                        tq_act[k] + rnd.gauss(0.0, TQ_NOISE),
                        th0[k] + x[k]) for k in (1, 2)}
        # plant
        ext = scenario(t, x, v)
        for k in (1, 2):
            tq_act[k] += a_i * (tm["tq_gain"] * tq_ref[k] - tq_act[k])
            drive = tq_act[k] + ext[k] - cog(COG_PLANT[k], th0[k] + x[k])
            if abs(v[k]) < V_STICK and abs(drive) < STICK[k]:
                v[k] = 0.0
            else:
                sgn = (1 if v[k] > 0 else -1) if abs(v[k]) >= V_STICK else (1 if drive > 0 else -1)
                v[k] += G[k] * (drive - FC[k] * sgn) * DT
                x[k] += v[k] * DT
            vf[k] += a_v * (v[k] - vf[k])
        if s % 20 == 0:
            log.append((t, x[1], x[2], v[1], v[2], tq_act[1], tq_act[2], ext[1], ext[2]))
    return log


# ---- scenarios: external torque on each shaft [N*m] ----

def hands_off_kick(t, x, v):
    """30 mN*m on motor 1 for 5 ms at t = 0.2 s, then nobody touches it."""
    return {1: 0.03 if 0.2 <= t < 0.205 else 0.0, 2: 0.0}


def hand_sweep(kh=0.5, bh=5e-3, amp=0.15, hz=3.0):
    """Hand on motor 1 tracking a sine through a grip impedance; motor 2 free."""
    def f(t, x, v):
        xd = amp * math.sin(2 * math.pi * hz * t) * min(1.0, t / 0.5)
        return {1: kh * (xd - x[1]) - bh * v[1], 2: 0.0}
    return f


def hand_into_wall(kh=0.5, bh=5e-3, wall=0.075, k_env=12.0, b_env=0.012):
    """Hand pushes motor 1 toward 0.1125 rev (~19 mN*m if 1 stopped at the wall);
    motor 2 hits a stiff wall at 0.075 rev."""
    def f(t, x, v):
        xd = 0.1125 * min(1.0, t / 1.0)
        fb = 0.0
        if x[2] > wall:
            fb = min(0.0, -(k_env * (x[2] - wall) + b_env * max(0.0, v[2])))
        return {1: kh * (xd - x[1]) - bh * v[1], 2: fb}
    return f


def hold_and_push(k_hold=1.2, b_hold=7e-3, push=0.03):
    """Someone holds motor 2 firmly; motor 1 gets a 30 mN*m push 0.2-1.5 s."""
    def f(t, x, v):
        return {1: push if 0.2 <= t < 1.5 else 0.0, 2: -k_hold * x[2] - b_hold * v[2]}
    return f


def at_rest(t, x, v):
    """Nobody touches anything: cogging alone."""
    return {1: 0.0, 2: 0.0}


def band_rms(sig, fs, lo, hi):
    n = len(sig)
    m = sum(sig) / n
    sig = [s - m for s in sig]
    tot = 0.0
    for kf in range(1, n // 2):
        fr = kf * fs / n
        if lo <= fr <= hi:
            re = sum(sig[i] * math.cos(2 * math.pi * kf * i / n) for i in range(n))
            im = sum(sig[i] * math.sin(2 * math.pi * kf * i / n) for i in range(n))
            tot += 2 * (re * re + im * im) / (n * n)
    return math.sqrt(tot)


def mean(xs):
    xs = list(xs)
    return sum(xs) / len(xs)


def metrics(p, tm):
    out = {}
    fs = 1.0 / (20 * DT)                                 # log rate
    lg = simulate(p, hands_off_kick, 1.2, tm)
    tail = [r[1] - r[2] for r in lg if 0.7 <= r[0] < 1.2]
    out["ring_pp"] = max(tail) - min(tail)
    out["ring_40_90"] = band_rms(tail[::2], fs / 2, 40, 90)
    tq_tail = [r[5] for r in lg if 0.7 <= r[0] < 1.2]
    out["tq_pp"] = max(tq_tail) - min(tq_tail)
    out["kick_err"] = max(abs(r[1] - r[2]) for r in lg)
    lg = simulate(p, at_rest, 1.0, tm)
    sl = [r for r in lg if r[0] >= 0.5]
    out["rest_drift"] = max(max(abs(r[1]), abs(r[2])) for r in sl)
    lg = simulate(p, hand_sweep(), 3.0, tm)
    sl = [r for r in lg if r[0] >= 1.0]
    out["free_err_rms"] = math.sqrt(mean((r[1] - r[2]) ** 2 for r in sl))
    out["hand_rms"] = math.sqrt(mean(r[7] ** 2 for r in sl))
    out["sat"] = mean(1.0 if max(abs(r[5]), abs(r[6])) >= 0.99 * p["cap"] * tm["tq_gain"] else 0.0 for r in sl)
    lg = simulate(p, hold_and_push(), 2.0, tm)
    out["give_peak"] = max(r[1] - r[2] for r in lg if r[0] < 1.5)
    out["give_ss"] = mean(r[1] - r[2] for r in lg if 1.2 <= r[0] < 1.5)
    lg = simulate(p, hand_into_wall(), 3.0, tm)
    sl = [r for r in lg if 2.0 <= r[0] < 3.0]
    out["wall_hand"] = mean(r[7] for r in sl)
    out["wall_env"] = mean(r[8] for r in sl)
    out["wall_err"] = mean(r[1] - r[2] for r in sl)
    tail = [r[1] - r[2] for r in sl]
    out["wall_pp"] = max(tail) - min(tail)
    return out


def p2p(g=80.0, wn_hz=20.0, zeta=1.0, kf_pct=50.0, comp=0.0, cog_comp=1.0, cap=0.1):
    wn = 2 * math.pi * wn_hz
    return {"g": g, "kp": wn * wn, "kv": 2 * zeta * wn,
            "kf": kf_pct / 100.0 * 2 * max(G.values()), "comp": comp, "cog": cog_comp,
            "cap": cap}


def timing(ts=1.074e-3, jitter=0.08e-3, d_cmd=0.3e-3, i_bw=1000.0, tq_gain=0.85):
    return {"ts": ts, "jitter": jitter, "d_cmd": d_cmd, "i_bw": i_bw, "tq_gain": tq_gain}


def header():
    print(f"{'':36s} {'hands-off kick':^22s} {'rest':>5s} | {'hold 2,push 1':^11s} | "
          f"{'free 3 Hz, hand on 1':^19s} | {'hand pushes 2 into wall':^24s}")
    print(f"{'':36s} {'pp':>6s} {'40-90':>6s} {'tq pp':>6s} {'drift':>5s} | "
          f"{'gap':>5s} {'ss':>5s} | {'err':>5s} {'hand':>6s} {'sat%':>5s} | "
          f"{'hand':>5s} {'wall':>5s} {'err':>5s} {'pp':>6s}")
    print(f"{'':36s} {'mrev':>6s} {'mrev':>6s} {'mN*m':>6s} {'mrev':>5s} | "
          f"{'mrev':>5s} {'mrev':>5s} | {'mrev':>5s} {'mN*m':>6s} {'':>5s} | "
          f"{'mN*m':>5s} {'mN*m':>5s} {'mrev':>5s} {'mrev':>6s}")


def row(name, m):
    print(f"{name:36s} {1e3*m['ring_pp']:6.2f} {1e3*m['ring_40_90']:6.3f} {1e3*m['tq_pp']:6.1f} "
          f"{1e3*m['rest_drift']:5.1f} | {1e3*m['give_peak']:5.1f} {1e3*m['give_ss']:5.2f} | "
          f"{1e3*m['free_err_rms']:5.2f} {1e3*m['hand_rms']:6.1f} {100*m['sat']:5.1f} | "
          f"{1e3*m['wall_hand']:5.1f} {-1e3*m['wall_env']:5.1f} {1e3*m['wall_err']:5.2f} "
          f"{1e3*m['wall_pp']:6.2f}", flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sweep", action="store_true")
    ap.add_argument("--timing", action="store_true")
    a = ap.parse_args()
    tm = timing()
    header()
    row("STM op point: g80 wn20 z1 Kf50", metrics(p2p(), tm))
    row("  same, no cogging comp", metrics(p2p(cog_comp=0.0), tm))
    row("  same, friction comp 100 %", metrics(p2p(comp=1.0), tm))
    row("soft: g80 wn10 z1 Kf50", metrics(p2p(wn_hz=10.0), tm))
    if a.timing:
        for ts, lab in ((0.5e-3, "2 kHz"), (1.074e-3, "931 Hz"), (2.13e-3, "469 Hz (library)")):
            for wn in (10.0, 20.0):
                row(f"wn{wn:g} @ {lab}", metrics(p2p(wn_hz=wn), timing(ts=ts)))
    if a.sweep:
        for g in (40.0, 80.0, 150.0, 250.0):
            row(f"g{g:g} wn20 z1 Kf50", metrics(p2p(g=g), tm))
        for wn in (5.0, 10.0, 15.0, 25.0, 30.0):
            row(f"g80 wn{wn:g} z1 Kf50", metrics(p2p(wn_hz=wn), tm))
        for z in (0.7, 1.5):
            row(f"g80 wn20 z{z:g} Kf50", metrics(p2p(zeta=z), tm))
        for kf in (25.0, 100.0, 150.0):
            row(f"g80 wn20 z1 Kf{kf:g}", metrics(p2p(kf_pct=kf), tm))


if __name__ == "__main__":
    main()
