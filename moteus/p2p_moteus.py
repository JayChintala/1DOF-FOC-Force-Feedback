#!/usr/bin/env python3
"""
P2P bilateral control on the moteus rig: no leader, no follower. The law
(p2p_law.py, = STM firmware CHANGE 9/10) runs here on the Pi, once per cycle,
for both motors; each motor gets a torque command.

  common mode   f_1 + f_2 -> 0   your push accelerates both shafts (force servo, Kf)
  differential  x_1 - x_2 -> 0   the shafts stay aligned (position servo, wn / zeta)

Run on the Pi from moteus/, HANDS OFF both shafts until it prints "Engaged":
  python3 p2p_moteus.py --dry-run --duration 20     # law runs, motors get 0 torque
  python3 p2p_moteus.py --duration 30               # defaults: wn 10, Kf 50, cap 0.05
  python3 p2p_moteus.py --wn 20 --kf 100 --cap 0.1  # stiffer, lighter
  python3 p2p_moteus.py --guide free                # timed cues for A/B runs
  python3 p2p_moteus.py --max-current 20 --cap 0.5  # burst torque up to the c1 limit

Knobs (sim, change_log step 5: unstable above Kv = 2*zeta*2*pi*wn ~ 500 /s at
931 Hz; the sim has no structural modes, so treat that as optimistic):
  --wn     differential bandwidth, Hz (1..40)       default 10
  --zeta   its damping (0.2..3)                     default 1
  --kf     force gain, % of 2*G_ref (0..300)        default 50; 100 = half the felt inertia
  --dob-g  observer cutoff, rad/s (20..500)         default 80
  --fric   % of Coulomb friction subtracted (0..150) default 0
  --fric-vsat  rev/s, speed at which that reaches full (0.02..2) default 0.2
           (below it the term ramps linearly: a steep ramp is negative damping)
  --cog    % of the cogging map compensated (0..150) default 100
  --cap    torque clamp, N*m                        default 0.05
           (<= 0.95 * Kt * max current: 0.126 at the saved 5 A, 0.50 at 20 A)
  --max-current  A, set in RAM on both controllers for this run only
           (5..20; the c1's peak is 20 A, continuous 5 A without a heatsink).
           Restored to the saved 5 A at exit; a power cycle restores it too.

Safety (any one stops both motors; exit sends stop to both):
  * every command carries a moteus watchdog (--watchdog, 20 ms): if this
    process stalls, the controllers turn their drivers off (config
    servo.timeout_mode 0) by themselves
  * trips: oscillation (command reverses at > min(cap/2, 50 mN*m) 6x in 0.25 s);
    hold (|command| > 0.13 N*m, the c1's continuous rating, for > 2 s);
    no reply from a motor 3 cycles running; controller fault or mode
    not "position"; |velocity| > 8 rev/s; |gap| > 0.25 rev; measured torque
    beyond the cap; controller temperature > 60 C; supply outside 20-28 V
  * engage only after neither shaft moves > 2 mrev for 0.5 s; observers start at rest

Log: logs/p2p_<settings>_<stamp>.csv (one row per cycle, both motors, SI-ish
units: rev, rev/s, N*m) and .json (settings, loop timing, gap and force
summary, trip). See change_log.md for what every column means.
"""
import argparse
import csv
import gc
import json
import math
import os
import sys
import time

import rig
from moteus_raw import (MODE_FAULT, MODE_POSITION, MODE_STOPPED, MODE_TIMEOUT, QUERY_ONLY, STOP,
                        Bus, Command, cycle)
from p2p_law import CoggingMap, DiffVelocity, Gains, P2PLaw

R_MODE, R_POS, R_VEL, R_TQ, R_VOLT, R_TEMP, R_FAULT, R_ENC = (
    0x000, 0x001, 0x002, 0x003, 0x00d, 0x00e, 0x00f, 0x050)

VEL_TRIP = 8.0          # rev/s (saved config cap 10; was 4 / 5 until 2026-12-01)
GAP_TRIP = 0.25         # rev
TEMP_TRIP = 60.0        # C
VOLT_RANGE = (20.0, 28.0)
MISS_TRIP = 3           # consecutive cycles without a reply
REPLY_TIMEOUT_S = 0.004
STILL_POS = 0.002       # rev: max movement within the still window
STILL_TIME = 0.5        # s
ENGAGE_TIMEOUT = 15.0   # s
PRINT_PERIOD = 0.2      # s
# Oscillation trip: the command swings between large values (|cmd| > half the
# cap, alternating sign) >= OSC_FLIPS times within OSC_WINDOW, i.e. >= 12 Hz at
# large amplitude, which no hand does. Added after a 26.8 Hz differential-mode
# oscillation at wn 20 / Kf 100 ran 15 s at the cap without any trip
# (change_log, step 7).
OSC_FLIPS = 6
OSC_WINDOW = 0.25       # s
OSC_LEVEL_MAX = 0.05    # N*m: the level is min(cap/2, this), so a high cap still
                        # catches a 50 mN*m oscillation (was cap/2 until step 8)
# Burst torque (--max-current above the saved 5 A): the c1 is rated 20 A peak,
# 5 A continuous without a heatsink. Long holds above the continuous torque
# would heat it, so they trip.
BOARD_MAX_CURRENT_A = 20.0
HOLD_TORQUE = 0.13      # N*m ~ 5 A * Kt
HOLD_TIME = 2.0         # s
CAP_MAX = 0.5           # N*m, absolute

# Roles, as on the STM rig: motor 2 is the handle you hold (STM "B"), motor 1
# is the "robot side" that touches things (STM "A"; no arm on it yet).
GUIDES = {
    "ab": [
        (0, 5, "settle", "HANDS OFF both shafts."),
        (5, 25, "slow_2", "Turn motor 2 SLOWLY and steadily (~1 turn per 4 s), back and forth. Hand OFF motor 1."),
        (25, 45, "slow_1", "Turn motor 1 SLOWLY and steadily (~1 turn per 4 s), back and forth. Hand OFF motor 2."),
        (45, 60, "push", "HOLD motor 2 firmly; push motor 1 back and forth (firm, not violent)."),
    ],
    "free": [
        (0, 5, "settle", "HANDS OFF. Motor 1 must touch nothing for this whole run."),
        (5, 35, "free", "Move motor 2 freely: slow and fast moves, reversals. Motor 1 free."),
        (35, 40, "settle", "HANDS OFF."),
    ],
    "taps": [
        (0, 5, "settle", "HANDS OFF. Rigid stop next to motor 1's handle/arm."),
        (5, 35, "taps", "TAP motor 1 onto the stop using motor 2: quick taps, lift off fully, ~1 per s."),
        (35, 40, "settle", "HANDS OFF."),
    ],
    "contact": [
        (0, 5, "settle", "HANDS OFF. Surface (rigid or sponge) just next to motor 1's handle/arm."),
        (5, 25, "presses", "SLOW PRESSES with motor 2: press motor 1 into the surface over ~1 s, release, repeat."),
        (25, 33, "hold_gentle", "Press GENTLY and HOLD STEADY."),
        (33, 36, "release", "Release fully."),
        (36, 44, "hold_firm", "Press FIRMLY and HOLD STEADY."),
        (44, 48, "release", "Release fully. Then hands off."),
    ],
}

CSV_FIELDS = ["t_s", "dt_ms", "phase",
              "x1", "v1", "tq1", "cmd1", "th1", "d1", "f1", "cog1",
              "x2", "v2", "tq2", "cmd2", "th2", "d2", "f2", "cog2",
              "gap", "vreg1", "vreg2",      # vN = velocity the law used; vregN = moteus register
              "temp1", "code1", "temp2", "code2"]   # controller temperature [C], reg 0x00f


# Register 0x00f holds two kinds of code (moteus registers reference):
# with mode 1 (fault), why the controller stopped; in a running mode, a
# non-zero value >= 96 says which limit is holding the output back. Until
# step 8 any non-zero value tripped as a "fault"; the 0.5 N*m run stopped on
# 106 (FET junction temperature limit) and was misreported that way.
FAULTS = {32: "calibration", 33: "motor driver", 34: "over voltage", 35: "encoder",
          36: "motor not configured", 37: "pwm cycle overrun", 38: "over temperature",
          39: "outside limit", 40: "under voltage", 41: "config changed",
          42: "theta invalid", 43: "position invalid", 44: "driver enable",
          45: "stop position deprecated", 46: "timing violation",
          47: "bemf feedforward no accel", 48: "invalid limits",
          49: "position control error", 50: "velocity control error",
          51: "FET junction over temperature", 52: "motor over temperature"}
LIMITS = {96: "max velocity", 97: "max power", 98: "max system voltage", 99: "max current",
          100: "board temperature", 101: "motor temperature", 102: "commanded max torque (cap)",
          103: "position limit", 104: "flux braking", 105: "field weakening",
          106: "FET junction temperature"}
LIMITS_THERMAL = {100, 101, 106}      # stop: let it cool
LIMITS_STOP = {103}                   # position limits are off (nan); seeing one is wrong


class Trip(Exception):
    pass


def cap_limit(max_current):
    """Largest --cap the current limit can deliver on both motors (5 % margin)."""
    amps = max_current or rig.CONFIG_MAX_CURRENT_A
    return min(CAP_MAX, 0.95 * amps * min(rig.KT.values()))


def set_max_current(amps):
    """servo.max_current_A on both controllers, RAM only (no conf write), each
    set read back. Uses tools/conf.py (diagnostic stream, replies checked)."""
    import asyncio
    sys.path.insert(0, str(rig.HERE / "tools"))
    from conf import Conf

    async def run():
        for k in rig.MOTORS:
            conf = Conf(k)
            try:
                await conf.cmd("tel stop")
                await conf.set("servo.max_current_A", f"{amps:g}")
                got = float(await conf.get("servo.max_current_A"))
                if abs(got - amps) > 1e-3:
                    raise Trip(f"motor {k}: servo.max_current_A reads {got:g}, wanted {amps:g}")
                print(f"  motor {k}: servo.max_current_A = {got:g} A (RAM only)")
            finally:
                close_conf(conf)
    asyncio.run(run())


def close_conf(conf):
    """Release the python-can socket the moteus library opened."""
    tr = getattr(conf.c, "transport", None) or getattr(conf.c, "_transport", None)
    can = getattr(tr, "_can", None)
    if can is not None:
        can.shutdown()


def parse_args():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--wn", type=float, default=10.0)
    p.add_argument("--zeta", type=float, default=1.0)
    p.add_argument("--kf", type=float, default=50.0)
    p.add_argument("--dob-g", type=float, default=80.0)
    p.add_argument("--fric", type=float, default=0.0)
    p.add_argument("--fric-vsat", type=float, default=rig.FRIC_V_SAT)
    p.add_argument("--cog", type=float, default=100.0)
    p.add_argument("--cap", type=float, default=0.05)
    p.add_argument("--max-current", type=float, default=None,
                   help="A, RAM-only servo.max_current_A for this run (5..20)")
    p.add_argument("--watchdog", type=float, default=0.02, help="s, per command")
    p.add_argument("--duration", type=float, default=0.0, help="s after engage; 0 = until Ctrl+C")
    p.add_argument("--guide", choices=sorted(GUIDES))
    p.add_argument("--surface", choices=["air", "rigid", "sponge"])
    p.add_argument("--dry-run", action="store_true",
                   help="run everything, but command 0 torque (law output logged)")
    p.add_argument("--vel", choices=["pi", "reg"], default="pi",
                   help="velocity the law uses: pi = position differences on the Pi "
                        "(default); reg = moteus velocity register (lags 34 deg at "
                        "27 Hz; made wn 20 oscillate, change_log step 7)")
    p.add_argument("--vel-alpha", type=float, default=1.0,
                   help="EMA weight of each new position difference (1 = none)")
    p.add_argument("--rt", action="store_true", help="try SCHED_FIFO 50")
    a = p.parse_args()
    checks = [(1 <= a.wn <= 40, "--wn 1..40"), (0.2 <= a.zeta <= 3, "--zeta 0.2..3"),
              (0 <= a.kf <= 300, "--kf 0..300"), (20 <= a.dob_g <= 500, "--dob-g 20..500"),
              (0 <= a.fric <= 150, "--fric 0..150"),
              (0.02 <= a.fric_vsat <= 2, "--fric-vsat 0.02..2"), (0 <= a.cog <= 150, "--cog 0..150"),
              (a.max_current is None or rig.CONFIG_MAX_CURRENT_A <= a.max_current <= BOARD_MAX_CURRENT_A,
               f"--max-current {rig.CONFIG_MAX_CURRENT_A:g}..{BOARD_MAX_CURRENT_A:g}"),
              (0 < a.cap <= cap_limit(a.max_current),
               f"--cap (0, {cap_limit(a.max_current):.3f}] at {a.max_current or rig.CONFIG_MAX_CURRENT_A:g} A "
               f"(raise --max-current for more, up to {BOARD_MAX_CURRENT_A:g} A)"),
              (0.005 <= a.watchdog <= 0.1, "--watchdog 0.005..0.1"),
              (0 < a.vel_alpha <= 1, "--vel-alpha (0, 1]")]
    for ok, msg in checks:
        if not ok:
            p.error(msg)
    if a.guide:
        a.duration = float(GUIDES[a.guide][-1][1])
    if a.guide == "contact" and not a.surface:
        p.error("--guide contact needs --surface rigid|sponge")
    kv = 2 * a.zeta * 2 * math.pi * a.wn
    if kv > 500:
        print(f"[warn] Kv = {kv:.0f}/s is past the sim's stability limit (~500/s). Expect buzz.")
    return a


def meas_of(reg):
    return (reg[R_POS], reg[R_VEL], reg[R_TQ], reg[R_ENC])


def check(k, reg, cap):
    """Raise Trip on any unsafe readback from motor k."""
    mode = int(reg[R_MODE])
    code = int(reg[R_FAULT])
    if mode == MODE_FAULT:
        raise Trip(f"motor {k}: controller fault {code} ({FAULTS.get(code, 'unknown')})")
    if code in LIMITS_THERMAL:
        raise Trip(f"motor {k}: thermal limit {code} ({LIMITS[code]}), controller "
                   f"{reg[R_TEMP]:.0f} C. Let it cool; hold hard pushes shorter")
    if code in LIMITS_STOP:
        raise Trip(f"motor {k}: limit {code} ({LIMITS[code]})")
    if mode == MODE_TIMEOUT:
        raise Trip(f"motor {k}: moteus watchdog fired (commands stopped arriving)")
    if mode != MODE_POSITION:
        raise Trip(f"motor {k}: mode {mode}, expected {MODE_POSITION}")
    if abs(reg[R_VEL]) > VEL_TRIP:
        raise Trip(f"motor {k}: |velocity| {abs(reg[R_VEL]):.2f} > {VEL_TRIP} rev/s")
    if abs(reg[R_TQ]) > 1.5 * cap + 0.01:
        raise Trip(f"motor {k}: torque readback {reg[R_TQ]:+.3f} N*m beyond the cap")
    if reg[R_TEMP] > TEMP_TRIP:
        raise Trip(f"motor {k}: controller {reg[R_TEMP]:.0f} C > {TEMP_TRIP} C")
    if not VOLT_RANGE[0] <= reg[R_VOLT] <= VOLT_RANGE[1]:
        raise Trip(f"motor {k}: supply {reg[R_VOLT]:.1f} V outside {VOLT_RANGE}")


def preflight(buses):
    """One query per motor: present, no fault, sane supply and temperature."""
    for k, b in buses.items():
        b.drain()
    got, _ = cycle(buses, {k: QUERY_ONLY for k in buses}, 0.05)
    for k, reg in got.items():
        if reg is None:
            raise Trip(f"motor {k}: no reply on {buses[k].iface} (ESC powered? CAN lead in?)")
        if int(reg[R_MODE]) not in (MODE_STOPPED,):
            print(f"  motor {k}: mode {int(reg[R_MODE])} -> sending stop")
            buses[k].send(STOP, reply=False)
        if int(reg[R_MODE]) == MODE_FAULT:
            code = int(reg[R_FAULT])
            raise Trip(f"motor {k}: fault {code} ({FAULTS.get(code, 'unknown')}) before start")
        if not VOLT_RANGE[0] <= reg[R_VOLT] <= VOLT_RANGE[1]:
            raise Trip(f"motor {k}: supply {reg[R_VOLT]:.1f} V outside {VOLT_RANGE}")
        if reg[R_TEMP] > TEMP_TRIP - 10:
            raise Trip(f"motor {k}: controller already {reg[R_TEMP]:.0f} C")
        print(f"  motor {k} on {buses[k].iface}: {reg[R_VOLT]:.1f} V, {reg[R_TEMP]:.0f} C, "
              f"position {reg[R_POS]:+.3f} rev, encoder angle {reg[R_ENC]:.4f}")


def stop_all(buses):
    for _ in range(3):
        for b in buses.values():
            try:
                b.send(STOP, reply=False)
            except OSError:
                pass
        time.sleep(0.002)


def main():
    a = parse_args()
    gains = Gains(wn_hz=a.wn, zeta=a.zeta, kf_pct=a.kf, dob_g=a.dob_g,
                  fric_pct=a.fric, fric_vsat=a.fric_vsat, cog_pct=a.cog, cap=a.cap)
    law = P2PLaw(gains, CoggingMap.load())
    if a.rt:
        try:
            os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(50))
        except PermissionError:
            print("[warn] --rt: not permitted, running at normal priority")

    rig.LOGS.mkdir(exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    name = (f"p2p_WN{a.wn:g}_Z{a.zeta:g}_KF{a.kf:g}_G{a.dob_g:g}_FR{a.fric:g}{'_VS%g' % a.fric_vsat if a.fric else ''}_C{a.cog:g}"
            f"_CAP{a.cap:g}{'_I%g' % a.max_current if a.max_current else ''}{'_' + a.guide.upper() if a.guide else ''}"
            f"{'_' + a.surface if a.surface else ''}{'_VREG' if a.vel == 'reg' else ''}"
            f"{'_DRY' if a.dry_run else ''}_{stamp}")
    print(f"P2P moteus: wn {a.wn:g} Hz, zeta {a.zeta:g}, Kf {a.kf:g} %, DOB g {a.dob_g:g} rad/s, "
          f"fric {a.fric:g} % (ramp {a.fric_vsat:g} rev/s), cogging {a.cog:g} %, cap {a.cap:g} N*m, watchdog {1e3*a.watchdog:g} ms, "
          f"velocity {a.vel}"
          + ("   ** DRY RUN: 0 torque **" if a.dry_run else ""))

    buses = {k: Bus(k) for k in rig.MOTORS}
    cmds = {k: Command(a.cap, a.watchdog) for k in rig.MOTORS}
    rows = []
    dts = []
    misses = {k: 0 for k in rig.MOTORS}
    miss_total = {k: 0 for k in rig.MOTORS}
    trip = None
    engaged_at = None
    t_wall = time.time()
    status = "aborted before engage"
    raised = False
    try:
        preflight(buses)
        if a.max_current is not None and a.max_current != rig.CONFIG_MAX_CURRENT_A:
            raised = True               # restore at exit even if setting fails halfway
            set_max_current(a.max_current)
            for b in buses.values():    # diagnostic-stream replies also land in
                b.drain()               # the raw sockets; drop them

        # ---- wait until both shafts are still (commanding 0 torque) ----
        # GC is collected and disabled BEFORE commanding starts: a collection
        # between commands took ~17 ms (dry run 2026-11-30), close to the
        # 20 ms moteus watchdog.
        gc.collect()
        gc.disable()
        print("HANDS OFF both shafts -- engaging once both are still...")
        # "Still" = neither shaft has moved more than STILL_POS since the window
        # began, for STILL_TIME. Judged on position, not velocity: the velocity
        # reading's noise (13 mrev/s rms) crosses any useful per-sample threshold
        # every few cycles, so a per-sample velocity test almost never passes
        # (first live engage 2026-11-30 timed out that way).
        zero = {k: cmds[k].set_tau(0.0) for k in rig.MOTORS}
        win_start, win_pos = None, None
        t0 = time.perf_counter()
        while True:
            got, _ = cycle(buses, zero, REPLY_TIMEOUT_S)
            now = time.perf_counter()
            if any(r is None for r in got.values()):
                if now - t0 > 1.0 and all(r is None for r in got.values()):
                    raise Trip("no replies while waiting to engage")
                continue
            for k, r in got.items():
                if int(r[R_MODE]) in (MODE_FAULT, MODE_TIMEOUT) or int(r[R_FAULT]) in LIMITS_THERMAL:
                    check(k, r, a.cap)
            pos = {k: r[R_POS] for k, r in got.items()}
            if win_pos is None or any(abs(pos[k] - win_pos[k]) > STILL_POS for k in pos):
                win_start, win_pos = now, pos          # moved: restart the window
            elif now - win_start >= STILL_TIME:
                break
            if now - t0 > ENGAGE_TIMEOUT:
                raise Trip("shafts never still for 0.5 s (hands off? something touching?)")

        # ---- engaged ----
        print(f"Engaged. Ctrl+C to stop.{' Run ends after %g s.' % a.duration if a.duration else ''}\n"
              "One hand per shaft: move one and the other follows; hold one and push the other.\n")
        law.reset()
        meas = {k: meas_of(got[k]) for k in rig.MOTORS}
        vreg = {k: got[k][R_VEL] for k in rig.MOTORS}
        vest = {k: DiffVelocity(a.vel_alpha) for k in rig.MOTORS}
        t_samp = {k: time.perf_counter() for k in rig.MOTORS}
        for k in rig.MOTORS:
            vest[k].update(got[k][R_POS], 0.0)              # seed: v starts at 0
            if a.vel == "pi":
                meas[k] = (meas[k][0], 0.0, meas[k][2], meas[k][3])
        tau = {k: 0.0 for k in rig.MOTORS}
        last = {k: got[k] for k in rig.MOTORS}          # last reply, for temp / code
        engaged_at = time.perf_counter()
        t_prev = engaged_at
        osc_level = min(0.5 * a.cap, OSC_LEVEL_MAX)
        hold_since = {k: None for k in rig.MOTORS}
        big_sign = {k: 0 for k in rig.MOTORS}
        flips = {k: [] for k in rig.MOTORS}
        guide = GUIDES.get(a.guide)
        phase, phase_name = None, ""
        next_print = engaged_at
        win_n, win_t = 0, engaged_at
        while True:
            payload = {k: cmds[k].set_tau(0.0 if a.dry_run else tau[k]) for k in rig.MOTORS}
            got, _ = cycle(buses, payload, REPLY_TIMEOUT_S)
            now = time.perf_counter()
            el = now - engaged_at
            if a.duration and el >= a.duration:
                status = "run complete"
                break
            dt = now - t_prev
            t_prev = now
            for k, r in got.items():
                if r is None:
                    misses[k] += 1
                    miss_total[k] += 1
                    if misses[k] >= MISS_TRIP:
                        raise Trip(f"motor {k}: no reply for {misses[k]} cycles")
                else:
                    misses[k] = 0
                    check(k, r, a.cap)
                    last[k] = r
                    meas[k] = meas_of(r)
                    vreg[k] = r[R_VEL]
                    if a.vel == "pi":
                        # dt between this motor's own successful samples
                        v = vest[k].update(r[R_POS], now - t_samp[k])
                        meas[k] = (r[R_POS], v, r[R_TQ], r[R_ENC])
                    t_samp[k] = now
            tau = law.step(meas, dt)
            if abs(law.err) > GAP_TRIP and not a.dry_run:   # dry run: shafts not coupled
                raise Trip(f"|gap| {abs(law.err):.3f} rev > {GAP_TRIP} rev")
            for k in rig.MOTORS:
                if abs(tau[k]) > HOLD_TORQUE and not a.dry_run:
                    if hold_since[k] is None:
                        hold_since[k] = now
                    elif now - hold_since[k] > HOLD_TIME:
                        raise Trip(f"motor {k}: |command| > {HOLD_TORQUE:g} N*m for > {HOLD_TIME:g} s "
                                   "(c1 continuous rating; let it cool, hold for shorter)")
                else:
                    hold_since[k] = None
                if abs(tau[k]) > osc_level:
                    s = 1 if tau[k] > 0 else -1
                    if s != big_sign[k]:
                        big_sign[k] = s
                        flips[k].append(now)
                        while flips[k] and now - flips[k][0] > OSC_WINDOW:
                            flips[k].pop(0)
                        if len(flips[k]) >= OSC_FLIPS and not a.dry_run:
                            raise Trip(f"motor {k}: oscillation (command reversed at > {1e3 * osc_level:g} mN*m "
                                       f"{len(flips[k])}x in {OSC_WINDOW:g} s). Lower --wn or --kf")
            dts.append(dt)
            if guide:
                cur = next((g for g in guide if g[0] <= el < g[1]), guide[-1])
                if cur is not phase:
                    phase, phase_name = cur, cur[2]
                    print(f"\n>>> {cur[2].upper()} ({cur[1] - cur[0]} s): {cur[3]}\n", flush=True)
            rows.append((el, 1e3 * dt, phase_name,
                         meas[1][0] - law.x0[1], meas[1][1], meas[1][2],
                         0.0 if a.dry_run else tau[1], meas[1][3], law.d[1], law.f[1], law.cog_ff[1],
                         meas[2][0] - law.x0[2], meas[2][1], meas[2][2],
                         0.0 if a.dry_run else tau[2], meas[2][3], law.d[2], law.f[2], law.cog_ff[2],
                         law.err, vreg[1], vreg[2],
                         last[1][R_TEMP], int(last[1][R_FAULT]), last[2][R_TEMP], int(last[2][R_FAULT])))
            win_n += 1
            if now >= next_print:
                hz = win_n / (now - win_t) if now > win_t else 0.0
                win_n, win_t = 0, now
                f1, f2 = law.f[1], law.f[2]
                tag = f" [{phase_name} {phase[1] - el:4.1f}s]" if guide else ""
                print(f"t={el:6.1f}s{tag} | 1 {rows[-1][3]:+7.3f} 2 {rows[-1][11]:+7.3f} rev  "
                      f"gap {1e3 * law.err:+6.2f} mrev | force 1 {1e3 * f1:+6.1f} 2 {1e3 * f2:+6.1f} "
                      f"sum {1e3 * (f1 + f2):+6.1f} mN*m | tau {1e3 * tau[1]:+6.1f} {1e3 * tau[2]:+6.1f} "
                      f"mN*m | {hz:4.0f} Hz", flush=True)
                next_print = now + PRINT_PERIOD
    except Trip as e:
        trip = str(e)
        status = "trip"
        print(f"\nTRIP: {trip}. Stopping.")
    except KeyboardInterrupt:
        status = "interrupted"
        print("\nStopping (Ctrl+C)...")
    finally:
        stop_all(buses)
        gc.enable()
        for b in buses.values():
            b.close()
        if raised:
            try:
                set_max_current(rig.CONFIG_MAX_CURRENT_A)
            except Exception as e:      # noqa: BLE001 -- must not hide the run's result
                print(f"[WARN] could not restore servo.max_current_A to {rig.CONFIG_MAX_CURRENT_A:g} A: {e}. "
                      "Power-cycle the ESCs (the saved config has 5 A).")

    summary = summarize(rows, dts, miss_total, a)
    out = dict(law="p2p_moteus", started=time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(t_wall)),
               args=vars(a), gains=dict(kp=gains.kp, kv=gains.kv, kf=gains.kf),
               rig=dict(G=rig.G, FC=rig.FC, KT=rig.KT, cogging_map=rig.COGGING_MAP.name),
               status=status, trip=trip, summary=summary,
               guide=[dict(name=g[2], start_s=g[0], end_s=g[1]) for g in GUIDES[a.guide]] if a.guide else None)
    if rows:
        with open(rig.LOGS / f"{name}.csv", "w", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(CSV_FIELDS)
            for r in rows:
                w.writerow([r[0] if i == 0 else r[i] if isinstance(r[i], str) else f"{r[i]:.6g}"
                            for i in range(len(r))])
        (rig.LOGS / f"{name}.json").write_text(json.dumps(out, indent=1))
        print(f"Log: logs/{name}.csv ({len(rows)} cycles) + .json")
        print_summary(summary)
    else:
        print("No engaged cycles: nothing logged.")
    return 1 if trip else 0


def pct(xs, q):
    xs = sorted(xs)
    return xs[min(len(xs) - 1, int(q * (len(xs) - 1)))] if xs else float("nan")


def counts(rows, i):
    out = {}
    for r in rows:
        if r[i]:
            out[r[i]] = out.get(r[i], 0) + 1
    return out


def summarize(rows, dts, miss_total, a):
    if not rows:
        return None
    gaps = [abs(r[19]) for r in rows]
    contact = [(r[9], r[17]) for r in rows if max(abs(r[9]), abs(r[17])) > 0.01]
    s = dict(cycles=len(rows), seconds=rows[-1][0],
             rate_hz=len(dts) / sum(dts) if dts else float("nan"),
             dt_p50_ms=1e3 * pct(dts, 0.5), dt_p99_ms=1e3 * pct(dts, 0.99), dt_max_ms=1e3 * max(dts),
             missed_replies=miss_total,
             gap_p50_mrev=1e3 * pct(gaps, 0.5), gap_p95_mrev=1e3 * pct(gaps, 0.95),
             gap_max_mrev=1e3 * max(gaps),
             max_abs_cmd=max(max(abs(r[6]), abs(r[14])) for r in rows),
             sat_pct=100.0 * sum(1 for r in rows if max(abs(r[6]), abs(r[14])) >= 0.999 * a.cap) / len(rows),
             contact_cycles=len(contact),
             temp_max_c={1: max(r[22] for r in rows), 2: max(r[24] for r in rows)},
             temp_rise_c={1: rows[-1][22] - rows[0][22], 2: rows[-1][24] - rows[0][24]},
             limit_cycles={k: {LIMITS.get(c, str(c)): n for c, n in counts(rows, i).items()}
                           for k, i in ((1, 23), (2, 25))})
    if contact:
        s["force_mismatch_pct"] = (100.0 * sum(abs(f1 + f2) for f1, f2 in contact)
                                   / sum(max(abs(f1), abs(f2)) for f1, f2 in contact))
    return s


def print_summary(s):
    if not s:
        return
    print(f"  loop: {s['rate_hz']:.0f} Hz, dt p50 {s['dt_p50_ms']:.2f} / p99 {s['dt_p99_ms']:.2f} / "
          f"max {s['dt_max_ms']:.2f} ms, missed replies {s['missed_replies']}")
    print(f"  gap |x1-x2|: p50 {s['gap_p50_mrev']:.2f}  p95 {s['gap_p95_mrev']:.2f}  "
          f"max {s['gap_max_mrev']:.2f} mrev;  max |cmd| {1e3 * s['max_abs_cmd']:.1f} mN*m, "
          f"saturated {s['sat_pct']:.1f} % of cycles")
    print(f"  controller temperature: max {s['temp_max_c'][1]:.0f} / {s['temp_max_c'][2]:.0f} C, "
          f"rise {s['temp_rise_c'][1]:+.0f} / {s['temp_rise_c'][2]:+.0f} C (motor 1 / 2)")
    for k in rig.MOTORS:
        if s["limit_cycles"][k]:
            lim = ", ".join(f"{name} {n}" for name, n in s["limit_cycles"][k].items())
            print(f"  motor {k} limit flags (cycles): {lim}")
    if "force_mismatch_pct" in s:
        print(f"  force |f1+f2| / |f| while pushed (>10 mN*m): {s['force_mismatch_pct']:.1f} % "
              f"({s['contact_cycles']} cycles)")


if __name__ == "__main__":
    sys.exit(main())
