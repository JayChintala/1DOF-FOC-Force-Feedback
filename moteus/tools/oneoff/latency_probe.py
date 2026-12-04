#!/usr/bin/env python3
"""Throwaway latency probe (not repo code). Run on the Pi from moteus/:
  python3 /tmp/latency_probe.py
Per bus, per payload: Python send -> TX echo (kernel ts) -> reply (kernel ts)
-> Python wake. Also both buses in parallel, and law.step compute time.
Motors get position mode with kp=kd=0, tau=0 (no torque), watchdog 20 ms;
STOP at the end."""
import math, select, socket, struct, sys, time, statistics as st
sys.path.insert(0, ".")
import rig
from moteus_raw import (Bus, Command, QUERY_ONLY, STOP, CANFD_FMT, CANFD_SIZE,
                        CAN_EFF_FLAG, SOL_CAN_RAW, CAN_RAW_FILTER, parse_reply, _pad)
from p2p_law import CoggingMap, Gains, P2PLaw

SO_TIMESTAMPNS = 35
CAN_RAW_RECV_OWN_MSGS = 4
MSG_CONFIRM = 0x800
N = 1500


def open_bus(m):
    s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    s.setsockopt(SOL_CAN_RAW, 5, 1)
    s.setsockopt(SOL_CAN_RAW, CAN_RAW_RECV_OWN_MSGS, 1)
    s.setsockopt(SOL_CAN_RAW, CAN_RAW_FILTER,
                 struct.pack("=IIII", m << 8, 0x7FF | CAN_EFF_FLAG,
                             0x8000 | m | CAN_EFF_FLAG, 0xFFFF | CAN_EFF_FLAG))
    s.setsockopt(socket.SOL_SOCKET, SO_TIMESTAMPNS, 1)
    s.bind((rig.BUS[m],))
    s.setblocking(False)
    return s


def send(s, m, payload):
    L = _pad(len(payload))
    s.send(struct.pack(CANFD_FMT, (0x8000 | m) | CAN_EFF_FLAG, L, 0, 0, 0,
                       payload.ljust(L, b"\x50").ljust(64, b"\0")))
    return L


def kts(anc):
    for lvl, typ, data in anc:
        if lvl == socket.SOL_SOCKET and typ == SO_TIMESTAMPNS:
            sec, ns = struct.unpack("qq", data[:16])
            return sec + ns * 1e-9
    return None


def one(s, m, payload):
    """Returns (t_send, t_echo_kernel, t_reply_kernel, t_wake, reply_len) in
    CLOCK_REALTIME seconds, or None."""
    while True:
        try:
            s.recv(CANFD_SIZE)
        except BlockingIOError:
            break
    t_send = time.time()
    L = send(s, m, payload)
    t_echo = t_rep = None
    rlen = None
    end = time.perf_counter() + 0.004
    seen = []
    while (t_rep is None or t_echo is None) and time.perf_counter() < end:
        r, _, _ = select.select([s], [], [], 0.01)
        if not r:
            continue
        try:
            data, anc, flags, _ = s.recvmsg(CANFD_SIZE, 64)
        except BlockingIOError:
            continue
        cid, ln = struct.unpack_from("=IB", data)
        seen.append((hex(cid), flags))
        if flags & MSG_CONFIRM or (cid & 0xFFFF) == (0x8000 | m):
            t_echo = kts(anc)
        else:
            if t_rep is None:
                t_rep = kts(anc)
                rlen = ln
                t_wake = time.time()
    global SEEN
    SEEN = seen
    if t_rep is None:
        return None
    return t_send, t_echo, t_rep, t_wake, L, rlen


def stats(name, xs):
    xs = sorted(x * 1e3 for x in xs if x is not None)
    if not xs:
        return f"{name}: n/a"
    return (f"{name}: p50 {xs[len(xs)//2]:.3f}  p10 {xs[len(xs)//10]:.3f}  "
            f"p90 {xs[9*len(xs)//10]:.3f} ms")


def main():
    socks = {m: open_bus(m) for m in rig.MOTORS}
    cmd = Command(0.05, 0.02).set_tau(0.0)
    try:
        one(socks[1], 1, QUERY_ONLY); print('frames seen in one exchange:', SEEN)
        for label, payload in (("query only", QUERY_ONLY), ("P2P command", cmd)):
            for m in rig.MOTORS:
                res = [one(socks[m], m, payload) for _ in range(N)]
                res = [r for r in res if r]
                L, rl = res[0][4], res[0][5]
                print(f"\nmotor {m}, {label}: command {L} B, reply {rl} B, {len(res)}/{N} replies")
                print("  " + stats("send -> TX echo     ", [r[1] - r[0] if r[1] else None for r in res]))
                print("  " + stats("TX echo -> reply    ", [r[2] - r[1] if r[1] else None for r in res]))
                print("  " + stats("reply -> Python wake", [r[3] - r[2] for r in res]))
                print("  " + stats("send -> wake (total)", [r[3] - r[0] for r in res]))
        # both buses in parallel, as the loop does
        from moteus_raw import cycle
        buses = {m: Bus(m) for m in rig.MOTORS}
        el = []
        for _ in range(N):
            _, e = cycle(buses, {m: cmd for m in rig.MOTORS}, 0.01)
            el.append(e)
        print("\nboth buses in parallel (cycle()), P2P command: " + stats("", el))
        # law compute
        law = P2PLaw(Gains(kf_pct=150), CoggingMap.load())
        meas = {1: (0.1, 0.2, 0.001, 0.3), 2: (0.1, 0.2, 0.001, 0.6)}
        law.step(meas, 0.0017)
        t0 = time.perf_counter()
        for _ in range(5000):
            law.step(meas, 0.0017)
        print(f"law.step: {(time.perf_counter() - t0) / 5000 * 1e6:.1f} us")
    finally:
        for _ in range(3):
            for m, s in socks.items():
                L = _pad(len(STOP))
                s.send(struct.pack(CANFD_FMT, m | CAN_EFF_FLAG, L, 0, 0, 0,
                                   STOP.ljust(L, b"\x50").ljust(64, b"\0")))
            time.sleep(0.002)


if __name__ == "__main__":
    main()
