#!/usr/bin/env python3
"""
Loop-rate gate, host-overhead check: the same zero-current command + query
as loop_rate_test.py, but sent through raw SocketCAN sockets with prebuilt
frames, bypassing the moteus Python library. The difference between the two
tells how much of the cycle time is library overhead vs USB + bus.

Frame (copied from a candump of moteus.Controller.set_current(0, 0, query=True)):
  01 00 09        write int8  x1 @0x000 mode = 9 (current)
  0E 1C <8 B>     write float x2 @0x01C q_A = 0, d_A = 0
  11 00           read  int8  x1 @0x000 mode
  1F 01           read  float x3 @0x001 position, velocity, torque
  13 0D           read  int8  x3 @0x00D voltage, temperature, fault
  50              pad
Sent as CAN-FD without bit-rate switch (1 Mbit/s throughout), arbitration
ID 0x8000 | dest (reply requested). Replies come back with ID (src << 8).
Zero current: no torque. Ends with a stop command (mode 0) on both.

Usage (on the Pi):  python3 raw_loop_rate_test.py [--seconds 5]
"""
import argparse
import select
import socket
import statistics
import struct
import time

BUSES = {1: "moteus1", 2: "moteus2"}
CAN_EFF_FLAG = 0x80000000
SOL_CAN_RAW, CAN_RAW_FD_FRAMES = 101, 5
FD_FMT = "=IBBBB64s"                     # struct canfd_frame
CMD = bytes.fromhex("010009" "0e1c" + "00" * 8 + "1100" "1f01" "130d" "50")
STOP = bytes.fromhex("010000" "50")     # write mode = 0 (stopped)


def open_sock(chan):
    s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    s.setsockopt(SOL_CAN_RAW, CAN_RAW_FD_FRAMES, 1)
    s.bind((chan,))
    s.setblocking(False)
    return s


def frame(dest, payload, reply=True):
    can_id = (0x8000 if reply else 0) | dest | CAN_EFF_FLAG
    return struct.pack(FD_FMT, can_id, len(payload), 0, 0, 0,
                       payload.ljust(64, b"\0"))


def drain(s):
    try:
        while True:
            s.recv(72)
    except BlockingIOError:
        pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=5.0)
    args = ap.parse_args()

    socks = {m: open_sock(ch) for m, ch in BUSES.items()}
    cmds = {m: frame(m, CMD) for m in socks}
    by_fd = {s.fileno(): m for m, s in socks.items()}
    for s in socks.values():
        drain(s)

    durs, timeouts = [], 0
    t_end = time.perf_counter() + args.seconds
    try:
        while time.perf_counter() < t_end:
            t0 = time.perf_counter()
            for m, s in socks.items():
                s.send(cmds[m])
            pending = set(socks)
            while pending:
                r, _, _ = select.select([socks[m] for m in pending], [], [], 0.05)
                if not r:
                    timeouts += 1
                    break
                for s in r:
                    m = by_fd[s.fileno()]
                    can_id = struct.unpack_from("=I", s.recv(72))[0] & 0x1FFFFFFF
                    if (can_id >> 8) & 0x7F == m:
                        pending.discard(m)
            else:
                durs.append(time.perf_counter() - t0)
    finally:
        for m, s in socks.items():
            s.send(frame(m, STOP, reply=False))

    durs.sort()
    p = lambda q: 1e3 * durs[int(q * (len(durs) - 1))]
    print(f"raw par current0: {len(durs) / sum(durs):7.1f} Hz  "
          f"p50 {1e3 * statistics.median(durs):.3f}  p95 {p(.95):.3f}  "
          f"p99 {p(.99):.3f}  max {1e3 * durs[-1]:.3f} ms  timeouts {timeouts}")


if __name__ == "__main__":
    main()
