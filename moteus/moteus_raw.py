#!/usr/bin/env python3
"""
Lean raw-SocketCAN driver for the P2P loop: one socket per bus, prebuilt
frames, a small reply parser. Why not the moteus Python library in the loop:
it costs ~1 ms of host overhead per cycle (469 Hz vs 931 Hz here, change_log
step 2), and the sim halves the stable gain range at 469 Hz (step 5).
The library is still used for config and tools, and to self-test this file.

Command (every cycle), CAN-FD without bit-rate switch, ID 0x8000 | motor:
  01 00 0a                 write int8  @0x000 mode = 10 (position)
  0c 06 20 <6 x f32>       write float @0x020.. position = NaN, velocity = 0,
                           feedforward torque = tau, kp_scale = 0, kd_scale = 0,
                           maximum_torque = cap
  0d 27 <f32>              write float @0x027 watchdog timeout [s]
  11 00                    read int8  @0x000 mode
  1f 01                    read float @0x001 x3 position, velocity, torque
  13 0d                    read int8  @0x00d x3 voltage, temperature, fault
  1d 50                    read float @0x050 encoder 0 position (raw angle, rev)
With kp = kd = 0 the position loop contributes nothing: torque = feedforward
(change_log steps 3 and 4a). Position mode is used, not current mode, because
only position mode has the watchdog: if commands stop, the driver turns off.

Self-test (on the Pi; motors are not commanded, only queried):
  python3 moteus_raw.py --selftest
"""
import math
import select
import socket
import struct
import time

import rig

CAN_EFF_FLAG = 0x80000000
SOL_CAN_RAW, CAN_RAW_FD_FRAMES, CAN_RAW_FILTER = 101, 5, 1
CANFD_FMT = "=IBBBB64s"                      # struct canfd_frame
CANFD_SIZE = struct.calcsize(CANFD_FMT)      # 72

MODE_STOPPED, MODE_FAULT, MODE_POSITION, MODE_TIMEOUT = 0, 1, 10, 11
ENC_POS_REG = 0x050

_CMD_HEAD = bytes.fromhex("01000a" "0c0620")
_QUERY = bytes.fromhex("1100" "1f01" "130d" "1d50")
_FF_OFFSET = len(_CMD_HEAD) + 4 * 2          # after position, velocity


def _f32(x):
    return struct.pack("<f", x)


def build_command(tau, cap, watchdog_s):
    return (_CMD_HEAD + _f32(math.nan) + _f32(0.0) + _f32(tau) + _f32(0.0)
            + _f32(0.0) + _f32(cap) + bytes.fromhex("0d27") + _f32(watchdog_s) + _QUERY)


STOP = bytes.fromhex("010000")               # write mode = 0
QUERY_ONLY = _QUERY


def _pad(n):
    """Smallest CAN-FD length >= n."""
    for L in (8, 12, 16, 20, 24, 32, 48, 64):
        if n <= L:
            return L
    raise ValueError(n)


# moteus scales integer-typed register values (moteus.scale_register). Only
# the registers this loop reads as integers are listed: {reg: (int8, int16, int32)}.
# Floats are never scaled. Checked against the library in --selftest.
_INT_SCALE = {
    0x000: (1, 1, 1),            # mode
    0x00d: (0.5, 0.1, 0.001),    # voltage [V]
    0x00e: (1.0, 0.1, 0.001),    # temperature [C]
    0x00f: (1, 1, 1),            # fault code
}


def parse_reply(data):
    """Parse a moteus multiplex reply into {register: value}. Handles the
    reply types used here (int8 / int16 / int32 / float), scaling integer
    values as the moteus library does. Pad bytes (0x50) are skipped."""
    out = {}
    i, n = 0, len(data)
    sizes = (1, 2, 4, 4)
    fmts = ("<b", "<h", "<i", "<f")
    while i < n:
        b = data[i]
        if b == 0x50:                          # NOP / pad
            i += 1
            continue
        if b & 0xF0 != 0x20:                   # not a reply: stop (errors, etc.)
            break
        typ, cnt = (b >> 2) & 0x03, b & 0x03
        i += 1
        if cnt == 0:
            cnt = data[i]
            i += 1
        reg, shift = 0, 0                      # varuint register
        while True:
            c = data[i]
            i += 1
            reg |= (c & 0x7F) << shift
            shift += 7
            if not c & 0x80:
                break
        for _ in range(cnt):
            val = struct.unpack_from(fmts[typ], data, i)[0]
            if typ != 3:
                if reg not in _INT_SCALE:
                    raise ValueError(f"int reply for unscaled register 0x{reg:03x}")
                val = val * _INT_SCALE[reg][typ]
            out[reg] = val
            i += sizes[typ]
            reg += 1
    return out


class Bus:
    """One SocketCAN interface, one moteus controller on it."""

    def __init__(self, motor, iface=None):
        self.motor = motor
        self.iface = iface or rig.BUS[motor]
        s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        s.setsockopt(SOL_CAN_RAW, CAN_RAW_FD_FRAMES, 1)
        # only replies from this motor to us (source = motor, dest = 0)
        s.setsockopt(SOL_CAN_RAW, CAN_RAW_FILTER,
                     struct.pack("=II", (motor << 8), 0x7FF | CAN_EFF_FLAG))
        s.bind((self.iface,))
        s.setblocking(False)
        self.sock = s
        self.fd = s.fileno()

    def send(self, payload, reply=True):
        can_id = (0x8000 if reply else 0) | self.motor | CAN_EFF_FLAG
        L = _pad(len(payload))
        self.sock.send(struct.pack(CANFD_FMT, can_id, L, 0, 0, 0,
                                   payload.ljust(L, b"\x50").ljust(64, b"\0")))

    def recv(self):
        """Return the parsed registers of one pending reply, or None."""
        try:
            raw = self.sock.recv(CANFD_SIZE)
        except BlockingIOError:
            return None
        _, length, _, _, _, data = struct.unpack(CANFD_FMT, raw)
        return parse_reply(data[:length])

    def drain(self):
        while self.recv() is not None:
            pass

    def close(self):
        self.sock.close()


class Command:
    """A reusable command frame; only the feedforward torque changes per cycle."""

    def __init__(self, cap, watchdog_s):
        self.buf = bytearray(build_command(0.0, cap, watchdog_s))

    def set_tau(self, tau):
        struct.pack_into("<f", self.buf, _FF_OFFSET, tau)
        return bytes(self.buf)


def cycle(buses, payloads, timeout_s):
    """Send payloads[k] on buses[k] (all at once), then wait for one reply from
    each. Returns ({k: registers or None}, elapsed seconds)."""
    t0 = time.perf_counter()
    for k, b in buses.items():
        b.send(payloads[k])
    got = {k: None for k in buses}
    pending = {b.fd: k for k, b in buses.items()}
    end = t0 + timeout_s
    while pending:
        left = end - time.perf_counter()
        if left <= 0:
            break
        r, _, _ = select.select(list(pending), [], [], left)
        for fd in r:
            k = pending[fd]
            reg = buses[k].recv()
            if reg is not None:
                got[k] = reg
                del pending[fd]
    return got, time.perf_counter() - t0


# ---------------------------------------------------------------- self-test

def selftest():
    import moteus                               # library only for checking
    ok = True
    # 1. our command bytes == the library's make_position bytes
    c = moteus.Controller(id=1)
    for tau in (0.0, 0.0123, -0.05):
        lib = c.make_position(position=math.nan, velocity=0.0, feedforward_torque=tau,
                              kp_scale=0.0, kd_scale=0.0, maximum_torque=0.05,
                              watchdog_timeout=0.02, query=False).data
        mine = Command(0.05, 0.02).set_tau(tau)[:len(lib)]
        same = bytes(lib) == mine
        ok &= same
        print(f"command tau={tau:+.4f}: {'OK' if same else 'MISMATCH'}")
        if not same:
            print("  lib ", bytes(lib).hex(" "))
            print("  mine", mine.hex(" "))
    # 2. live query on both buses: our parser vs the library's parser
    for m in rig.MOTORS:
        b = Bus(m)
        b.drain()
        b.send(QUERY_ONLY)
        t0 = time.perf_counter()
        raw = None
        while time.perf_counter() - t0 < 0.05 and raw is None:
            try:
                raw = b.sock.recv(CANFD_SIZE)
            except BlockingIOError:
                time.sleep(0.0005)
        if raw is None:
            print(f"motor {m}: no reply")
            ok = False
            continue
        _, length, _, _, _, data = struct.unpack(CANFD_FMT, raw)
        data = data[:length]
        mine = parse_reply(data)
        lib = {int(k): v for k, v in moteus.parse_registers(data).response.items()}
        keys = sorted(mine)
        agree = all(abs(float(mine[k]) - float(lib[k])) < 1e-6 or
                    (math.isnan(float(mine[k])) and math.isnan(float(lib[k]))) for k in keys)
        ok &= agree and set(keys) == {0x000, 0x001, 0x002, 0x003, 0x00d, 0x00e, 0x00f, ENC_POS_REG}
        print(f"motor {m}: {'OK' if agree else 'MISMATCH'}  "
              + "  ".join(f"0x{k:03x}={mine[k]:.4g}" for k in keys))
        b.close()
    print("SELFTEST", "PASS" if ok else "FAIL")
    return ok


if __name__ == "__main__":
    import sys
    if "--selftest" in sys.argv:
        sys.exit(0 if selftest() else 1)
    print(__doc__)
