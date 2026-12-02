"""
The P2P bilateral law (firmware CHANGE 9/10 on the STM rig), for the moteus
rig where it runs on the Pi. Used unchanged by both the hardware loop
(p2p_moteus.py) and the sim (p2p_sim.py), so what is simulated is what runs.

Once per Pi cycle, k in {1, 2}, j = the other motor, from each motor's
measured position x, velocity v, torque tq and raw encoder angle theta:

  observer input  i_k = tq_k - c_cog*cog_k(theta_k)      (CHANGE 10: cogging is
                                                           removed from the input)
  DOB   z_k += min(1, g*dt) * (i_k + (g/G_k)*v_k - z_k);  d_k = z_k - (g/G_k)*v_k
  RFOB  f_k  = -(d_k - c_fric*Fc_k*sat(v_k / V_SAT))     external torque on k [N*m],
                                                           + = pushing toward +rev
  modes ddx_k = 1/2 * ( Kf*(f_k + f_j) - Kp*e_k - Kv*de_k )
        e_1 = (x_1 - x_1_0) - (x_2 - x_2_0),  e_2 = -e_1   (zeroed at engage)
  out   tau_k = clamp( ddx_k/G_k + d_k + c_cog*cog_k(theta_k), +-cap )

  common mode   f_1 + f_2 -> 0  (force servo: action = reaction, gain Kf)
  differential  x_1 - x_2 -> 0  (position servo: Kp = wn^2, Kv = 2*zeta*wn)

d_k is the disturbance the observer sees on motor k (friction, the hand, a
wall), in N*m. Measured torque is used, not the command, so the observers
stay right when the output clamps (no wind-up), as in the STM firmware.
"""
import json
import math
from dataclasses import dataclass

import rig


@dataclass
class Gains:
    wn_hz: float = 10.0
    zeta: float = 1.0
    kf_pct: float = 50.0          # % of 2*G_REF
    dob_g: float = 80.0           # rad/s
    fric_pct: float = 0.0         # % of Fc subtracted in the RFOB
    fric_vsat: float = rig.FRIC_V_SAT   # rev/s, ramp half-width of the friction term
    cog_pct: float = 100.0        # % of the cogging map removed / fed forward
    cap: float = 0.05             # N*m, output clamp

    @property
    def kp(self):
        return (2 * math.pi * self.wn_hz) ** 2

    @property
    def kv(self):
        return 2 * self.zeta * 2 * math.pi * self.wn_hz

    @property
    def kf(self):
        return self.kf_pct / 100.0 * 2 * rig.G_REF


class DiffVelocity:
    """Velocity from position differences, computed on the Pi.

    Why not the controller's velocity register: at 26.8 Hz it lags the
    position by 34 deg and reads 16 % low (heavily filtered inside moteus),
    while the position register matches the raw encoder to 0.4 deg
    (change_log step 7). That lag made wn 20 oscillate. The first-difference
    lags half a cycle (~0.9 ms at 573 Hz); its quantization noise is
    1/16384 rev per cycle (~0.035 rev/s per count at 1.74 ms).
    alpha: EMA weight of the new difference (1.0 = no smoothing)."""

    def __init__(self, alpha=1.0):
        self.alpha = alpha
        self.x = None
        self.v = 0.0

    def update(self, x, dt):
        if self.x is not None and dt > 0:
            raw = (x - self.x) / dt
            self.v += self.alpha * (raw - self.v)
        self.x = x
        return self.v


class CoggingMap:
    """Torque needed to turn [N*m] vs raw encoder angle, linear interpolation.
    The map's mean (a friction-like offset of the sweep) is removed."""

    def __init__(self, table):
        t = [0.0 if v is None else v for v in table]
        m = sum(t) / len(t)
        self.t = [v - m for v in t]
        self.n = len(t)

    def __call__(self, theta):
        u = (theta % 1.0) * self.n - 0.5
        i = math.floor(u)
        f = u - i
        return self.t[i % self.n] * (1.0 - f) + self.t[(i + 1) % self.n] * f

    @classmethod
    def load(cls, path=rig.COGGING_MAP):
        d = json.loads(path.read_text())
        return {int(k): cls(v["cogging_map_Nm"]) for k, v in d["motors"].items()}


class P2PLaw:
    def __init__(self, gains, cogging):
        self.g = gains
        self.cog = cogging                 # {motor: CoggingMap}
        self.reset()

    def reset(self):
        """Call at engage: observers restart at rest, positions re-zero."""
        self.z = {1: None, 2: None}
        self.x0 = None
        # last values, for logging and display
        self.d = {1: 0.0, 2: 0.0}
        self.f = {1: 0.0, 2: 0.0}
        self.cog_ff = {1: 0.0, 2: 0.0}
        self.err = 0.0

    def step(self, meas, dt):
        """meas: {k: (x, v, tq, theta)}. dt: seconds since the previous step.
        Returns {k: tau command [N*m]}."""
        g = self.g
        a = min(1.0, g.dob_g * dt)
        c_cog, c_fric = g.cog_pct / 100.0, g.fric_pct / 100.0
        for k in rig.MOTORS:
            x, v, tq, th = meas[k]
            self.cog_ff[k] = c_cog * self.cog[k](th) if c_cog else 0.0
            i_in = tq - self.cog_ff[k]
            kk = g.dob_g / rig.G[k]
            if self.z[k] is None:
                self.z[k] = i_in + kk * v          # d = i_in: at rest, all of it
            self.z[k] += a * (i_in + kk * v - self.z[k])
            self.d[k] = self.z[k] - kk * v
            fr = rig.FC[k] * max(-1.0, min(1.0, v / g.fric_vsat))
            self.f[k] = -(self.d[k] - c_fric * fr)
        if self.x0 is None:
            self.x0 = {k: meas[k][0] for k in rig.MOTORS}
        self.err = (meas[1][0] - self.x0[1]) - (meas[2][0] - self.x0[2])
        derr = meas[1][1] - meas[2][1]
        com = g.kf * (self.f[1] + self.f[2])
        diff = g.kp * self.err + g.kv * derr
        ddx = {1: 0.5 * (com - diff), 2: 0.5 * (com + diff)}
        out = {}
        for k in rig.MOTORS:
            tau = ddx[k] / rig.G[k] + self.d[k] + self.cog_ff[k]
            out[k] = max(-g.cap, min(g.cap, tau))
        return out
