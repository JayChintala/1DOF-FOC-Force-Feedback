"""
Rig constants: the single place for every number that describes this rig.
Each value says where it was measured (moteus/change_log.md).

Units throughout the moteus code: position rev, velocity rev/s, torque N*m.
"""
from pathlib import Path

HERE = Path(__file__).resolve().parent
DATA = HERE / "data"
LOGS = HERE / "logs"

MOTORS = (1, 2)                       # moteus CAN IDs
BUS = {1: "moteus1", 2: "moteus2"}    # SocketCAN interface per motor (pi_setup/)
OTHER = {1: 2, 2: 1}

# Torque constant, N*m/A (step 3: 50 ms 0.5 A burst, torque reg / measured q)
KT = {1: 0.02650, 2: 0.02693}

# Plant: G = 1/J in rev/s^2 per N*m, fitted against MEASURED torque (step 4b)
G = {1: 2500.0, 2: 2770.0}
G_REF = max(G.values())               # Kf 100 % = 2*G_REF: pair feels like the lighter motor

# Coulomb friction, N*m (step 4b fast trials ~5 mN*m; 4c slow: 10.0 / 4.4)
FC = {1: 5e-3, 2: 5e-3}
FRIC_V_SAT = 0.2                      # rev/s: friction model saturates (sat(v / V_SAT)).
                                      # Was 0.05: with Pi velocity (quantization ~0.035 rev/s)
                                      # --fric 100 hunted hands-off (change_log step 8)

# Cogging map vs raw encoder angle (reg 0x050), 2048 bins/rev (step 4c)
COGGING_MAP = DATA / "cogging_map_2026-11-30.json"

# Config saved on both controllers (step 3); the code checks against these
CONFIG_MAX_CURRENT_A = 5.0
CONFIG_MAX_VELOCITY = 10.0            # rev/s (5 until 2026-12-01)

# Noise at rest (step 5): measured torque std, velocity std
TQ_NOISE = 0.95e-3
VEL_NOISE = 0.013
