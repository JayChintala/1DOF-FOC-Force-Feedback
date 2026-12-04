# moteus rig: change log

Everything done on the moteus rig, in order: code and config changes, tests,
results, problems and their fixes. **Newest entry at the bottom.** Use it to
find out when something changed and why, before debugging.

Each entry has: **What / Why**, **Changes** (files, config, Pi setup), **Results**,
and **Open** (what it left unresolved). Commits are given where there is one.

---

## Current state (update with every entry)

- **Branch:** `moteus` (from `feature/p2p-dob-bilateral` at `7036ace`).
- **Plan step:** 8 (user hand tests) in progress; paused for the bus upgrade.
- **Operating point:** `p2p_moteus.py --wn 10 --kf 150` (g 80, ζ 1, cogging 100 %,
  friction 0, Pi-side velocity, cap 0.1). Felt inertia 0.34–0.48× the handle
  rotor (as light as the STM teleop), felt friction 6–7 mN·m. Kf 200 and any
  `--fric` at Kf 150 buzz: limited by stability margin, i.e. **loop delay**.
- **Next (root cause):** 120 Ω termination (user, 2026-12-02), then CAN-FD at
  5 Mbit/s with BRS, re-measure the delay budget and the torque-reading lag,
  then re-find the Kf / ωn limits. Expected ~930 Hz (2026-12-01 budget).
- **Decided not to do:** friction-term workarounds (reverted `4410683`);
  shrinking the command frame (48 → 32 B saves ~0.14 ms at 1 Mbit, ~0.03 ms at
  5 Mbit, and would drop the controller-side torque cap).
- **Torque:** cap 0.1 N·m at the saved 5 A. Burst runs: `--max-current 20 --cap ≤ 0.5`
  (RAM only, restored at exit), hold trip above 0.13 N·m for 2 s.
- **Pi:** new power supply 2026-12-01 (it was under-voltage and throttling).
- **Loop:** ~600 Hz (44-byte command padded to 48 at 1 Mbit/s; CAN wire time ~50 %
  of the cycle, USB/adapter ~32 %, Pi ~10 %; law 29 µs).
- **Known sensing lags (step 7):** moteus velocity register 34° behind position
  at 26.8 Hz (do not use it in the law); torque reading ~2 ms behind command.
  Sim (`p2p_sim.py`) is calibrated to these and predicts the limit at ωn ≈ 30–40.
- **Plant (vs measured torque):** G₁ ≈ 2500, G₂ ≈ 2770 rev/s² per N·m
  (J 6.3e-5 / 5.75e-5 kg·m²); Coulomb ≈ 5 mN·m (fast trials), 10.0 / 4.4 mN·m
  at 0.125 rev/s; cogging ≈ 7.4 / 7.9 mN·m rms, 42–45 pk-pk, repeatable
  (map in `data/cogging_map_2026-11-30.json`).
- **Hardware:** 2× mj5208 on moteus c1, IDs 1 and 2, each on its own fdcanusb
  (`moteus1`, `moteus2`). Bare motors, no arm. 24 V supply.
- **CAN:** 1 Mbit/s, CAN-FD frames without bit-rate switch. No termination
  at the c1 end yet.
- **Controller config (both, saved to flash):** factory + `servopos` limits
  nan, `servo.max_current_A` 5, `servo.max_velocity` 10 (5 until 2026-12-01), `servo.timeout_mode` 0;
  motor 2 also `id.id 2`. Dumps: `config/idN_factory_*.cfg`, `config/idN_step3_*.cfg`.
- **Torque command path:** position mode, kp = kd = 0, feedforward torque
  (current mode has **no watchdog**; see step 3).
- **Control code:** `p2p_moteus.py` + `p2p_law.py` + `moteus_raw.py` + `rig.py`
  (step 6, fixes in steps 7–8).

## Plan (approved 2026-11-30)

Port the P2P DOB bilateral law (CHANGE 9/10 on the STM boards) to moteus, with
the law running **on the Pi**. Stock moteus firmware cannot run custom control
code or hear another controller, so no firmware change: the Pi reads both
motors each tick, runs both disturbance observers and the P2P law, and sends a
torque command to each.

| # | Step | Status |
|---|---|---|
| 0 | Comms: adapters named, IDs set, CAN-FD at boot | done (1 Mbit/s; termination deferred) |
| 1 | Read-only survey: firmware, config backups, limits | **done** |
| 2 | Loop-rate gate: ≥ 1 kHz pass, ~500 Hz marginal | **done: 931 Hz raw sockets, 469 Hz moteus library** |
| 3 | Config: remove ±1 rev limits, torque cap, velocity limit, watchdog behaviour; save; before/after dumps in `config/` | **done** |
| 4 | Plant ID per motor: G (accel per N·m), Coulomb friction, cogging map | **done** |
| 5 | Sim: copy of `p2p_sim.py` with the measured plant and Pi-loop delay, to pick starting gains | **done** |
| 6 | Port the law: `p2p_moteus.py`, from the CHANGE 9/10 P2P branch, same safety gates; CSV in physical units (see entry) | **done** |
| 7 | Hands-off engage at a low torque cap: buzz, gap at rest, drift | **done** (found + fixed velocity-lag oscillation) |
| 8 | Hand tests (user): free, taps/holds, rigid vs soft, A/B scorecard vs STM P2P | |
| 9 | Log results here and in `../Peer_to_Peer/testing.md`; commit | |

---

## 2026-11-30: CAN adapter bring-up on the Pi

**What / Why.** First connection of the moteus kit to the Pi.

**Results / problems hit, in order:**

1. **moteus does not show up as a USB device.** Only the fdcanusb does
   (`1209:2323`, driver `gs_usb` → a SocketCAN interface, plus `cdc_acm` →
   `/dev/ttyACMn`). The controllers are reached over CAN through it.
2. **The Pi's `can0` was the Waveshare CAN HAT, not the fdcanusb.** The HAT
   (`mcp251xfd`, SPI, classic CAN 1 Mbit/s) carries the STM ESCs and is brought up
   by `can-up@can0.service`. The fdcanusb appeared as `can1`, DOWN.
3. **Adapter hung (serial CA2C6A7F).** After an ESC was unplugged, the adapter
   dropped off USB (`usb 1-1.4: USB disconnect`) and would not come back: LED
   lit, but every USB port read `not attached`, even after a hub reset, a cold
   reboot and two other cables. It enumerated at once on the Windows PC
   (`USB\VID_1209&PID_2323\CA2C6A7F`), and then on the Pi when plugged in with
   **no CAN lead**. Connecting the CAN lead afterwards was fine.
   - **Cause (inferred):** with the CAN lead connected to a powered c1 before
     USB, the adapter powers up half-way (LED on, USB dead).
   - **Rule:** plug the adapter's USB in **first**, then the CAN lead.
4. **Pi under-voltage** was logged at boot once (`hwmon: Undervoltage detected`,
   `throttled=0x50000`). Not seen after the cold reboot (`0x0`). A weak supply can
   drop USB devices; worth an official 5.1 V / 3 A supply.
5. **The CAN HAT was pulled with the Pi powered.** `mcp251xfd` then floods
   `CRC read error` until reboot. Harmless, but don't hot-plug HATs. The HAT is
   currently **off** the Pi, so the STM ESCs have no bus until it's refitted
   (Pi powered off).

## 2026-11-30: moteus Python package and CAN IDs

**Changes.**
- `pip3 install --user --break-system-packages moteus` on the Pi → moteus
  1.1.3 in `~/.local` (same place as python-can 4.6.1). `moteus_tool` is in
  `~/.local/bin`, not on PATH.
- Motor 2's controller: `id.id` 1 → **2**, saved with `conf write`.

**Problems hit:**
- **`moteus_tool` defaults to `can0`**, which was the STM HAT. Always pass
  `--can-chan`.
- **`moteus_tool --info` hung.** Cause: it uses bit-rate switch (5 Mbit/s data),
  which fails on this rig (see the termination entry). Works with `--can-disable-brs`.
- **The first ID change was lost on power-up.** Bug in my script:
  `conf set id.id 2` takes effect **immediately**, so the controller answers its
  "OK" from ID 2. The script was waiting on ID 1, timed out, and **never sent
  `conf write`**. After the ESC was reseated (power-cycled) it came back as ID 1.
  - **Fix:** after `conf set id.id N`, open a new `Controller(id=N)` and send
    `conf write` from there; check that its "OK" is read.
  - The diagnostic-stream replies can also arrive **one behind** (a leftover
    "OK" from the previous command). Read until the queue is empty before
    trusting a `conf get`.
  - Verified: `conf write` → `OK`, and `conf get id.id` → `2`. Survived the
    later sessions (motor 2 still answers as ID 2).

## 2026-11-30: Pi interface names and CAN-FD bring-up

**What / Why.** The kernel names `canN` in plug-in order, so names swapped as
adapters were replugged, and with the HAT off an adapter took `can0`, where
`can-up@can0` would set it to classic CAN. Fixed names keyed on the adapter
serial, and a bring-up that also runs on hot-plug.

**Changes** (Pi system files; repo copies + `install.sh` in `pi_setup/`, commit
`fd652ea`):

| File on the Pi | Does |
|---|---|
| `/etc/systemd/network/10-moteus1.link` | adapter 480A42AE → `moteus1` |
| `/etc/systemd/network/10-moteus2.link` | adapter CA2C6A7F → `moteus2` |
| `/etc/systemd/system/moteus-can-up@.service` | CAN-FD 1M/5M, txqueuelen 1000, up; `WantedBy` the netdev device, so it runs on hot-plug |
| `/usr/local/bin/moteus-can-check` | after bring-up: broadcast query, log which ID answered (warns if adapters are swapped between ESCs) |

- Names are by **motor** (user's choice). That relies on each adapter staying
  on its ESC; the check catches a swap.
- `restart-ms` is not set: `gs_usb` rejects it.
- The HAT keeps `can0`/`can1`; `can-up@can0` is unchanged.

**Results.** After re-enumerating both adapters: `moteus1` and `moteus2` UP,
`<FD> bitrate 1000000 dbitrate 5000000`, qlen 1000; the check passes for both.

## 2026-11-30: First spin tests

**What.** 0.5 rev/s for 3 s, `maximum_torque` 0.3 N·m, then stop.

**Results.**
- Motor 2 (first run, as ID 2 on the first adapter): 0.45–0.69 rev/s, torque
  ≤ 0.03 N·m. Stopped at exactly 1.00 rev with **code 103** = position limit
  reached (`servopos.position_max 1`). Not a fault.
- Motor 2 later: refused to start with **fault 39** = start outside limit
  (position read −1.955 rev). Fixed for the session with
  `set_output_nearest(position=0)` (RAM only, moves nothing). Then spun
  0.01 → 1.00 rev at 0.48–0.61 rev/s, torque ≤ 0.04 N·m.
- **Takeaway:** the dev-kit ±1 rev limits block free rotation and can block
  start-up. Removing them is plan step 3.

## 2026-11-30: 5 Mbit/s data phase fails; running at 1 Mbit/s

**What / Why.** After re-enumeration, motor 2 stopped answering BRS frames.

**Results.**
- Same request, three frame types, on `moteus2`: classic CAN ✅, CAN-FD without
  BRS ✅, CAN-FD with BRS (5 Mbit/s data) ❌ (receive error counter 120–127).
- 20 queries per link, with BRS: `moteus1` 1/20 (tx errors 161), `moteus2` 0/20.
  Without BRS: `moteus1` 20/20.
- **Cause:** termination. Each bus is adapter ↔ one c1; the fdcanusb has its
  120 Ω on (`termination 120`), but the **moteus c1 has no termination**, and it
  has a single CAN connector. One terminator works at 1 Mbit/s, not at 5.
- **Fix options:** a 120 Ω across CAN-H/CAN-L at the c1 end (splice, or a JST
  3-way junction with a resistor plug, kept within a few cm of the c1). Check:
  ~60 Ω between H and L with power off.
- **Decision (user):** stay at **1 Mbit/s** for now. All code sends without
  BRS. `moteus-can-check` changed to send `##0.` (no BRS) frames; the link's
  `dbitrate` stays 5M, unused.

## 2026-11-30: Step 1, read-only survey

**Results.**
- `--info` (both): firmware `c412a14f861bdb496618f00f515f25caa35e19ef`, clean,
  built 2026-11-09. Serials `AEEARFQwUBkgOTNO` (ID 1), `ACgAPFQwUBggOTNO` (ID 2).
- Full configs: `config/id1_factory_2026-11-30.cfg`, `config/id2_factory_2026-11-30.cfg`
  (2122 lines each). They differ only in uuid, `id.id`, and per-motor
  calibration (R 0.0624 / 0.0628 Ω, Ld/Lq, Kv 310.6 / 309.6, encoder offsets).
- Settings that matter (both):

  | Setting | Value | Note |
  |---|---|---|
  | encoder | onboard, 16384 counts/rev, PLL 200 Hz | |
  | `motor.poles` | 14 | |
  | `motor.cogging_dq_scale` | 0 | moteus cogging comp off |
  | `servopos.position_min/max` | −1 / +1 rev | remove in step 3 |
  | `servo.max_current_A` | 20 | lower in step 3 |
  | `servo.max_velocity` | 10 rev/s | lower in step 3 |
  | `servo.default_timeout_s` | 0.1 s | watchdog on |
  | `servo.timeout_mode` / `timeout_max_torque_Nm` | 12 / 5 N·m | behaviour on watchdog: look up before step 3 |
  | `servo.pid_position` kp / kd | 4 / 0.1 | onboard PD (not used by the P2P law, which commands torque) |
  | `servo.pwm_rate_hz` | 30000 | |
  | `servo.max_voltage` | 30 V | supply is 24 V |

## 2026-11-30: Step 2, loop-rate gate

**What / Why.** The P2P law runs on the Pi, so the loop rate and delay limit the
coupling stiffness (STM build: 1 kHz, ~1 ms peer delay; sim stability limit
Kv = 2ζωn ≈ 500 /s). Nothing in these tests makes torque (query only, or
current mode at 0 A).

**Changes.** `tools/loop_rate_test.py` (moteus library; commit `fd652ea`),
`tools/raw_loop_rate_test.py` (raw SocketCAN, prebuilt frame).

**Results** (5 s per variant, `taskset -c 2,3`, 1 Mbit/s, no missed replies or
timeouts in any run):

| Path | Variant | Rate | p50 | p99 | max |
|---|---|---|---|---|---|
| moteus library | query, sequential | 370 Hz | 2.69 ms | 2.90 | 3.37 |
| moteus library | query, both buses in parallel | 530 Hz | 1.87 | 2.03 | 2.31 |
| moteus library | 0 A command + query, sequential | 311 Hz | 3.18 | 3.77 | 4.29 |
| moteus library | 0 A command + query, parallel | **465 Hz** | 2.13 | 2.35 | 2.64 |
| moteus library, SCHED_FIFO 50 | 0 A command + query, parallel | 469 Hz | 2.11 | 2.33 | 2.59 |
| **raw SocketCAN** | 0 A command + query, parallel | **931 Hz** | **1.05** | **1.35** | 1.81 |

- candump of one library cycle: command → reply ≈ **0.62 ms** on the bus
  (20-byte command, 24-byte reply, at 1 Mbit/s, plus controller turnaround);
  reply → next command ≈ 1.0–1.4 ms on the Pi.
- **The moteus Python library is the bottleneck** (~1 ms per cycle of host
  overhead); RT priority does not help. Raw sockets halve the cycle time.
- **Gate: just under the 1 kHz pass** with raw sockets, marginal with the
  library. Decision for step 6: the P2P loop uses its own thin raw-SocketCAN
  layer (prebuilt frames, one socket per bus), not the moteus library. The
  library stays for config and one-off tools.
- More headroom later, if needed: BRS at 5 Mbit/s once terminated (shorter frames
  on the bus), and trimming the query to only the registers the law needs.

**Open.** The command used here is current mode (mode 9, d/q in A). The law
will command **torque**; whether that is current mode with q = τ/Kt, or position
mode with kp = kd = 0 and feedforward torque, is decided in step 3/6 (position
mode needs the limits removed first).

## 2026-11-30: Branch `moteus`

All moteus work continues on branch **`moteus`**, created from
`feature/p2p-dob-bilateral` at `7036ace` (so the two earlier moteus commits,
`fd652ea` and `7036ace`, are on both branches). The Pi checkout is on `moteus`.

## 2026-11-30: Step 3, controller config

**What / Why.** Remove the dev-kit position limits (they stopped both spin tests
and caused fault 39), lower the current and velocity caps to bench-haptics
values, and make the watchdog leave the motor limp.

**Docs checked first** (mjbots reference: configuration, registers, limits,
control-modes):
- `servopos.position_min/max`: NaN disables. Fault 39 = position control
  started outside them; code 103 = limiting at a bound (not a fault).
- `servo.max_current_A`: hard cap on phase current (code 99 while limiting).
- `servo.max_velocity`: soft; torque is cut in the direction that adds speed,
  reaching 0 at `max_velocity + max_velocity_derate` (code 96).
- `servo.timeout_mode`: 0 = stopped (driver off), 10 = decelerate and hold,
  12 = "zero velocity" (not described further), 15 = brake.
- Watchdog (`servo.default_timeout_s`; per-command `watchdog_timeout`, 0 =
  use default, NaN = none) is documented for **position-mode** commands only.
- Per-command `maximum_torque` (reg 0x025) caps torque in position mode;
  default derived from `servo.max_current_A`.
- Not documented: a Kt formula, and whether limits/watchdog apply in current
  mode. Both measured below.

**Torque constant** (50 ms, q = 0.5 A burst, torque register ÷ measured q;
motors moved ≤ 0.012 rev):

| | Kt |
|---|---|
| ID 1 | 0.02650 N·m/A |
| ID 2 | 0.02693 N·m/A |

**Changes** (both controllers, saved to flash with `tools/conf.py`, every set
and the write answered "OK"):

| Setting | Factory | New |
|---|---|---|
| `servopos.position_min` / `max` | −1 / +1 | nan / nan |
| `servo.max_current_A` | 20 | 5 (≈ 0.13 N·m) |
| `servo.max_velocity` | 10 | 5 rev/s (torque → 0 at 7) |
| `servo.timeout_mode` | 12 | 0 (driver off → limp) |
| `servo.default_timeout_s` | 0.1 | unchanged |

- Full dumps after the change: `config/id1_step3_2026-11-30.cfg`,
  `config/id2_step3_2026-11-30.cfg`. `diff` against the factory dumps shows
  exactly these 5 lines and nothing else.
- New tool `tools/conf.py`: get / set / write with the read queue flushed
  before each command and every "OK" checked (the failure mode that lost the
  first `id.id` write). Refuses to change `id.id`.
- Restore factory: `moteus_tool --force-transport pythoncan --can-disable-brs
  --can-chan moteusN -t N --write-config config/idN_factory_2026-11-30.cfg`,
  then `conf write`.

**Behaviour checks** (zero torque throughout; one command, then 0.3 s silence):

| Command | Start at −4.8 rev (motor 1) | +20 ms | +320 ms |
|---|---|---|---|
| position mode, kp = kd = 0, ff 0 | no fault | mode 10 | **mode 11 (timeout, driver off)** |
| current mode, q = d = 0 | no fault | mode 9 | **mode 9: no watchdog** |

Same result on motor 2.

- **Decision:** the P2P loop commands torque as **position mode with
  position = NaN, kp_scale = kd_scale = 0, feedforward_torque = τ**, with
  `maximum_torque` set per command. In current mode a stalled Pi would leave
  the last current applied indefinitely.

**Open.**
- Persistence across a power cycle not yet confirmed for the new values
  (the write answered OK; motor 2's `id.id` did persist).
- Whether `servo.default_velocity_limit` / `default_accel_limit` affect a
  NaN-position, kp = kd = 0 command is not documented; check in step 4
  (torque response should match τ / J with no trajectory shaping).

## 2026-11-30: Step 4a/4b, torque path check and plant ID

**What / Why.** The law needs G = 1/J and Coulomb friction per motor in rev and
N·m. 4a checks that commanding torque through position mode (kp = kd = 0, ff
torque; chosen in step 3 for the watchdog) behaves like current mode.

**Changes.** `tools/plant_id.py` (commits `…plant_id` series on `moteus`). Each
trial from rest: +τ until 3 rev/s, then −τ for the same time, then 0.4 s at
0 torque; both phases move the same way, so
J = (τ₁ − τ₂)/(a₁ − a₂) and friction comes from (a₁ + a₂). Accelerations from
a quadratic fit of position (first 10 ms of each phase dropped). Every trial is
run in both paths, alternating order.

**Problems hit.**
- **10 mN·m does not break the shaft away** (peak 0.13 rev/s in 250 ms). Static
  friction + cogging > 10 mN·m. Levels raised to 20/30/40 mN·m.
- NaN samples in replies broke plain means/fits → nan-safe; a slice bug took
  phase-1 samples by whole-trial length (empty → NaN summary). Both fixed.

**Results** (`logs/plant_id_20261130_192221`, 3 levels × 4 reps × 2 signs × 2
paths, 24 trials per motor and path; scatter is ± std over trials):

*4a, torque path:*

| | measured q·Kt / command | torque reg / command |
|---|---|---|
| ID 1 current mode | 0.844 | 0.847 |
| ID 1 position mode | 0.829 | 0.833 |
| ID 2 current mode | 0.838 | 0.828 |
| ID 2 position mode | 0.830 | 0.823 |

- **Both paths deliver the same torque** (within 2 %), and G (below) agrees
  within ~4 %. → Position mode costs nothing in the torque path. Its library
  frame is longer (2.0 vs 1.6 ms per sample here); irrelevant once the loop
  uses raw sockets.
- **Measured torque is ~83 % of command while accelerating** (99 % at
  standstill, step 3 burst). Cause not known (current-loop tracking at speed?).
  The observers use **measured** torque, as the STM build used measured Iq, so
  this does not bias the law, but G must be fitted against measured torque.

*4b, plant, fitted against measured torque:*

| | G [rev/s² per N·m] | J [kg·m²] | Coulomb [mN·m] | G by level 20 / 30 / 40 mN·m |
|---|---|---|---|---|
| ID 1 position mode | 2442 ± 331 | 6.5e-5 | 4.98 ± 2.31 | 2034 / 2590 / 2521 |
| ID 1 current mode | 2553 ± 479 | 6.2e-5 | 4.94 ± 2.10 | 2000 / 2615 / 3016 |
| ID 2 position mode | 2777 ± 191 | 5.7e-5 | 5.44 ± 2.44 | 2632 / 2842 / 2818 |
| ID 2 current mode | 2755 ± 202 | 5.8e-5 | 5.14 ± 2.26 | 2755 / 2871 / 2565 |

(Against commanded torque the same data give G 2210–2476, ~15 % lower.)

- Motor 1's G drops at 20 mN·m: trials cover only ~0.1 rev, so cogging
  (below, 42–45 mN·m pk-pk) biases short trials. Use G₁ ≈ 2500, G₂ ≈ 2770.
- In the law's units: G_rad = 2π·G_rev → about 1.57e4 / 1.74e4 rad/s² per N·m.

## 2026-11-30: Step 4c, cogging and friction map

**What / Why.** On the STM rig, ripple seen by the observers was reported as
hand force (CHANGE 10). Measure it here first.

**Changes.** `tools/cogging_map.py`: both shafts follow a slow ramp with the
onboard position loop (0.125 rev/s, 2 rev each way, cap 0.1 N·m), torque vs
**raw encoder angle** (reg `0x050`, absolute within a rotor rev, so the map
survives power-ups and re-zeroing; verified `position mod 1` = `0x050`).
Map saved: `data/cogging_map_2026-11-30.json` (2048 bins/rev, average of the
two runs).

**Results** (two runs, `logs/cogging_20261130_192456` and `_192548`):

| | cogging rms | pk-pk | friction at 0.125 rev/s |
|---|---|---|---|
| ID 1 | 7.41 / 7.37 mN·m | 44.6 / 42.3 | 10.13 / 9.98 ± 1.7 mN·m |
| ID 2 | 7.91 / 7.90 mN·m | 41.9 / 40.3 | 4.39 / 4.45 ± 1.9 mN·m |

- Harmonics (both motors, mN·m): **14/rev ≈ 8–9** (2 × 7 pole pairs:
  electrical, not slot cogging), **84/rev ≈ 4.2–4.4** (slot cogging, lcm(12,14)),
  28/rev ≈ 3, 48/rev ≈ 2.1–2.5, then ≤ 1.6.
- **Repeatable:** run-to-run correlation 0.995 / 0.996; compensating one run
  with the other's map leaves 0.72 / 0.68 mN·m rms (≈ 10 %).
- **Large relative to everything else:** pk-pk is 4–9× Coulomb friction, and
  ~30× the STM motors' cogging (12/rev ≈ 22 mA ≈ 1.3 mN·m). Without
  compensation the observers would report ±20 mN·m of fake hand force.
  → The P2P port needs cogging compensation from the start (as CHANGE 10),
  using this map.
- Motor 1's friction at slow speed (10 mN·m) is about 2× motor 2's and 2× its
  own fast-trial value; possibly bearing drag. Worth re-checking.

**Open.**
- Map stability across a power cycle (expected, since it is keyed to the
  absolute encoder; not yet tested).
- moteus has built-in cogging compensation (`motor.cogging_dq_comp`, scale
  `motor.cogging_dq_scale`, currently 0). Not investigated; doing it on the
  Pi keeps it visible and tunable like CHANGE 10.

## 2026-11-30: Step 5, simulation (`p2p_sim.py`)

**What / Why.** Choose safe starting gains, and see how much the Pi-loop timing
(one central loop; every sample is one period old when it acts) costs against
the STM build (own data fresh, peer ~1 ms old).

**Changes.** `moteus/p2p_sim.py`, a port of `ESC_based/software/p2p_sim.py`.
Same law (CHANGE 9/10: DOB, RFOB, common/differential split, per-side G,
cogging removed from the observer input and fed forward), in rev / N·m, with
the measured plant. Full model list is in its docstring. Data it reads:
`data/cogging_runs_2026-11-30.json` (the two sweeps separately; plant = run A,
controller = run B, so the ~10 % map mismatch is in the sim).

**Noise inputs** (measured from the 0 N·m settle phases of
`logs/plant_id_20261130_192221`, shaft at rest): measured torque std
**0.95 mN·m** per sample (STM equivalent ≈ 0.53 mN·m), velocity std
**13 mrev/s**.

**Scenarios** (scaled from the STM sim; pushes 30 mN·m so they stand above the
cogging peaks): hands-off kick (30 mN·m, 5 ms), at rest, hold motor 2 + push
motor 1, hand sweeps motor 1 at 3 Hz ± 0.15 rev, hand pushes motor 2 into a
stiff wall.

**Results** (default timing: 931 Hz ± 0.08 ms, command applied 0.3 ms after
send, 1 kHz current loop, torque gain 0.85):

| Gains | kick ring | rest drift | hold/push gap pk / ss | free: gap rms, hand rms | wall: hand / wall |
|---|---|---|---|---|---|
| g 80, ωn 20, ζ 1, Kf 50 (STM op point) | 0 | 0.2 mrev | 3.0 / 1.9 mrev | 2.7 mrev, 53 mN·m | 17.6 / 15.5 mN·m |
| same, **no cogging comp** | 0 | **15.6 mrev** | 2.7 / 1.3 | 2.8, 53 | 22.1 / **0** (never reaches the wall) |
| same, friction comp 100 % | 0 | 0.2 | 3.9 / 1.5 | 2.9, 56 | 17.7 / 16.3 |
| ωn 10 | 0 | 0.2 | 11.0 / 6.6 | 10.9, 55 | 16.8 / 11.2 |
| Kf 100 | 0 | 0.1 | 3.6 / 1.5 | 1.2, **24** | 18.0 / 10.0 |
| Kf 150 | 0 | 1.1 | 4.0 / 1.8 | 1.0, **17.5** | 17.5 / 16.8 |

- **Cogging compensation is required:** without it the shafts drift 15.6 mrev
  (~6°) into cogging detents at rest, and a push never reaches the wall.
- **Kf sets the felt inertia** as designed: hand torque in the 3 Hz sweep 53 →
  24 → 17.5 mN·m rms for Kf 50 → 100 → 150 %. Kf 50 % feels like both rotors.
  Kf ≥ 300 % adds rest drift (5–7 mrev; noise-driven common-mode wander).
- ωn sets the gap: hold/push steady gap 6.6 / 1.9 / 0.8 mrev at ωn 10 / 20 / 30.

**Stability limits** (instability = ringing that saturates the 0.1 N·m cap):

| Loop | ωn (ζ 1, g 80, Kf 50) | Kf (ωn 20) | g (ωn 20) |
|---|---|---|---|
| 931 Hz (raw sockets) | ok ≤ 40 Hz, unstable 60 | ok ≤ 500 %, ringing 800 % | ok ≤ 500, unstable 1000 |
| 469 Hz (moteus library) | unstable 40 Hz | ringing 500 %, unstable 800 % | unstable 500 |
| 2 kHz (hypothetical) | (ωn 10/20 same as 931 Hz) | | |

- At 931 Hz the limit is **Kv = 2ζωn ≈ 500 /s**, the same as the STM sim. The
  STM operating point (ωn 20) keeps the same 2× margin here.
- The library rate (469 Hz) halves the margin → confirms the raw-socket loop.

**Caveats.** No structural modes (the STM sim missed the real 57 Hz buzz, so
treat these margins as optimistic, as there). Current-loop bandwidth (1 kHz)
and the cause of the 0.85 torque gain are assumed, not measured. The hand is a
spring-damper, not a person.

**Starting gains for steps 7–8.** Hands-off first run: g 80, **ωn 10**, ζ 1,
Kf 50 %, cap **0.05 N·m**. Then ωn 20 (the STM op point), then Kf 100 % (half
the felt inertia), cap 0.1 N·m. Cogging comp on from the start, friction comp off.

## 2026-11-30: Step 6, the P2P code

**What / Why.** The P2P law on the Pi, with its own lean CAN layer (step 2: the
moteus library halves the loop rate; step 5: that halves the stable gain range).

**Changes** (all new, in `moteus/`):

| File | What |
|---|---|
| `rig.py` | Every rig constant, each with its source step: IDs, interfaces, Kt, G, G_REF, FC, friction saturation, cogging-map path, config caps, noise. |
| `p2p_law.py` | `Gains`, `CoggingMap`, `P2PLaw`: the CHANGE 9/10 law in rev / N·m. **Shared by the sim and the run script**, so what is simulated is what runs. |
| `moteus_raw.py` | Raw SocketCAN driver: one socket per bus with a kernel filter for that motor's replies; prebuilt command (only the 4 feedforward-torque bytes change per cycle); multiplex reply parser with moteus's integer scaling; `cycle()` sends both and waits for both. |
| `p2p_moteus.py` | Preflight, engage, loop, trips, guides, logging (below). |
| `p2p_sim.py` | Now imports `p2p_law` and `rig` (its own law copy removed). Output identical to before the refactor (same table to every digit). |

**Command frame** (every cycle, each motor): mode 10; position NaN, velocity 0,
**feedforward torque τ**, kp_scale 0, kd_scale 0, maximum_torque = cap;
watchdog (default 20 ms); plus a query of mode, position, velocity, torque,
voltage, temperature, fault, and raw encoder angle (0x050, for the cogging map).

**`moteus_raw.py --selftest`** (on the Pi, query only): command bytes identical
to the library's `make_position` for τ = 0, 0.0123, −0.05; live replies from
both motors parsed identically to `moteus.parse_registers`. **PASS.**
- Bug it caught: moteus **scales integer registers** (voltage int8 is 0.5 V per
  count). The first parser returned raw integers (voltage would have read
  49 V and tripped). Fixed with a per-register scale table; unknown integer
  registers raise.

**`p2p_moteus.py` behaviour:**
1. **Preflight** (one query each): reply present, no fault, 20–28 V, < 50 °C;
   a controller not in mode 0 gets a stop.
2. **Engage:** command 0 torque until both |v| < 0.02 rev/s for 0.5 s
   (15 s timeout), then reset the observers (start at rest) and zero the gap.
3. **Loop**, as fast as the bus allows (~1 kHz expected): send both commands,
   wait ≤ 4 ms for both replies, step the law with the measured dt.
4. **Trips** (stop both, exit 1): 3 cycles running with no reply from a
   motor; controller fault; mode not 10 (mode 11 = the moteus watchdog fired);
   |v| > 4 rev/s; |gap| > 0.25 rev (not in dry run: shafts are not coupled);
   |measured torque| > 1.5 × cap + 10 mN·m; > 60 °C; supply outside 20–28 V.
5. **Exit** (end, trip, Ctrl+C, any exception): stop ×3 to both. Independently,
   the 20 ms watchdog turns a controller off if this process stops sending.
6. **`--dry-run`:** everything runs and is logged, but 0 torque is sent.
7. GC disabled during the loop; `--rt` tries SCHED_FIFO.

**Log format (changed from the STM CSV on purpose).** `p2p_ab.py` and the
STM `RunLog` columns are in counts (4000/rev) and A, and the analysis assumes
the STM ripple orders; feeding it moteus data would give wrong numbers
silently. Instead: one row per Pi cycle, both motors, in rev / rev/s / N·m:

| Column | Meaning |
|---|---|
| `t_s`, `dt_ms` | time since engage; this cycle's period |
| `phase` | guide phase name (empty without `--guide`) |
| `xN`, `vN` | position (rev, zeroed at engage), velocity (rev/s) |
| `tqN`, `cmdN` | measured torque, commanded torque (0 in dry run) [N·m] |
| `thN` | raw encoder angle (rev) |
| `dN`, `fN`, `cogN` | observer disturbance, estimated external torque, cogging feedforward [N·m] |
| `gap` | x1 − x2 (rev) |

The `.json` has args, gains (Kp, Kv, Kf), rig constants, status, trip and a
summary: loop rate and dt p50/p99/max, missed replies, gap p50/p95/max, max
|cmd|, % saturated, force mismatch |f1+f2| / max|f| while pushed (> 10 mN·m).
An analysis port of `p2p_ab.py` will come with the hand tests.

**Roles in the guides:** motor 2 is the handle you hold (STM "B"); motor 1 is
the "robot side" (STM "A"). Same guide names (`ab`, `free`, `taps`, `contact`).

**Not yet run with torque.** Next (step 7): `--dry-run` hands off, then a
low-cap engage.

## 2026-11-30: Step 7, hands-off runs (and the velocity-lag oscillation)

All runs hands off, both shafts free, `taskset -c 2,3`. Logs in `logs/` on the
Pi (names encode the settings).

**1. Dry run** (`--dry-run --duration 20`, 0 torque): 11469 cycles at
**573 Hz** (dt p50 1.73, p99 2.06 ms), no missed replies.
- **One 17.7 ms cycle, the first:** `gc.collect()` ran between the last
  engage-wait command and the first loop command, too close to the 20 ms
  watchdog. **Fix:** collect and disable GC before commanding starts.
- **Loop rate below the 931 Hz of step 2:** the P2P command is 44 bytes (48 on
  the wire) vs 20 in the speed test. Bus-only cycle with this frame: 599 Hz,
  1.64 ms; `law.step` 49 µs; `set_tau` 3 µs. → bus-limited at 1 Mbit/s.
  Sim at 573 Hz (old model) still showed margin to ωn 30.
- **Motor 1 showed +7.5 mN·m "external force" at rest:** at its rest angle the
  cogging map says ~7.5 mN·m, held by static friction with no motor torque, so
  the observer reads it as a push. Once engaged the controller supplies that
  torque itself (motor 1 holds ~+7.7 mN·m) and the estimate settles to ~0.

**2. First live engage failed to engage:** "shafts never still". The
stillness test was |v| < 0.02 rev/s on every sample, but velocity noise is
13 mrev/s rms, so the test almost never passed for 0.5 s. **Fix:** still =
neither shaft moves > 2 mrev within 0.5 s (position-based).

**3. ωn 10, Kf 50, cap 0.05, 15 s:** clean. 573 Hz, dt max 2.2 ms, gap p50 0.05
/ p95 0.15 / max 0.55 mrev, max |cmd| 10 mN·m; largest tone in the command
0.06 mN·m.

**4. ωn 20, Kf 100, cap 0.1, 15 s: UNSTABLE.** Differential-mode oscillation
at **26.8 Hz**, command at the ±0.1 N·m cap 70 % of the time, gap ±30 mrev
(p95 27 mrev). **No trip fired** (gap < 0.25 rev, torque within the cap).
- **Fix 1 (safety):** oscillation trip: the command reverses between values
  > half the cap ≥ 6 times within 0.25 s (≥ 12 Hz at large amplitude; a hand
  can't do that).
- Separating the two changes (10 s each, register velocity):
  ωn 20 / Kf 50 → sustained 31.8 Hz tone of ±3.7 mN·m (on the edge);
  ωn 10 / Kf 100 → clean (0.19 mN·m). → ωn is what limits.

**5. Diagnosis, from the 26.8 Hz oscillation itself** (least-squares sine fit
of each logged signal at that frequency):

| Measured at 26.8 Hz | Phase |
|---|---|
| shaft position vs command, beyond an ideal inertia (incl. 1 logged cycle) | 32–34° |
| torque **reading** vs command (incl. 1 cycle ≈ 17°) | 36° → ~20° (≈ 2 ms) of its own |
| **velocity register vs position** (ideal: +90° lead) | **+56°: 34° of lag (≈ 3.5 ms)**, amplitude 0.84 |
| position register vs raw encoder angle (0x050) | 0.4° (no lag) |

- The motor responds faster than the readings say: **the velocity register
  and the torque reading are heavily filtered inside moteus**; the position
  register is not.
- The step-5 sim had clean readings, which is why it called ωn 20 stable.
  Adding the measured lags (velocity: 200 Hz + 2.7 ms delay; torque reading:
  2.0 ms delay) at 573 Hz **reproduces the bench**: ωn 10 clean, ωn 20 unstable
  (40–48 % at the cap in the sweep and wall scenarios). Tried first and ruled
  out: position also through the PLL (no effect), a slower current loop
  (80–1000 Hz, no effect).
- Candidate fixes in the calibrated sim (ωn 20 / 30, Kf 100):
  **F1** observer uses the sent (clamped) command instead of the torque
  reading → **worse** (unstable at both). **F2** velocity from position
  differences on the Pi → **stable at both** (ωn 30: gap 0.7 mrev steady).
  F1 + F2 no better than F2. → F2 adopted, F1 not.

**Changes** (commit `348aa28`):
- `p2p_law.DiffVelocity`: velocity = first difference of the position register
  over the time between that motor's successful samples (optional EMA,
  `--vel-alpha`, default 1 = none).
- `p2p_moteus.py`: `--vel pi` (default) / `reg`; CSV gains `vreg1`, `vreg2`
  (the register, logged for comparison); `vN` is the velocity the law used.
  Log names get `_VREG` when the register is used.
- `p2p_sim.py`: default timing = the measured rig (573 Hz, sensing lags,
  `vel="pi"`); the table now shows register vs Pi velocity. Calibrated
  predictions (Kf 100): ωn 20 and 30 stable, **ωn 40 unstable**.

**6. Pi-side velocity, hands off, cap 0.1, 10 s each:**

| | max \|cmd\| | largest tone in cmd | gap p95 / max | loop |
|---|---|---|---|---|
| ωn 10, Kf 100 | 7.2 mN·m | 0.31 mN·m @ 25 Hz | 0.18 / 0.55 mrev | 575 Hz |
| ωn 20, Kf 50 | 12.5 | 0.79 @ 41 Hz | 0.23 / 0.47 | 581 Hz |
| **ωn 20, Kf 100** | **12.3** (was 100) | **0.70 @ 42 Hz** (was 64 @ 27) | **0.20 / 0.44** (was 27 / 34) | 581 Hz |

No trips, no missed replies. Command noise ~2 mN·m std: velocity quantization
(1/16384 rev per 1.74 ms) times Kv. Harmless at these levels.

**Open.**
- No hand on the shafts yet: the hand adds damping (usually stabilizing) but
  also the real force path. Step 8.
- More loop rate would add margin: BRS at 5 Mbit/s after termination, or a
  more compact command (int8 for position/velocity/kp/kd; watchdog from config).
- The torque reading's 2 ms lag still feeds the observers; F1 (use the command)
  was worse in the sim, so it stays.

---

## 2026-11-30: Step 8, first hand tests and burst-torque option

**First hand runs** (user, cap 0.1 N·m, Pi velocity, Kf 100):

| Run (`logs/`) | Felt | Log |
|---|---|---|
| ωn 10, 30 s (`…WN10…_230629`) | smooth | ran to the end; command ripple > 3 mN·m rms (above a 25-sample moving average) only in fast moves (1–2.5 rev/s), 18–26 Hz |
| ωn 20 (`…WN20…_230718`) | — | **oscillation trip** after 5.3 s: 18–22 Hz ripple, 4 mN·m rms from engage, growing to 9 mN·m at 40–50 Hz |
| ωn 20, 60 s (`…WN20…_230733`) | "a bit of vibration" | 87 of 100 half-second windows above 3 mN·m rms; 10–20 mN·m rms at 30–60 Hz while moving; ended at 50.7 s on the **gap trip** (0.251 rev) when a push beat the cap (saturated 20 % of cycles) |

Hands-off, ωn 20 was clean (step 7): the hand adds stiffness and damping, and
that eats the margin. So **ωn 10 is the hand-test point**; ωn 20 needs more
loop rate or less sensing lag first.

**Maximum torque.** The moteus c1 is rated 20 A peak, 5 A continuous without a
heatsink ([hardware reference](https://mjbots.github.io/moteus/reference/hardware)).
With Kt 0.0265 N·m/A that is ≈ 0.53 N·m peak and ≈ 0.13 N·m continuous. The
saved config (step 3) is 5 A.

**Code (`p2p_moteus.py`):**
- `--max-current A` (5..20): sets `servo.max_current_A` on both controllers in
  RAM only (`tools/conf.py`, each set read back) after preflight, drains the
  raw sockets, and restores 5 A at exit (and a power cycle restores the saved 5 A).
- `--cap` limit is now `min(0.5, 0.95 · A · min Kt)`: 0.126 N·m at 5 A, 0.50 at 20 A.
- Hold trip: |command| > 0.13 N·m for > 2 s on either motor.
- Oscillation level is now min(cap/2, 50 mN·m), not cap/2, so a high cap still
  catches a 50 mN·m oscillation. Same as before at cap 0.1.
- Log name gets `_I<amps>`.

**Check (hands-off dry run, `--max-current 20 --cap 0.5`, 3 s):** both read
20 A during the run and 5 A after (read back with `tools/conf.py`); 567 Hz,
no missed replies. `--cap 0.2` without `--max-current` is refused.

**Burst-torque hand runs** (ωn 10, Kf 100, `--max-current 20`; user: "felt good"):

| Run | End | Log |
|---|---|---|
| cap 0.2 (`…CAP0.2_I20_…231612`) | **hold trip** (motor 1 > 0.13 N·m for 2 s) | torque readback 0.202 N·m on both: the RAM 20 A limit takes effect |
| cap 0.5 (`…CAP0.5_I20_…232106`) | **code 106** on motor 1 after 5.5 s | readback 0.502 N·m on both; command ripple ≤ 5.7 mN·m rms (no buzz); gap p95 28 mrev while pushing; 557 Hz, no missed replies |

**Code 106 is not a fault.** Fault-register values ≥ 96 are *limit* flags seen in
normal control ([registers](https://mjbots.github.io/moteus/protocol/registers/));
106 = output limited by `servo.fet_junction_fault_temperature` (165 °C, margin
25 °C, so the FET junction model was ≥ 140 °C). The c1 power stage reached its
thermal limit after a few seconds near 20 A, as its 5 A continuous rating says.
`check()` trips on any non-zero code, so the run stopped and called it a fault.

After the run neither controller replied on either bus (adapters up); the user
then turned the ESC supply off. The saved config (5 A) applies at the next
power-up; the script's 5 A restore may not have reached them.

**Open (proposed, needs approval):** treat codes 32–52 as faults, 100/101/106 as
"thermal limit, stop and cool", 99/102 as normal (own cap); log board
temperature and the code per cycle. With cooling the c1 is rated 14 A
continuous (≈ 0.37 N·m); raise the hold trip after a timed hold test.

**Next time:** check both controllers answer with no fault and read
`servo.max_current_A` 5 before running.

---

## 2026-12-01: Fault vs limit codes, temperature logging, analysis tool, hands-off Kf × g sweep

**Power-up check:** both controllers mode 0, no fault, 24 °C; `servo.max_current_A`
5, `timeout_mode` 0, `position_min` nan. **The step 3 config persists across a
power cycle** (closes that open item).

**Code (`p2p_moteus.py`):**
- Register 0x00f split by mode. Mode 1 → fault (32–52, named). In a running
  mode, ≥ 96 is a limit flag: 100/101/106 (board / motor / FET-junction
  temperature) stop with "thermal limit, let it cool"; 103 (position limit) stops;
  96–99, 102, 104, 105 keep running and are counted in the summary
  (`limit_cycles`).
- CSV gets `temp1, code1, temp2, code2` (temperature °C, register 0x00f);
  JSON summary gets `temp_max_c`, `temp_rise_c`, `limit_cycles`.

**New: `tools/analyze.py`.** The moteus counterpart of the STM rig's
`p2p_ab.py` / `p2p_compare.py` / `p2p_feel.py`, in SI units: rest ripple
(common / differential), felt inertia and friction on motor 2 (`--guide free|ab`
only), motor-1 lag, holds (force matching, drift), angle-locked speed ripple
(`--guide ab`). The STM numbers are printed as multiples of each rig's handle
rotor (STM P2P Kf 50 ≈ 2.0×, teleop ≈ 0.4–0.7×). On the 2026-11-30 unguided
two-hand runs the feel fit gave nonsense (negative inertia, R² < 0.2), so it
runs on guided runs only.

**Hands-off sweep** (ωn 10, cap 0.1, 20 s each, Pi velocity; `analyze.py --rest`;
ripple = rms above a 25-sample moving average):

| Kf % | g rad/s | common mode mN·m @ peak | differential mN·m @ peak | end |
|---|---|---|---|---|
| 50 | 80 | 0.04 @ 40 Hz | 1.31 @ 180 Hz | complete |
| 100 | 80 | 0.52 @ 170 Hz | 1.34 @ 263 Hz | complete |
| 150 | 80 | 1.17 @ 27 Hz | 1.42 @ 278 Hz | complete |
| 200 | 80 | 1.88 @ 26 Hz | 1.33 @ 265 Hz | complete |
| 50 | 150 | 0.18 @ 44 Hz | 1.69 @ 266 Hz | complete |
| 100 | 150 | 0.95 @ 280 Hz | 1.69 @ 221 Hz | complete |
| 150 | 150 | 2.02 @ 33 Hz | 1.76 @ 286 Hz | complete |
| 200 | 150 | 3.06 @ 255 Hz | 1.68 @ 232 Hz | complete |

All eight stable (no trips, gap p95 ≤ 0.12 mrev, ≤ 2 °C rise). Unlike the STM
rig, there is **no hands-off wobble at any Kf up to 200 % or g 150**: the STM
rig was held to Kf 50 / g 80 by its ~20 Hz wobble. Common-mode ripple grows
about linearly with Kf (observer noise times Kf) and with g. At Kf ≥ 150, g 80
a 26–27 Hz peak appears in common mode, a sign of shrinking margin. The
differential ripple (~1.3–1.7 mN·m, 180–290 Hz) does not depend on Kf: it is
the position-difference velocity's quantization noise times Kv.

**Hand Kf sweep** (ωn 10, g 80, cap 0.1, user; ripple per 0.5 s window, rms above
a 25-sample mean):

| Run | Felt | Log |
|---|---|---|
| Kf 150 (`…KF150_G80…_205956`, 30 s) | fine | complete. 1–4 mN·m in slow moves and holds (holds at the 0.1 cap: ≤ 2 mN·m); 6–10 mN·m at 10–30 Hz in fast moves (1.4–2.9 rev/s), on both motors equally |
| Kf 200 (`…KF200_G80…_210038`) | **buzz, motor 2** (user stopped at 8.8 s) | from engage: motor 2 6–7 mN·m at **14–16 Hz** vs motor 1 ~4 mN·m; mostly common mode (4–5 mN·m vs diff 3); up to 11 mN·m when moving |

Hands-off, Kf 200 had a 26 Hz common-mode peak at 1.9 mN·m. With a hand on
motor 2 the peak moves to 14–16 Hz and grows: the hand's mass lowers the
frequency of the common-mode (force) loop and takes away its margin, so
the buzz shows up on the held shaft first. **Kf 150 is the hand-test point** (ωn 10, g 80).

**Free space, `--guide free`** (ωn 10, Kf 150, g 80, cap 0.1; `…KF150…_FREE_20261201_210351`;
motor 2 moved by hand, motor 1 untouched; `tools/analyze.py`):

| Metric | moteus P2P | STM P2P (Kf 50, 2026-11-22) | STM teleop |
|---|---|---|---|
| Felt inertia, × the handle's own rotor | **0.48×** (2.77e-5 kg·m²; predicted 2/Kf = 0.67×; fit R² 0.70) | ≈ 2.0× | ≈ 0.4–0.7× |
| Felt friction | 6.0 mN·m (≈ 1.2× motor 2's own Coulomb, 5 mN·m) | 28 mA ≈ 1.6 mN·m | 4–17 mA ≈ 0.2–1.0 mN·m |
| Motor 1 behind motor 2 (velocity cross-correlation) | < 1 cycle (< 1.8 ms) | — | — |
| Gap \|x1 − x2\| | p95 5.2 mrev (1.9°), rms 2.3 mrev | median 5–6 counts, p95 15–26 | — |

Run complete, no trips, max |cmd| 62 mN·m, never at the cap, 30 °C. Command
ripple: 2–3 mN·m at 24 Hz with the hand resting on motor 2 (before and between
moves; hands-off Kf 150 was 1.2), 8–14 mN·m at 1.5–3 rev/s, mostly differential.

**Reading it:** in rotor units, the moteus rig at Kf 150 is **as light as the STM
teleop and ~4× lighter than the STM P2P**, which was held to Kf 50 by its wobble.
Felt friction in absolute terms is higher (the mj5208 has more friction of its
own); `--fric` is next.

**`--guide ab`** (Kf 150, two runs): `…AB_210528` ended at 51 s on the gap trip
(0.250 rev, push phase); `…AB_210842` ran the full 60 s. Felt inertia
0.34× / 0.40× the handle rotor (R² 0.82 / 0.79), friction 7.3 / 6.9 mN·m:
consistent with the free run. Speed ripple not measurable: the slow turns covered
only 34–83 % of a revolution (the metric needs ≥ 95 %; turn at least one full
turn each way). No holds detected (none ≥ 0.5 s with both shafts still).

**`--guide free --fric 100`** (`…FR100…_FREE_210951`): user: "kept the motors
spinning after 5 seconds and it vibrated when I disturbed it". From engage, both
shafts hunted together at ±0.2 rev/s, hands off; **oscillation trip** at ~10 s.

Cause: the friction term `c·Fc·sat(v / V_SAT)` with Fc 5 mN·m and V_SAT 0.05 rev/s
is a slope of 0.1 N·m per rev/s around zero speed, i.e. **negative damping**,
times Kf/(2G) ≈ 1.5 in the common mode. The Pi velocity's quantization step
(~0.035 rev/s per count at 1.74 ms) alone spans most of that band. V_SAT was set
before step 7, against the register velocity (noise 13 mrev/s).

Sim (`p2p_sim.py`, calibrated timing, Kf 150, 3 s), after the first 1 s:

| fric % | V_SAT rev/s | at rest: \|v\| rms, motion | after a 30 mN·m kick |
|---|---|---|---|
| 0 | 0.05 | 0, 0 | still |
| **100** | **0.05** | **0.27 rev/s, 101 mrev (hunting: reproduces the rig)** | 0.20 rev/s, 90 mrev |
| 50 | 0.05 | still | still |
| 100 | 0.20 | still | still |
| 100 | 0.50 | still | still |

**Proposed (needs approval):** V_SAT 0.05 → 0.2 rev/s (full compensation above
0.2 rev/s, hand moves are 0.3–3 rev/s), plus a `--fric-vsat` option, then
re-run `--guide free --fric 100` hands-off first.

**Done (approved):** `rig.FRIC_V_SAT` 0.2, `Gains.fric_vsat`, `--fric-vsat`
(log name `_VS<v>` when `--fric` > 0). Sim with the new option: same as above.

**Hands-off check on the rig (ωn 10, g 80, ramp 0.2, cap 0.1; 12–20 s):**

| Kf % | fric % | motion | \|v1\| p95 | common-mode ripple |
|---|---|---|---|---|
| 150 | 100 | **192–225 mrev** | 0.93–0.97 rev/s | 5.0–5.6 mN·m @ 15–26 Hz |
| 150 | 50 | **64 mrev** | 0.57 rev/s | 3.8 mN·m @ 20 Hz |
| 100 | 100 | 4 mrev | 0.08 rev/s | 2.0 mN·m @ 14 Hz |
| 100 | 50 | 2 mrev | 0.09 rev/s | 2.1 mN·m @ 17 Hz |

The wider ramp removed the slow drift, but at **Kf 150 any friction
compensation gives a 15–26 Hz common-mode shake** with no one touching it (no
trip: below the 50 mN·m oscillation level). The sim did not predict this (its
plant friction model is cruder). Reading: the motors' own friction is most of
the common-mode loop's damping, which at Kf 150 already had little margin (the
26 Hz hands-off peak). **Kf 100 + fric 100 is still hands-off.** The trade-off:
Kf 150 = lighter (0.34–0.48× rotor) with 6–7 mN·m friction, or Kf 100 + fric
100 = heavier (predicted 1.0×) with less friction. Hand test next.

---

## 2026-12-01: Kf 100 + fric 100 hand runs; velocity trip; Pi under-voltage

`--wn 10 --kf 100 --cap 0.1 --fric 100 --guide free` (user), three attempts:

| Log | End |
|---|---|
| `…FREE_215742` | velocity trip, motor 1 \|v\| 4.02 > 4.0 rev/s |
| `…FREE_215811` | velocity trip, motor 1 \|v\| 4.12 > 4.0 rev/s |
| `…FREE_215831` | motor 1 no reply for 3 cycles at 8.6 s (two 4.2 ms cycles just before; max \|v\| 1.6 rev/s, no limit flags) |

User: "why is there a speed limit". The 4 rev/s trip (`VEL_TRIP`) is the
script's, under the saved `servo.max_velocity` 5 rev/s (step 3). Both are
safety margins for bare shafts, not motor limits (mj5208 no-load ≈ 130 rev/s at
24 V). With friction cancelled, quick flicks pass 4 rev/s.

Felt dynamics on the 8.6 s run (motor 2): J_felt 0.64× the handle rotor
(predicted 1.0×), **friction 1.3 mN·m (vs 6–7 at fric 0)**, R² 0.39 (short
run, low fit quality). The compensation works in hand use.

**Pi under-voltage.** `dmesg`: 63 "Undervoltage detected" since boot, about
every 10–20 s during these runs; `vcgencmd get_throttled` = 0x50005
(under-voltage now, throttled now, both seen since boot). Both fdcanusb adapters
are powered from the Pi's USB. Likely cause of the missed replies. It may also
explain the reboot (`/tmp` cleared) earlier in the day. Needs a proper 5.1 V / 3 A
supply (or a powered USB hub for the adapters).

**Speed limits raised (user approved):** `VEL_TRIP` 4 → 8 rev/s
(`p2p_moteus.py`), `servo.max_velocity` 5 → 10 rev/s saved to flash on **motor 2**
(`tools/conf.py 2 set servo.max_velocity=10 --write`, read back 10), `rig.CONFIG_MAX_VELOCITY` 10.
**Motor 1 not yet done:** it stopped answering (same as the 8.6 s dropout). Its
adapter is enumerated and up (ERROR-ACTIVE, berr 0/0), frames go out (TX count
rises), no reply; `ip link` down/up did not help. Pending a physical check (ESC 1
LED, its CAN lead, replug adapter 1: USB first, then CAN). Until motor 1 is set
to 10, it limits at 5 rev/s (limit flag 96, counted, no trip).

**New Pi power supply (user).** After boot: `get_throttled` 0x0, no under-voltage
messages. Both controllers answer (mode 0, no fault). Motor 1 now also saved at
`servo.max_velocity` 10 (read back; both: max current 5, timeout_mode 0).
Hands-off 15 s at ωn 10 / Kf 100 / fric 100: no missed replies, **608 Hz** (dt
p99 1.93 ms; 560–590 Hz before: the Pi had been throttling), gap p95 1.3 mrev.
In the first ~3.5 s the shafts rocked ±0.05 rev together, then stuck and stayed still.

**Free space, Kf 100 + fric 100, ramp 0.2** (`…FR100_VS0.2…_FREE_20261201_224741`, 40 s,
complete, 598 Hz). User: "feels light, but it starts vibrating at small turns".

| | Kf 150, fric 0 (`…_210351`) | Kf 100, fric 100 |
|---|---|---|
| Felt inertia, × handle rotor | 0.48× | 0.90× (predicted 1.0×; R² 0.64) |
| **Felt friction** | 6.0 mN·m | **0.5 mN·m** |

Common-mode / differential command ripple (rms above a 25-sample mean) in 0.25 s
windows, binned by motor 2's median speed:

| \|v2\| rev/s | Kf 150, fric 0 | Kf 100, fric 100 |
|---|---|---|
| < 0.03 | 1.7 / 1.6 | 2.2 / 1.5 |
| 0.03–0.1 | 2.3 / 2.0 | **3.0 / 1.8** (common mode peak ~20 Hz) |
| 0.1–0.2 | 3.4 / 3.5 | 3.6 / 2.8 |
| 0.2–0.4 | 3.9 / 4.3 | 4.2 / 3.3 |
| 0.4–1 | 5.1 / 7.5 | 5.3 / 4.4 |
| > 1 | 5.9 / 10.0 | 7.6 / 6.2 |

The extra ripple is in common mode at low speed (0.03–0.1 rev/s: +30 %, ~20 Hz),
which is inside the friction term's ramp (|v| < 0.2), where it acts as negative
damping. It is also where the residual cogging is no longer masked by friction.
The rms is small; the hand feels it because nothing else is there at small
turns. Next: hand A/B of a wider ramp (`--fric-vsat 0.4`) and less compensation
(`--fric 60`).

**Hand A/B of the friction term** (Kf 100, `--guide free`, 40 s each, all complete).
Common-mode ripple (mN·m, same binning) by motor 2 speed:

| \|v2\| rev/s | fric 100, ramp 0.2 (`_224741`) | fric 100, **ramp 0.4** (`_225235`) | **fric 60**, ramp 0.2 (`_225325`) | Kf 150 fric 0 (ref.) |
|---|---|---|---|---|
| < 0.03 | 2.1 | 1.2 | 1.4 | 1.7 |
| 0.03–0.1 | 3.2 | **2.4** | 2.9 | 2.3 |
| 0.1–0.2 | 3.6 | **5.1** | 3.6 | 3.4 |
| 0.2–0.4 | 4.3 | **6.4** | 3.9 | 3.9 |
| 0.4–1 | 5.5 | 4.9 | 5.4 | 5.1 |
| > 1 | 7.6 | 7.3 | 6.5 | 5.9 |

**The extra ripple follows the ramp:** widening it to 0.4 cures 0.03–0.1 rev/s
but moves the excess up to 0.1–0.4 rev/s. So the ramp's negative damping is the
cause, not cogging. Fric 60 is in between at all speeds.

The felt-friction fits on these two runs are not usable (R² 0.12 / 0.15; 9.9 /
11.2 mN·m). Most of the motion was slow, inside the ramp, where the model's
sign(v) does not apply. Fix the fit to use only |v| > the ramp.

**Proposed (needs approval):** take the friction term's direction from
the hand instead of from measured velocity, e.g. `sat((f1+f2) / F_SAT)` (the
common-mode push that makes the shafts move) or velocity low-passed by the
observer. Feeding back measured velocity through a steep ramp is what makes it
negative damping.

---

## 2026-12-01: Loop delay budget (measurement only, no code change)

User: stop adding fixes to the law; find the root cause. Reading: the limits
seen since step 7 (ωn 20 buzz, Kf 200 buzz in the hand, friction compensation
shaking at Kf 150) are all the same **stability margin**, set by loop delay.
**Operating point back to `--wn 10 --kf 150 --fric 0`.** Reverting `--fric-vsat`
and the ramp change is agreed but held (user: no code changes yet).

**Probe** (throwaway script, not in the repo: raw SocketCAN with kernel receive
timestamps and the adapter's TX echo (`CAN_RAW_RECV_OWN_MSGS`); 1500 exchanges
per case; position mode, kp = kd = 0, τ = 0, hands-off; p50 shown):

| | query only (8 B → 32 B reply) | P2P command (48 B → 32 B reply) |
|---|---|---|
| Python send → adapter TX echo | 0.27 ms | 0.28–0.30 ms |
| TX echo → reply arrives (kernel) | 0.58 ms | 1.05 ms |
| reply → Python wakes | 0.03 ms | 0.03–0.06 ms |
| **send → reply in Python, one bus** | **0.88 ms** | **1.36–1.42 ms** |
| both buses at once (`cycle()`) | — | 1.49 ms |
| `law.step` | — | 29 µs |

The TX echo time does not depend on command size, so the adapter echoes on
accepting the frame, not after sending it; command wire time sits in "echo →
reply". The 40 extra command bytes cost 0.47 ms, as 1 Mbit/s predicts
(320 bits + stuffing).

**Budget of one 1.65 ms cycle (608 Hz, new Pi supply)**, estimated from frame
sizes (CAN-FD, no BRS: 48 B extended-ID command ≈ 0.50 ms, 32 B reply ≈ 0.33 ms):

| Part | ms | share |
|---|---|---|
| CAN wire time (command + reply, 1 Mbit/s) | ≈ 0.83 | ~50 % |
| USB both ways, adapters, moteus turnaround | ≈ 0.53 | ~32 % |
| second bus in parallel (two adapters, one USB host) | ≈ 0.08 | ~5 % |
| Pi: wake, law (29 µs), checks, logging | ≈ 0.16 | ~10 % |

**Expected effect of each fix (estimates):**

| Fix | wire time | cycle | loop rate |
|---|---|---|---|
| now | 0.83 ms | 1.65 ms | ~600 Hz |
| termination + 5 Mbit/s BRS | ≈ 0.25 ms | ≈ 1.07 ms | ~930 Hz |
| compact command (~20 B), 1 Mbit/s | ≈ 0.6 ms | ≈ 1.4 ms | ~710 Hz |
| both | ≈ 0.2 ms | ≈ 0.95 ms | ~1050 Hz |
| + SPI CAN-FD HAT instead of USB adapters | — | − 0.1 to 0.3 ms | ~1.1–1.3 kHz |

Not covered by any of these: the ~2 ms lag of the torque reading (step 7).
Part of it is one cycle of transport; the rest may be filtering inside moteus.
Measure it again after the bus change.

**Decisions (user):** friction-term change reverted (`4410683`; `--fric` kept,
default 0). Compact command frame skipped (see current state). Termination
resistor goes in 2026-12-02.

---

## 2026-12-02: Arm on motor 1; benchmark setup vs the STM rig (at 1 Mbit/s)

User mounted the STM rig's 3D-printed arm on **motor 1** (robot side, "A"); motor 2
stays the bare handle ("B"). Resistors not available yet, so the benchmark runs
at 1 Mbit/s first and becomes the "before" for the bus upgrade.

**Plant ID with the arm** (`tools/plant_id.py --ids 1`, `logs/plant_id_20261202_230416`;
control run on motor 2, `…_230512`). G against measured torque, median by level:

| | 20 mN·m | 30 mN·m | 40 mN·m |
|---|---|---|---|
| motor 1 + arm, today | 1110 (most trials barely move) | 2624 | 2882 |
| motor 2, today (control) | 2606 | 3031 | 3220 |
| motor 1, 11-30, no arm | 2034 | 2590 | 2521 |
| motor 2, 11-30 | 2632 | 2842 | 2818 |

Today's runs read 7–14 % higher on the control motor too, so the method has a
day-to-day bias. As a ratio, motor 1/motor 2 is 0.87–0.90 today vs 0.90–0.91 on
11-30: the arm adds ≈ 2 % inertia, below the method's scatter (from the STM rig's
numbers the arm + hub is ≈ 4.8e-6 kg·m², i.e. +7.6 % on the mj5208 rotor; not
resolved here). **`rig.G[1]` kept at 2500.** New: at 20 mN·m motor 1 now mostly
does not break away (it did without the arm). The arm adds holding torque at low
levels (gravity or rubbing; to check).

**Hands-off with the arm** (ωn 10, Kf 150, 20 s): cap 0.046 and cap 0.1 both
complete, no trips, 603–607 Hz, gap p95 0.21–0.24 mrev, 2 mrev motion,
common-mode ripple 2.4 / 1.4 mN·m @ 22–24 Hz. Stable.

**New: `tools/compare.py`.** The STM benchmark's `p2p_compare.py` metrics ported
with the same definitions (impact detector, hold plateau and onset flips, per-press
stiffness, handle travel to 0.7 N). Positions rev → mm at r = 75.7 mm; forces at A's
tip = torque / 0.0757 m; thresholds converted (80 mA × 1.058 N/A = 0.085 N; 3000 / 1500 /
300 counts/s = 0.75 / 0.375 / 0.075 rev/s). STM forces used the scale's 1.058 N/A,
which is still open (back-EMF predicts 0.76 N/A), so STM newtons may read up to
39 % high against these. All code paths checked on 2026-12-01 logs.

**Cap for like-for-like:** the STM ceiling was 0.8 A × 1.058 N/A = 0.85 N at the tip
→ **0.064 N·m** here.

**Benchmark results (user, 4 guided runs, Kf 150, cap 0.064):** full table in
`Peer_to_Peer/testing.md`, "moteus rig vs STM rig (2026-12-02)". In short: felt
inertia 0.64× rotor (STM P2P 2.0×, teleop 0.4–0.7×); tap rise 10.1 ms on the B
command (STM P2P 40.6, teleop 4.0; wide spread, p75 72 ms); rigid k 4.49 N/mm,
sponge 0.22 (20.9×; STM P2P 3.1×); handle travel to 0.7 N 3.2 vs 37 mm (11.6×);
sponge holds flat (≤ 0.01 N/s), matching 2–5 %; rigid holds at the cap 73–100 %
(matching 16–17 %); rigid contact ended on the gap trip at the ceiling; first
sponge attempt tripped on oscillation at 9.1 s (`_233543`), the repeat completed.
Board temperature max 35 °C.

---

## 2026-12-03: Cogging compensation, residual from existing logs

Method (throwaway script, not in the repo): in free-motion runs, take the
observer's disturbance `d` (cogging already removed from its input) and
`d + cog` (what it would see without the removal), at slow speed
(0.03–0.4 rev/s, so the 14/rev order stays below the observer's 12.7 Hz
cutoff), friction removed per direction, binned into 256 angle bins, FFT.
Needs ≥ 90 % of the turn covered. Only one run qualifies:
`…KF150…_FREE_20261201_210351`, motor 2 (the hand-held shaft). Arm runs and
the friction runs covered 36–44 %; motor 1 in `_210351` covered 89 %.

| motor 2, angle-locked | before correction | after | left |
|---|---|---|---|
| all orders, rms | 7.92 mN·m | 3.03 mN·m | 38 % |
| 14/rev family (14, 28, 42 …) | 7.11 | 1.38 | **19 %** |
| 14/rev alone | 9.48 | 0.57 | 6 % |
| 28/rev | 2.30 | 1.30 | 57 % |
| 1/rev | 1.42 | 1.00 | — |

The map's own rms on those samples is 7.51 mN·m, close to the "before" 7.92,
so the method sees the cogging the map describes. Caveats: `d` on motor 2 also
holds the hand's force, so "after" is an upper bound. Orders far above 14 are
attenuated by the observer filter in "after" only, so their residual reads
low. One run, one motor.

STM rig for scale (testing.md 2026-11-19, in-session ripple calibration):
angle-locked hand force A 24 → 14 mA (−42 %), B 29 → 31 mA (no gain).
In absolute terms the mj5208's raw cogging (7.9 mN·m rms) is ~4.5× the STM
motors' (~28.6 mA ≈ 1.7 mN·m).

**Next (needs approval):** a direct hands-off residual test, i.e. the step 4c
slow sweep repeated with the map fed forward, and full-turn coverage in a
guided run (`--guide ab` with ≥ 1 turn each way) for the felt speed ripple.

---

## 2026-12-03: Hands-off vibration in the STM rig's bands; comparison page

Hands-off runs re-scored with the STM 2026-11-19 metrics (band-passed shaft
motion, mrev rms; STM counts / 4000):

| | 10–30 Hz common mode | 40–90 Hz gap |
|---|---|---|
| STM P2P, Kf 50 g 80 ωn 20 (its operating point, arm on) | 1.2 | 0.49 |
| STM P2P, Kf 100 g 150 ωn 20 | 3.45 | 0.65 |
| moteus, no arm, Kf 50 / 100 / 150 / 200 (g 80) | 0.006 / 0.007 / 0.029 / 0.060 | 0.026–0.034 |
| moteus, **arm on**, Kf 150 g 80 (two runs) | **0.16 / 0.41** (peak 22–24 Hz) | 0.036 / 0.041 |

**The arm adds a 22–24 Hz common-mode wobble** (6–14× the no-arm level at
Kf 150), like the STM rig's ~20 Hz wobble that was put down to arm A. Still 3–7×
below the STM rig's at a third of its Kf. Suspect the arm or its mount
(structural mode); to check with a tap test or a stiffer mount.

Comparison page (graphs, every chart tagged with which direction is better):
claude.ai artifact "moteus vs STM P2P" (data: benchmark.csv, stability.csv,
cogcurve.csv, from the tables in this log and testing.md).

**Pre-order checks at 1 Mbit/s (agreed 2026-12-03; 5 Mbit/s and the second
motor pair are the next phase, parts to order):** (1) clamp the arm mount, repeat
the hands-off run; (2) scale check at the arm tip, 5 levels 0.2–1.0 N, contact
radius measured; (3) the four benchmark runs × 3 after clamping; (4) guided slow
full turns × 2 (cogging on both motors, speed ripple); (5) STM phase-to-phase
value (user: consistent across motors and phases; Ω value pending). Absolute
felt inertia now reported beside the normalized one: moteus 36.8e-6 kg·m²
(0.64 × 5.75e-5) vs STM P2P 8.6e-6 and teleop 1.7–2.9e-6. **The moteus handle
is ~4× heavier in absolute terms**; the mj5208 rotor is ~14× the STM motor's.

---

## 2026-12-04: Check 1, arm mount clamped; the arm wobble is loop margin

Pi had been unplugged; after reboot both adapters hung (powered up with CAN live)
until replugged USB-first. Then hands-off, ωn 10, g 80 (10–30 Hz common-mode / 40–90 Hz
gap, mrev rms, peak):

| Runs (2026-12-04) | 10–30 Hz common mode | gap 40–90 Hz | peak |
|---|---|---|---|
| Kf 150, clamped, 6 runs (`_000245` … `_000452`) | 0.038, 0.082, 0.096, 0.137, 0.477, 0.529 | 0.023–0.107 | 21–27 Hz |
| Kf 150, before clamping (12-02, 2 runs) | 0.16, 0.41 | 0.036–0.041 | 22–24 Hz |
| **Kf 100, clamped, 3 runs** | **0.009–0.011** | 0.024–0.028 | 29–30 Hz |
| no arm, Kf 150 (12-01) | 0.029 | 0.034 | |

Five of the six Kf 150 runs started from the same rest position (encoder 0.051–0.052 /
0.010–0.011), so the spread is not where the shafts settle. **Clamping did not remove
it; Kf 100 did.** With the arm, Kf 150 is near the common-mode loop's limit and rings
now and then (hands-off Kf 150 already showed a 26–27 Hz peak without the arm).
Root cause is loop delay again → 5 Mbit/s phase. Benchmark repeats stay at
Kf 150 to match the existing data; the wobble is small (≤ 0.25 mm at the tip).

**Correction (user):** the mount was held down by hand, not clamped. "Clamped" in
the entry above means hand-held. The Kf 100 vs 150 contrast was under the same
condition, so the loop-margin reading stands; a real clamp is still to test.

**Transparency metric changed (user's point, 2026-12-04):** felt inertia is now
compared with the mechanism's total inertia (both motors + arm, what the hand
would push with no control), not with the handle rotor alone. Felt ÷ total:
**moteus 30 %** (36.8 / 121 ×10⁻⁶ kg·m²), **STM P2P 65 %** (8.6 / 13.2),
**STM teleop 13–22 %**. moteus still beats the STM P2P ~2×, but teleop is better on
this measure; the earlier "as light as teleop" (handle-rotor ratio) is withdrawn.
Comparison page updated.

---

## 2026-12-04: Comparison page final, everything in git

The comparison page (claude.ai "moteus vs STM P2P") was cleaned for the PI:
comparable units only (felt inertia kg·m², friction and cogging mN·m, rendered
stiffness N·m/rad, vibration mrev). Handle travel and N/mm stiffness dropped:
the two rigs used different arms. Cogging after correction is now absolute:
moteus 3.03 vs STM 0.82 (arm) / 1.81 (handle) mN·m. Rigid stiffness 25.7 vs
3.0 N·m/rad (STM teleop ≥ 9.3). Vibration cards use all 8 arm-on Kf 150 runs:
median 0.15 (0.04–0.53) mrev at 10–30 Hz, 0.032 (0.023–0.107) at 40–90 Hz.
Best-fit lines (log-linear in Kf) on the stability scatter. Pros/cons at the foot.

In git now: `comparison/` (page source and its three CSVs; CSVs force-added past
the repo's `*.csv` ignore), `tools/oneoff/` (the analysis scripts behind the
2026-11-30 to 12-04 results; `vibration_bands.py` with the corrected band
scaling), `data/logs_comparison_2026-12-01_to_04.zip` (62 logs, 28 MB: the
benchmark, stability, cogging, Kf and arm plant-ID runs). All other logs stay on the Pi.
