# moteus rig: change log

Everything done on the moteus rig, in order: code and config changes, tests,
results, problems and their fixes. **Newest entry at the bottom.** Use it to
find out when something changed and why, before debugging.

Each entry has: **What / Why**, **Changes** (files, config, Pi setup), **Results**,
and **Open** (what it left unresolved). Commits are given where there is one.

---

## Current state (update with every entry)

- **Branch:** `moteus` (from `feature/p2p-dob-bilateral` at `7036ace`).
- **Plan step:** 3 (controller config) done → next is step 4 (plant ID).
- **Hardware:** 2× mj5208 on moteus c1, IDs 1 and 2, each on its own fdcanusb
  (`moteus1`, `moteus2`). Bare motors, no arm. 24 V supply.
- **CAN:** 1 Mbit/s, CAN-FD frames without bit-rate switch. No termination
  at the c1 end yet.
- **Controller config (both, saved to flash):** factory + `servopos` limits
  nan, `servo.max_current_A` 5, `servo.max_velocity` 5, `servo.timeout_mode` 0;
  motor 2 also `id.id 2`. Dumps: `config/idN_factory_*.cfg`, `config/idN_step3_*.cfg`.
- **Torque command path:** position mode, kp = kd = 0, feedforward torque
  (current mode has **no watchdog**; see step 3).
- **Control code:** none yet. Tools only (`tools/`).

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
| 4 | Plant ID per motor: G (accel per N·m), Coulomb friction, cogging map | |
| 5 | Sim: copy of `p2p_sim.py` with the measured plant and Pi-loop delay, to pick starting gains | |
| 6 | Port the law: `p2p_moteus.py`, line-for-line from the CHANGE 9/10 P2P branch, same safety gates and CLI/CSV | |
| 7 | Hands-off engage at a low torque cap: buzz, gap at rest, drift | |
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
