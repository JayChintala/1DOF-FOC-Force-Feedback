# moteus rig: P2P bilateral control on moteus c1 + mj5208

This folder is the port of the **peer-to-peer (P2P) disturbance-observer bilateral
controller** (see `../Peer_to_Peer/README.md`, firmware CHANGE 9/10 on the STM
boards) to an mjbots moteus developer kit. The STM code in `../ESC_based/` is left
untouched.

**Read [`change_log.md`](change_log.md) first.** It has the current state, the plan
and its status, and every change, test and result in order, including problems hit
and how they were fixed.

## Hardware

| | Motor 1 | Motor 2 |
|---|---|---|
| Motor | mj5208 (bare, no arm yet) | mj5208 (bare) |
| Controller | moteus c1, CAN ID **1** | moteus c1, CAN ID **2** |
| CAN adapter | fdcanusb serial 480A42AE | fdcanusb serial CA2C6A7F |
| Pi interface | **`moteus1`** | **`moteus2`** |

- Each motor is on its own CAN bus (one adapter each).
- Both controllers came calibrated from mjbots; firmware `c412a14` (2026-11-09).
- CAN runs at **1 Mbit/s** throughout: CAN-FD frames **without** bit-rate switch.
  In code: `moteus.PythonCan(..., fd=True, disable_brs=True)`; with moteus_tool:
  `--force-transport pythoncan --can-chan moteusN --can-disable-brs`.

## Layout

| Path | What |
|---|---|
| `change_log.md` | Running log: plan, changes, tests, results. Newest entry at the bottom. |
| `p2p_moteus.py` | **The P2P run script** (engage, ~1 kHz loop, trips, guides, logging). `--help` for knobs. |
| `p2p_law.py` | The P2P law (DOB, RFOB, mode split, cogging). Shared by the run script and the sim. |
| `moteus_raw.py` | Lean raw-SocketCAN driver used by the loop. `--selftest` checks it against the moteus library. |
| `rig.py` | Every rig constant (IDs, interfaces, Kt, G, friction, data paths), with its source. |
| `p2p_sim.py` | Offline sim of the same law on the measured plant and Pi-loop timing. |
| `data/` | Measured maps used by the code (cogging); zipped logs behind the STM comparison. |
| `config/` | Full controller config dumps (`moteus_tool --dump-config`), dated. Restore with `--write-config`. |
| `pi_setup/` | Pi CAN setup (interface names, bring-up service, ID check) + `install.sh`. |
| `tools/` | Bench and diagnostic scripts; `analyze.py` and `compare.py` for run logs; `oneoff/` for the analysis scripts behind change_log results. |
| `comparison/` | Source and data of the moteus vs STM comparison page. |
| `logs/` | Run output on the Pi. Git-ignored; key numbers go in `change_log.md`. |

## Quick checks (on the Pi)

```
ip -br link | grep moteus                     # both links UP
moteus-can-check moteus1; moteus-can-check moteus2
journalctl -b -u 'moteus-can-up@*'            # what happened at bring-up
~/.local/bin/moteus_tool --force-transport pythoncan --can-disable-brs \
    --can-chan moteus1 -t 1 --info
```

Plug the adapter's USB in **before** connecting its CAN lead to a powered c1
(see change_log, "Adapter hung").
