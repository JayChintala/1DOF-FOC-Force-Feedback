# moteus vs STM rig: comparison page

Source of the claude.ai page "moteus vs STM P2P"
(https://claude.ai/artifact/9T5cdHkRc2iBFLLgBb9wrb, private unless shared).
The page is a Claude "Data" artifact: `index.html` is its page and the three
CSVs are its attached datasets. This folder is a copy for the record; editing
it does not change the live page.

| File | What |
|---|---|
| `index.html` | the page: bar cards per metric, stability scatter with best-fit lines, cogging curve, pros/cons |
| `benchmark.csv` | one row per metric and system (moteus P2P, STM P2P, STM teleop), with low/high and a note on where each number comes from |
| `stability.csv` | every hands-off run: 10–30 Hz common-mode and 40–90 Hz gap vibration, mrev rms |
| `cogcurve.csv` | moteus handle cogging vs angle, before/after the stored map |

**Sources.** STM numbers from `Peer_to_Peer/testing.md` (2026-11-19 to 11-22) and
`ESC_based/software/TEST_LOG.md`. moteus numbers from `tools/compare.py`,
`tools/analyze.py` and `tools/oneoff/*`, run on the logs in
`data/logs_comparison_2026-12-01_to_04.zip` (see `change_log.md`, 2026-12-01 to 12-04).

**Units.** Chosen to compare across rigs with different motors and arms: felt
inertia in kg·m², friction and cogging in mN·m, rendered stiffness in N·m/rad
(independent of arm length), vibration in mrev. Handle travel and N/mm
stiffness were dropped because the two rigs used different arms.

**Best-fit lines** on the stability scatter: least squares of log10(vibration)
on Kf per series, so they are straight on the chart's log axis.
