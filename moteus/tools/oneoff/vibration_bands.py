"""
Hands-off vibration in the STM rig's bands: 10-30 Hz common-mode motion
and 40-90 Hz gap motion (mrev rms) of every unguided, complete run.
Run on the Pi from moteus/: python3 tools/oneoff/vibration_bands.py
One-off analysis script (2026-11-30 to 12-04), kept for reproducibility;
see change_log.md for the results it produced.
"""
import sys, glob, json, numpy as np
sys.path.insert(0, 'tools'); import analyze
def band(x, fs, lo, hi):
    """rms of x band-passed to [lo, hi] Hz (FFT mask, inverse FFT)."""
    x = x - np.mean(x); X = np.fft.rfft(x); f = np.fft.rfftfreq(len(x), 1/fs)
    X[(f < lo) | (f > hi)] = 0; return np.std(np.fft.irfft(X, len(x)))
rows = []
for f in sorted(glob.glob('logs/p2p_WN10_Z1_KF*_G*_FR0_C100_CAP*_2026120[12]_2[0-3]*.csv')):
    if 'FREE' in f or 'TAPS' in f or 'CONTACT' in f or 'AB' in f or 'DRY' in f: continue
    d, meta = analyze.load(f); a = meta['args']
    if a.get('guide') or meta.get('status') != 'run complete' or d['t_s'][-1] < 10: continue
    t = d['t_s']; s = t > 1.0; fs = 1/np.median(np.diff(t))
    cm = (d['x1'][s] + d['x2'][s]) / 2; gap = d['gap'][s]
    if 1e3*np.ptp(cm) > 20: continue        # skip anything with hand motion
    rows.append(dict(file=f[5:], kf=a['kf'], g=a['dob_g'], cap=a['cap'], arm='arm' if '20261202' in f else 'no arm',
        cm_10_30_mrev=1e3*band(cm, fs, 10, 30), cm_rms_mrev=1e3*np.std(cm), gap_40_90_mrev=1e3*band(gap, fs, 40, 90),
        max_cmd_mNm=1e3*max(np.abs(d['cmd1'][s]).max(), np.abs(d['cmd2'][s]).max())))
for r in rows: print(r)
