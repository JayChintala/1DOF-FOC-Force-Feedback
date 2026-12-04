"""
Exports the before/after cogging curve (128 bins) of motor 2 in the
2026-12-01 Kf 150 free run to /tmp/cogcurve.csv (comparison/cogcurve.csv),
and prints the common-mode peak frequency of three hands-off runs.
One-off analysis script (2026-11-30 to 12-04), kept for reproducibility;
see change_log.md for the results it produced.
"""
import sys, numpy as np, csv
sys.path.insert(0, 'tools'); import analyze
for f in ['logs/p2p_WN10_Z1_KF150_G80_FR0_C100_CAP0.1_20261202_230551.csv','logs/p2p_WN10_Z1_KF150_G80_FR0_C100_CAP0.046_20261202_230528.csv','logs/p2p_WN10_Z1_KF150_G80_FR0_C100_CAP0.1_20261201_205220.csv']:
    d, m = analyze.load(f); t = d['t_s']; s = t > 1; fs = 1/np.median(np.diff(t))
    cm = (d['x1'][s]+d['x2'][s])/2; cm -= cm.mean(); X = np.abs(np.fft.rfft(cm*np.hanning(len(cm)))); fr = np.fft.rfftfreq(len(cm),1/fs)
    j = np.argmax(X[(fr>5)&(fr<60)]) ; print(f[-30:], 'common-mode peak %.1f Hz'%fr[(fr>5)&(fr<60)][j])
# cogging curve, motor 2, run 210351
NB = 128
d, meta = analyze.load('logs/p2p_WN10_Z1_KF150_G80_FR0_C100_CAP0.1_FREE_20261201_210351.csv')
th, v, dd, cg = d['th2'] % 1.0, d['v2'], d['d2'], d['cog2']
s = (np.abs(v) > 0.03) & (np.abs(v) < 0.4) & analyze.mask_phase(d, ['free'])
xr, xt = dd.copy(), dd + cg
for sg in (1, -1):
    mm = s & (np.sign(v) == sg); xr[mm] -= xr[mm].mean(); xt[mm] -= xt[mm].mean()
b = (th[s]*NB).astype(int); cnt = np.bincount(b, minlength=NB)
def binned(x):
    mm = np.bincount(b, weights=x[s], minlength=NB)/np.maximum(cnt,1); ok = cnt >= 3
    mm[~ok] = np.interp(np.where(~ok)[0], np.where(ok)[0], mm[ok]); return mm - mm.mean()
B, A = binned(xt), binned(xr)
with open('/tmp/cogcurve.csv','w',newline='') as fh:
    w = csv.writer(fh); w.writerow(['angle_deg','before_mNm','after_mNm','samples'])
    for i in range(NB): w.writerow([round((i+0.5)*360/NB,2), round(1e3*B[i],3), round(1e3*A[i],3), int(cnt[i])])
print('bins with <3 samples:', int((cnt<3).sum()), 'rms before %.2f after %.2f'%(1e3*B.std(),1e3*A.std()))
