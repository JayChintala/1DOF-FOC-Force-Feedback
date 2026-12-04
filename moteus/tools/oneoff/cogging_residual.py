"""
Cogging left after the stored map, from free-motion logs: angle-binned
observer disturbance d (after) and d + cog (before), slow samples only,
harmonic breakdown. Run from moteus/: python3 tools/oneoff/cogging_residual.py LOG.csv ...
One-off analysis script (2026-11-30 to 12-04), kept for reproducibility;
see change_log.md for the results it produced.
"""
import sys, numpy as np
sys.path.insert(0, 'tools'); import analyze
NB = 256
for f in sys.argv[1:]:
    d, meta = analyze.load(f)
    a = meta['args']
    print(f"\n{f[5:70]}  kf {a['kf']} cog {a['cog']} fric {a['fric']}")
    for k in ('1', '2'):
        th, v, dd, cg = d['th'+k] % 1.0, d['v'+k], d['d'+k], d['cog'+k]
        s = (np.abs(v) > 0.03) & (np.abs(v) < 0.4)
        if analyze.mask_phase(d, ['free']).any(): s &= analyze.mask_phase(d, ['free'])
        b = (th[s] * NB).astype(int)
        cnt = np.bincount(b, minlength=NB)
        cov = np.mean(cnt >= 3)
        if cov < 0.9:
            print(f"  motor {k}: coverage {100*cov:.0f} % of the turn at 0.03-0.4 rev/s, n={s.sum()} -> not enough"); continue
        def binned(x):
            m = np.bincount(b, weights=x[s], minlength=NB) / np.maximum(cnt, 1)
            m[cnt < 3] = np.interp(np.where(cnt < 3)[0], np.where(cnt >= 3)[0], m[cnt >= 3])
            return m - m.mean()
        # remove direction-dependent friction: subtract mean by direction sign first
        x_res = dd.copy(); x_tot = dd + cg
        for sg in (1, -1):
            m = s & (np.sign(v) == sg)
            x_res[m] -= x_res[m].mean(); x_tot[m] -= x_tot[m].mean()
        R, T, C = binned(x_res), binned(x_tot), binned(cg)
        H = lambda y: np.abs(np.fft.rfft(y)) * 2 / NB
        hr, ht, hc = H(R), H(T), H(C)
        def band(h, orders): return np.sqrt(sum(h[o]**2 for o in orders) / 2)
        cog_orders = [o for o in range(1, NB//2) if o % 14 == 0]
        print(f"  motor {k}: {s.sum()} slow samples, coverage {100*cov:.0f} %")
        print(f"    angle-locked rms: before correction {1e3*np.std(T):.2f} mN*m, after {1e3*np.std(R):.2f} mN*m (map itself {1e3*np.std(C):.2f})")
        print(f"    14/rev family: before {1e3*band(ht,cog_orders):.2f}, after {1e3*band(hr,cog_orders):.2f} mN*m rms -> residual {100*band(hr,cog_orders)/band(ht,cog_orders):.0f} %")
        print(f"    1/rev (gravity/eccentricity): before {1e3*ht[1]:.2f}, after {1e3*hr[1]:.2f} mN*m; 14/rev alone {1e3*ht[14]:.2f} -> {1e3*hr[14]:.2f}; 28/rev {1e3*ht[28]:.2f} -> {1e3*hr[28]:.2f}")
