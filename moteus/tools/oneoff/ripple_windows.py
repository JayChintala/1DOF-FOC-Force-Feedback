"""
Command ripple (rms above a 25-sample mean) and peak frequency in 0.5 s
windows, per motor. Run: python3 tools/oneoff/ripple_windows.py LOG.csv
One-off analysis script (2026-11-30 to 12-04), kept for reproducibility;
see change_log.md for the results it produced.
"""
import sys, numpy as np, csv
f=sys.argv[1]
d=np.genfromtxt(f,delimiter=',',names=True)
t=d['t_s']; c1=d['cmd1']; c2=d['cmd2']; v1=d['v1']; v2=d['v2']
fs=1/np.median(np.diff(t))
print(f, 'fs',round(fs), 'T',round(t[-1],1))
# windowed tone: 0.5 s windows, highpass via subtracting 25-sample moving avg
w=int(0.5*fs)
k=np.ones(25)/25
for name,c in (('cmd1',c1),('cmd2',c2)):
    hp=c-np.convolve(c,k,'same')
    rows=[]
    for i in range(0,len(c)-w,w):
        seg=hp[i:i+w]*np.hanning(w)
        S=np.abs(np.fft.rfft(seg)); fr=np.fft.rfftfreq(w,1/fs)
        j=np.argmax(S[3:])+3
        rows.append((t[i], np.std(hp[i:i+w])*1e3, fr[j], np.mean(np.abs(c[i:i+w])>=0.0999)*100, np.max(np.abs(d['gap'][i:i+w]))*1e3, np.max(np.abs(v1[i:i+w]))))
    rows=np.array(rows)
    print(name,'windows with hp rms > 3 mNm:',int((rows[:,1]>3).sum()),'of',len(rows))
    for r in rows:
        if r[1]>3: print('  t %.1f  rms %.1f mNm  peak %.0f Hz  sat %.0f%%  gap %.0f mrev  |v1| %.2f'%tuple(r))
