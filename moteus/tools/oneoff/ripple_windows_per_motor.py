"""
Same as ripple_windows.py, both motors side by side with |v| and |f|,
plus common-mode / differential ripple. Run: python3 ripple_windows_per_motor.py LOG.csv
One-off analysis script (2026-11-30 to 12-04), kept for reproducibility;
see change_log.md for the results it produced.
"""
import sys, numpy as np
for f in sys.argv[1:]:
    d=np.genfromtxt(f,delimiter=',',names=True,dtype=None,encoding=None)
    t=d['t_s']; fs=1/np.median(np.diff(t)); w=int(0.5*fs); k=np.ones(25)/25
    print(f[-40:])
    for i in range(0,len(t)-w,w):
        s=slice(i,i+w); out=[]
        for m in '12':
            c=d['cmd'+m]; hp=(c-np.convolve(c,k,'same'))[s]
            S=np.abs(np.fft.rfft(hp*np.hanning(w))); fr=np.fft.rfftfreq(w,1/fs); j=np.argmax(S[3:])+3
            out.append('m%s %5.1f mNm @%3.0f Hz |v| %.2f |f| %4.0f'%(m,np.std(hp)*1e3,fr[j],np.abs(d['v'+m][s]).max(),1e3*np.abs(d['f'+m][s]).max()))
        cm=((d['cmd1']+d['cmd2'])/2); cm=(cm-np.convolve(cm,k,'same'))[s]; df=((d['cmd1']-d['cmd2'])/2); df=(df-np.convolve(df,k,'same'))[s]
        print(' t %4.1f  '%t[i]+' | '.join(out)+'  | com %.1f diff %.1f'%(1e3*np.std(cm),1e3*np.std(df)))
