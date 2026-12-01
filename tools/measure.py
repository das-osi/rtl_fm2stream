# measure.py FILE.wav...  -- stereo separation, THD+N and harmonics of a decoded 1 kHz test tone (48 kHz stereo wav)
import sys, numpy as np, wave
def read_wav(p):
    w = wave.open(p); n = w.getnframes(); ch = w.getnchannels()
    return np.frombuffer(w.readframes(n), dtype=np.int16).reshape(-1, ch).astype(np.float64)
def spec(x, fs=48000):
    N = len(x); w = np.hanning(N); X = np.abs(np.fft.rfft(x*w)); return X, np.fft.rfftfreq(N, 1/fs), N
def peak(X, fr, f0, w=20): return X[(fr > f0-w) & (fr < f0+w)].max()
for path in sys.argv[1:]:
    d = read_wav(path)[48000:48000+3*48000]
    L, R = d[:,0], d[:,1]
    XL, fr, N = spec(L); XR, _, _ = spec(R)
    t = peak(XL, fr, 1000); tr = peak(XR, fr, 1000)
    l = 20*np.log10(t/(N/4)/32767); r = 20*np.log10(tr/(N/4)/32767)
    band = (fr > 20) & (fr < 15000); tone = (fr > 980) & (fr < 1020)
    thdn = 10*np.log10((XL[band & ~tone]**2).sum() / (XL[tone]**2).sum())
    print("%-28s L %6.1f dBFS  R %6.1f  sep %5.1f dB  THD+N %6.1f  H2 %6.1f  H3 %6.1f  19k %6.1f  9k(57k alias) %6.1f" % (
        path.split('/')[-1], l, r, l-r, thdn, 20*np.log10(peak(XL,fr,2000)/t), 20*np.log10(peak(XL,fr,3000)/t),
        20*np.log10(peak(XL,fr,19000)/t), 20*np.log10(peak(XL,fr,9000)/t)))
