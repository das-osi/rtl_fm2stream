# synth_mpx.py OUT.bin [mode] [level]  -- synthetic FM stereo test signal as rtl_sdr u8 IQ, 1.536 MS/s, station at -fs/4
# mode: left1k (default) = 1 kHz tone in L only; mono1k = same tone in both channels; silence
import sys, numpy as np
out = sys.argv[1]; mode = sys.argv[2] if len(sys.argv) > 2 else "left1k"; level = float(sys.argv[3]) if len(sys.argv) > 3 else 0.8
noise = float(sys.argv[4]) if len(sys.argv) > 4 else 0.015   # complex noise rms as a fraction of the 100-LSB carrier: 0.015 = 1.5 LSB, dithers the 8-bit quantisation like a real dongle
fs = 1536000; n = 188 * 49152                 # 6.016 s: integer cycles of 1k/19k/38k/384k and a whole number of 32768-byte chunks
t = np.arange(n) / fs
tone = np.sin(2*np.pi*1000*t) * level
if mode == "left1k": L, R = tone, np.zeros(n)
elif mode == "mono1k": L, R = tone, tone
else: L = R = np.zeros(n)
mpx = 0.9 * (0.5*(L+R) + 0.5*(L-R)*np.cos(2*np.pi*38000*t)) + 0.1 * np.cos(2*np.pi*19000*t)
phase = 2*np.pi*75000*np.cumsum(mpx)/fs
sig = np.exp(1j*phase) * np.exp(-2j*np.pi*384000*t)
rng = np.random.default_rng(1)
sig += (rng.standard_normal(n) + 1j*rng.standard_normal(n)) * noise
iq = np.empty(2*n, dtype=np.uint8)
iq[0::2] = np.clip(np.round(sig.real*100 + 127.5), 0, 255); iq[1::2] = np.clip(np.round(sig.imag*100 + 127.5), 0, 255)
iq.tofile(out); print(out, len(iq), "bytes", mode, level)
