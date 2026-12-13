#!/usr/bin/env python3
"""Synthetic FM transmitter of a programme with RDS (PI, PS, RadioText, AF list), as an rtl_sdr
recording (u8 IQ, 1.536 MS/s, station at -fs/4), for testing AF following with --file PATH@MHZ.

  synth_af.py OUT.bin [--pi D3C1] [--ps "TEST FM"] [--af 100.4 98.1 ...] [--delay-ms 0]
                      [--noise 0.015] [--programme 1] [--ref REF.f32]

--af        the AF list to send (method A, MHz)
--delay-ms  this transmitter's audio runs that much later than the programme (negative: earlier)
--noise     complex noise rms relative to the carrier (0.015: strong; 0.3: noise reading about
            -40 dB; 0.6: about -30 dB, i.e. poor)
--programme seed of the programme: transmitters of the same programme share it
--ref       also write the programme as the receiver should output it (mono L+R, de-emphasised,
            48 kHz, float32, undelayed) for tools/af_check.py
--groups    also write the RDS groups sent (four hex info words per line), for tools/rdsbench.c

The file (6.656 s) is a whole number of 32768-byte chunks, RDS groups, pilot cycles and
programme periods, so it replays seamlessly in a loop.
"""
import argparse, numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("out")
ap.add_argument("--pi", default="D3C1")
ap.add_argument("--ps", default="TEST FM")
ap.add_argument("--rt", default="AF test programme")
ap.add_argument("--af", nargs="*", type=float, default=[])
ap.add_argument("--delay-ms", type=float, default=0.0)
ap.add_argument("--noise", type=float, default=0.015)
ap.add_argument("--programme", type=int, default=1)
ap.add_argument("--ref")
ap.add_argument("--groups", help="also write the 76 groups sent, one per line, as four hex info words")
a = ap.parse_args()

fs = 1536000
n = 4 * 2555904                    # 6.656 s: 76 RDS groups, whole pilot cycles, 624 chunks
t = np.arange(n) / fs

# --- programme: band-limited noise with a syllable-like envelope, periodic in n, stereo ---
rng = np.random.default_rng(a.programme)
f = np.fft.rfftfreq(n, 1 / fs)
def shaped(lo, hi, slope):
    S = np.zeros(len(f), complex)
    band = (f >= lo) & (f <= hi)
    S[band] = (rng.standard_normal(band.sum()) + 1j * rng.standard_normal(band.sum())) / np.maximum(f[band], 1) ** slope
    x = np.fft.irfft(S, n)
    return x / np.abs(x).max()
env = np.clip(0.55 + 0.45 * shaped(0.4, 4.0, 0.0), 0.08, 1.0)
pa, pb = shaped(40, 15000, 0.5) * env, shaped(40, 15000, 0.5) * env
L = pa
R = 0.6 * pa + 0.8 * pb
peak = max(np.abs(L).max(), np.abs(R).max())
L, R = L / peak * 0.85, R / peak * 0.85
if a.ref:
    # what the receiver should put out: de-emphasis (50 us), then 48 kHz
    from scipy.signal import lfilter
    m = L + R
    alpha = 1 - np.exp(-1 / (fs * 50e-6))
    y = lfilter([alpha], [1, alpha - 1], np.concatenate([m, m]))[n:]   # periodic: run in over one period
    (y[::32] * 0.98 / 2).astype(np.float32).tofile(a.ref)               # full deviation is 0.98 at the output
d = int(round(a.delay_ms * 1e-3 * fs))
L, R = np.roll(L, d), np.roll(R, d)

# --- RDS ---
def crc10(x):
    reg = x << 10
    for i in range(25, 9, -1):
        if reg >> i & 1: reg ^= 0x5B9 << (i - 10)
    return reg & 0x3FF
OFF = {"A": 0x0FC, "B": 0x198, "C": 0x168, "D": 0x1B4}
def block(info, off): return (info << 10) | (crc10(info) ^ OFF[off])
pi = int(a.pi, 16)
ps = a.ps.ljust(8)[:8]
rt = (a.rt + "\r").ljust(64)[:64]
codes = [224 + len(a.af)] + [int(round((m - 87.5) * 10)) for m in a.af]
if len(codes) % 2: codes.append(205)      # filler
pairs = [(codes[i], codes[i + 1]) for i in range(0, len(codes), 2)]
groups = []
seg = rtseg = pair = 0
while len(groups) < 76:
    if len(groups) % 5 == 4:              # one RadioText group in five
        b = (2 << 12) | (0 << 11) | (1 << 10) | (10 << 5) | rtseg
        c = (ord(rt[4 * rtseg]) << 8) | ord(rt[4 * rtseg + 1]); dd = (ord(rt[4 * rtseg + 2]) << 8) | ord(rt[4 * rtseg + 3])
        rtseg = (rtseg + 1) % 16
    else:
        b = (0 << 12) | (0 << 11) | (1 << 10) | (10 << 5) | (1 << 3) | seg
        c = (pairs[pair][0] << 8) | pairs[pair][1] if pairs else 0xE0CD
        dd = (ord(ps[2 * seg]) << 8) | ord(ps[2 * seg + 1])
        seg = (seg + 1) % 4; pair = (pair + 1) % max(1, len(pairs))
    groups.append([block(pi, "A"), block(b, "B"), block(c, "C"), block(dd, "D")])
if a.groups:
    with open(a.groups, "w") as gf:
        for g in groups: gf.write(" ".join("%04X" % (w >> 10) for w in g) + "\n")
bits = [(w >> (25 - i)) & 1 for g in groups for w in g for i in range(26)]
diff = np.zeros(len(bits), int); prev = 0
for i, bit in enumerate(bits): prev ^= bit; diff[i] = prev
bitpos = t * 1187.5
k = np.floor(bitpos).astype(int) % len(bits)
half = (bitpos - np.floor(bitpos)) < 0.5
sym = np.where(diff[k] == 1, 1.0, -1.0) * np.where(half, 1.0, -1.0)
S = np.fft.rfft(sym); S[f > 2400] = 0; sym = np.fft.irfft(S, n)
phi = 2 * np.pi * 19000 * t
rds = 0.035 * sym / np.abs(sym).max() * np.sin(3 * phi)

# ITU-R BS.450: pilot sin, subcarrier sin(2 phi); RDS in phase with the third harmonic
mpx = 0.9 * (0.5 * (L + R) + 0.5 * (L - R) * np.sin(2 * phi)) + 0.1 * np.sin(phi) + rds
mpx -= mpx.mean()
sig = np.exp(1j * 2 * np.pi * 75000 * np.cumsum(mpx) / fs).astype(np.complex64)
sig *= np.exp(-2j * np.pi * 384000 * t).astype(np.complex64)
nz = np.random.default_rng(abs(hash(a.out)) % (1 << 32))
sig += ((nz.standard_normal(n) + 1j * nz.standard_normal(n)) * a.noise).astype(np.complex64)
amp = 100.0 / max(1.0, np.abs(sig).max() / 1.2)
iq = np.empty(2 * n, dtype=np.uint8)
iq[0::2] = np.clip(np.round(sig.real * amp + 127.5), 0, 255)
iq[1::2] = np.clip(np.round(sig.imag * amp + 127.5), 0, 255)
iq.tofile(a.out)
print("%s: PI %s PS '%s' AF %s, delay %+.1f ms, noise %.3f, carrier %.0f LSB" % (a.out, a.pi, ps.strip(), a.af, a.delay_ms, a.noise, amp))
