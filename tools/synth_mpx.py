#!/usr/bin/env python3
"""Synthetic FM stereo test signal as an rtl_sdr recording (u8 IQ, 1.536 MS/s, station at -fs/4).

  synth_mpx.py OUT.bin [--mode left1k|mono1k|silence] [--level 0.8] [--noise 0.015]
                       [--neighbour OFFSET_KHZ LEVEL_DB]...

--mode     left1k: 1 kHz tone in the left channel only (stereo separation test, default)
           mono1k: the same tone in both channels; silence: pilot only
--level    tone amplitude, 1.0 = full modulation (90 % of 75 kHz, the pilot takes the rest)
--noise    complex noise rms as a fraction of the 100-LSB carrier (0.015 = 1.5 LSB: dithers the
           8-bit quantisation like a real dongle; a strong station)
--neighbour  add another station at OFFSET_KHZ (e.g. +100) that is LEVEL_DB stronger (e.g. 20),
           carrying speech-like mono programme (noise, 5 kHz wide, 22 kHz rms deviation, peaks
           at 75 kHz) with pilot; may be repeated
--neighbour-tone  modulate the neighbours with a fully modulated 400 Hz tone instead (worst case:
           the instantaneous frequency spends most of its time at +-67.5 kHz)
--multipath DELAY_US LEVEL_DB  add an echo of the wanted station (e.g. 3 -6); may be repeated
The file length (6.016 s) is a whole number of 32768-byte chunks and of cycles of every tone,
so it replays seamlessly.
"""
import sys, argparse, numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("out")
ap.add_argument("--mode", default="left1k", choices=["left1k", "mono1k", "silence"])
ap.add_argument("--level", type=float, default=0.8)
ap.add_argument("--noise", type=float, default=0.015)
ap.add_argument("--neighbour", nargs=2, type=float, action="append", default=[], metavar=("OFFSET_KHZ", "LEVEL_DB"))
ap.add_argument("--neighbour-tone", action="store_true")
ap.add_argument("--multipath", nargs=2, type=float, action="append", default=[], metavar=("DELAY_US", "LEVEL_DB"), help="add an echo of the wanted station")
a = ap.parse_args()

fs = 1536000; n = 188 * 49152; t = np.arange(n) / fs
tone = np.sin(2*np.pi*1000*t) * a.level
if a.mode == "left1k": L, R = tone, np.zeros(n)
elif a.mode == "mono1k": L, R = tone, tone
else: L = R = np.zeros(n)
# ITU-R BS.450: pilot sin(wt), subcarrier sin(2wt) (both cross zero upwards together)
mpx = 0.9 * (0.5*(L+R) + 0.5*(L-R)*np.sin(2*np.pi*38000*t)) + 0.1 * np.sin(2*np.pi*19000*t)
sig = np.exp(1j * 2*np.pi*75000*np.cumsum(mpx)/fs)
for delay_us, level_db in a.multipath:
    d = int(round(delay_us * 1e-6 * fs)); sig = sig + 10**(level_db/20) * np.roll(sig, d)
rng = np.random.default_rng(2)
for off_khz, level_db in a.neighbour:
    if a.neighbour_tone:
        prog = 0.9 * np.sin(2*np.pi*400*t)
    else:
        prog = rng.standard_normal(n); P = np.fft.rfft(prog); P[np.fft.rfftfreq(n, 1/fs) > 5000] = 0
        prog = np.fft.irfft(P, n); prog = np.clip(prog / prog.std() * (22.0/75.0), -0.9, 0.9)
    m2 = prog + 0.1 * np.sin(2*np.pi*19000*t)
    sig = sig + 10**(level_db/20) * np.exp(1j * 2*np.pi*75000*np.cumsum(m2)/fs) * np.exp(2j*np.pi*off_khz*1e3*t)
sig = sig * np.exp(-2j*np.pi*384000*t)
rng = np.random.default_rng(1)
sig = sig + (rng.standard_normal(n) + 1j*rng.standard_normal(n)) * a.noise
amp = 100.0 / max(1.0, np.abs(sig).max() / 1.2)          # keep the sum inside the 8-bit range
iq = np.empty(2*n, dtype=np.uint8)
iq[0::2] = np.clip(np.round(sig.real*amp + 127.5), 0, 255)
iq[1::2] = np.clip(np.round(sig.imag*amp + 127.5), 0, 255)
iq.tofile(a.out)
print("%s: %d bytes, %s level %.2f noise %.3f, neighbours %s, carrier %.0f LSB" % (a.out, len(iq), a.mode, a.level, a.noise, a.neighbour, amp))
