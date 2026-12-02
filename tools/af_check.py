#!/usr/bin/env python3
"""Continuity of a captured stream against the programme of tools/synth_af.py.

  af_check.py CAPTURE.wav REF.f32 [--window 0.25]

For every window of the capture it finds where in the (periodic) programme the audio comes
from. A seamless AF switch leaves that position running on without a jump; a skip, a repeat or
a pause shows as a jump. It then looks at 10 ms pieces across each 0.5 s around every jump and
around the weakest window, to show whether the audio itself breaks (a click or gap pulls the
correlation down).
"""
import argparse, wave, numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("wav"); ap.add_argument("ref")
ap.add_argument("--window", type=float, default=0.25)
a = ap.parse_args()

w = wave.open(a.wav); x = np.frombuffer(w.readframes(w.getnframes()), np.int16).reshape(-1, w.getnchannels()).astype(np.float64) / 32767
mono = x.sum(axis=1)
ref = np.fromfile(a.ref, np.float32).astype(np.float64) * 2
P = len(ref)
R = np.fft.rfft(ref)
W = int(a.window * 48000)

def locate(seg):
    """programme position (frames, mod P) of seg and the normalised correlation there"""
    s = np.zeros(P); s[:len(seg)] = seg
    c = np.fft.irfft(R * np.conj(np.fft.rfft(s)), P)
    k = int(np.argmax(c))
    r = np.take(ref, np.arange(k, k + len(seg)), mode="wrap")
    return k, c[k] / (np.linalg.norm(seg) * np.linalg.norm(r) + 1e-12)

rows = []
for i0 in range(0, len(mono) - W, W):
    seg = mono[i0:i0 + W]
    if np.sqrt(np.mean(seg ** 2)) < 1e-3: rows.append((i0, -1, 0.0)); continue     # silence (muted)
    k, sc = locate(seg)
    rows.append((i0, (k - i0) % P, sc))
print("%d frames (%.1f s), %d windows" % (len(mono), len(mono) / 48000, len(rows)))
# runs of a constant offset between capture and programme
runs, start = [], 0
for i in range(1, len(rows) + 1):
    if i == len(rows) or (rows[i][1] < 0) != (rows[start][1] < 0) or abs(((rows[i][1] - rows[start][1] + P // 2) % P) - P // 2) > 2:
        runs.append((start, i - 1)); start = i
for s0, s1 in runs:
    sc = [r[2] for r in rows[s0:s1 + 1]]
    if rows[s0][1] < 0: print("  %6.2f-%6.2f s  silence" % (rows[s0][0] / 48000, (rows[s1][0] + W) / 48000)); continue
    print("  %6.2f-%6.2f s  offset %8d frames  correlation %.2f..%.2f" % (rows[s0][0] / 48000, (rows[s1][0] + W) / 48000, rows[s0][1], min(sc), max(sc)))
audible = [r for r in runs if rows[r[0]][1] >= 0]
for (p0, p1), (n0, n1) in zip(audible, audible[1:]):
    d = ((rows[n0][1] - rows[p1][1] + P // 2) % P) - P // 2
    print("  jump at %.2f s: %+d frames (%+.1f ms of programme %s)" % (rows[n0][0] / 48000, d, d / 48, "skipped" if d < 0 else "repeated/inserted"))

def fine(at, off):
    """10 ms pieces around 'at', each correlated with the programme at the given offset"""
    out = []
    for i0 in range(max(0, at - 24000), min(len(mono) - 480, at + 24000), 480):
        seg = mono[i0:i0 + 480]
        r = np.take(ref, np.arange(i0 + off, i0 + off + 480), mode="wrap")
        out.append((i0, np.dot(seg, r) / (np.linalg.norm(seg) * np.linalg.norm(r) + 1e-12), np.sqrt(np.mean(seg ** 2))))
    return out
print("10 ms pieces around the weakest window and every jump (time, correlation, rms):")
spots = [rows[int(np.argmin([r[2] if r[1] >= 0 else 9 for r in rows]))][0]] + [rows[n0][0] for (_, _), (n0, _) in zip(audible, audible[1:])]
for at in spots:
    off = rows[min((i for i in range(len(rows)) if rows[i][1] >= 0), key=lambda i: abs(rows[i][0] - at))][1]
    f = fine(at, off)
    worst = sorted(f, key=lambda r: r[1])[:3]
    print("  around %.2f s: median %.2f, worst %s" % (at / 48000, np.median([r[1] for r in f]),
          ", ".join("%.3f s %.2f (rms %.3f)" % (i / 48000, c, e) for i, c, e in worst)))
