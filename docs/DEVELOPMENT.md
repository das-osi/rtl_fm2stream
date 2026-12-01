# Development notes

Working notes for whoever continues this (including a future Claude session).
The README has the author-facing description; this file has the internals, the
calibration, the test procedures and the open items.

## Layout

```
src/main.c          options, signal handling, start-up
src/devices.c/h     registry of receivers (sticks or replay files); sticks are enumerated at start and opened/closed per station
src/source.h        source interface (start/stop/set_freq/set_gain/close, IQ callback)
src/source_rtlsdr.c librtlsdr async reader, tune offset and tuner filter per station, manual gain, gain table
src/source_file.c   real-time paced loop replay of rtl_sdr recordings
src/station.c/h     one station = one receiver + DSP thread + FLAC encoder + clients
src/channel.c/h     u8 IQ 1.536 MS/s -> complex 384 kHz, IF filter (two FIR stages)
src/demod.c/h       discriminator + inverse-sinc + decimation -> MPX 192 kHz
src/stereo.c/h      pilot/noise resonators, blend, 16 kHz FIR, decimation, de-emphasis
src/agc.c/h         software AGC on the ADC histogram
src/rds.c/h         RDS decoder (unchanged from the rtl_fm_streamer work)
src/flacenc.c/h     libFLAC stream encoder wrapper (header kept for late joiners)
src/broadcast.c/h   refcounted buffers, per-client queues, ICY metadata insertion
src/http.c/h        epoll HTTP server thread, routes, station lookup/creation, idle reaping
src/json.c/h        tiny JSON writer
src/fir.c/h         windowed-sinc FIR design (Hamming / Blackman)
tools/              synthetic signal generator, measurement script, stereo test
contrib/            systemd unit
```

## Threads and data flow

- librtlsdr's async thread (one per stick) calls `on_chunk()` in station.c
  with 32768-byte chunks (10.67 ms). The chunk goes into a 16-deep queue;
  when the DSP falls behind, the oldest chunk is dropped (`chunk_drops` in
  the status) so latency can never grow.
- The DSP thread (one per station) runs AGC -> channel -> demod -> RDS ->
  stereo -> FLAC. The FLAC write callback hands each frame to
  `station_broadcast()`, which enqueues a refcounted buffer to every client
  and wakes the HTTP thread through an eventfd.
- The HTTP thread owns all sockets. Clients have a bounded send queue
  (512 kB); a client that does not drain it is dropped. New listeners get the
  FLAC header (STREAMINFO, total samples 0) and then join at the next frame
  boundary.
- A station whose receiver delivers no samples for 2 s (stick unplugged,
  USB error) has its listeners closed, so the players reconnect, and is
  destroyed, which closes the stick; the next request opens it afresh.
- Stations stop `idle_timeout_s` after the last listener leaves (checked in
  the HTTP thread's timer), or at once when a request for another station
  finds no free receiver (`station_create` takes over the station that has
  been idle longest). A station with listeners is never taken: HTTP 503.

## Signal chain and conventions

- The tuner is set onto the station (default) and `channel.c` removes the
  converter's DC offset with a ~10 s time constant (it must not follow the
  station's own carrier in quiet passages, see the comment there). With
  `--offset-tune`, for replay files and during a band scan the tuner is
  384 kHz above, the station sits at -fs/4 and is multiplied by j^n (a
  fixed 4-sample pattern, no multiplications) to bring it to DC.
- Stage 1: 64-tap Blackman low-pass, cutoff 190 kHz at 1.536 MS/s, decimate
  by 4 -> 384 kHz. Flat to 130 kHz, -58 dB at 250 kHz, -77 dB at 260 kHz.
- IF filter: 64-tap Hamming at 384 kHz, cutoff = bw/2 + 10 kHz, so the
  response is -0.1 dB at the nominal band edge and -50 dB 20 kHz beyond.
  60/80/110/150/200/250 kHz; auto mode (default) picks one from a 256-point
  spectrum of the IF input, see README. A change cross-fades old and new
  taps over one block.
- Discriminator: atan2 of x[n] * conj(x[n-1]) at 384 kHz. A phase difference
  over one sample is a sinc(f T) average: -0.14 dB at 38 kHz, which alone
  caps separation at 42 dB. `demod.c` convolves the decimation low-pass
  (48 taps, cutoff 80 kHz) with the 3-tap equaliser [-a, 1+2a, -a], a = 1/24,
  whose response 1 + 2a(1 - cos wT) matches 1/sinc to within 0.01 dB up to
  60 kHz. Decimation by 2 -> 192 kHz MPX.
- **MPX unit**: radians per 192 kHz sample (75 kHz deviation = 2.454). The
  decimation filter gain includes the factor 2 for this. The stereo decoder,
  the blend thresholds and the RDS decoder are calibrated in this unit, the
  same as rtl_fm_streamer's demodulator output, so numbers in the status
  (pilot_db, noise_db) compare directly with the old streamer's logs.
- Stereo decoder: complex resonators (mixer + three one-pole low-passes) at
  19 kHz (300 Hz) and 62 kHz (1 kHz, empty band = receiver noise proxy). The
  38 kHz carrier is cos(2 phi) from the pilot phasor, normalised per sample.
  sum = MPX, dif = 2 * MPX * cos(2 phi); both through the same 128-tap 16 kHz
  FIR (-55 dB at 19 kHz), evaluated every 4th sample (48 kHz), then L/R,
  de-emphasis (50 us default, 75 us option), output scale 0.98 / 2.454 (100 % mono modulation =
  -1.1 dBFS before de-emphasis).
- Blend: pilot gate 6 dB above the 62 kHz noise with 2 dB hysteresis; L-R
  blend position linear in dB between noise -51 dB (full stereo) and
  -33 dB (mono): the highs of L-R (above 2 kHz, linear-phase split) fade
  from -51 to -45, the lows from -45 to -33, which holds the audio noise
  at about -50 dBFS throughout (table in the README; `stereo_gains()` in
  stereo.h is the one place that maps position to gains). The flat blend
  runs -51..-39;
  it was -44/-32 until it turned out that rtl_fm_streamer, on which that
  was calibrated, decoded L-R at half gain (no factor 2 in the 38 kHz
  demodulation: ~10 dB separation, 7 dB less stereo noise).
  The noise value is min(62 kHz probe, 21.2 kHz guard-band probe + 14.5 dB),
  then the minimum of the last 36 85 ms blocks (3 s): on a DX station 100 kHz
  from a weaker neighbour the 62 kHz reading swung -43..-34 dB several
  times a second while the pilot level stood still within 0.1 dB, i.e.
  splatter and intermodulation products, not noise, and the blend pumped
  between 20 and 90 % stereo with them. The 14.5 dB offset was measured
  with pilot-only signals at three noise levels (9.3 dB from the f^2 noise
  spectrum, 5.2 dB from the narrower 300 Hz probe); the 21 kHz probe
  bottoms out at the pilot leak, about -70 dB, which is irrelevant for the
  blend. The target has a 1.2 dB dead band; the gain moves 0.1 per 85 ms
  block towards mono (~1 s) and 0.03 towards stereo (~3 s), ramped per
  output sample. On the DX station between two neighbours 100 kHz away
  (both about 11 dB weaker) even the 21 kHz probe wanders by several dB
  over seconds: with two interferers inside the IF the discriminator's
  second-order products sweep the whole MPX, so no probe band is clean
  there, and the estimate (3 s floor) still moves -43..-35 dB. The slow
  time constants turn that into a drift of about 10 points per second
  instead of 20..90 % jumps; `?blend=0` forces full stereo on such a
  station if the listener prefers. The calibration (noise -46 ~ CNR 27 dB,
  -41 ~ 20 dB, -32 ~ 10 dB) was done with the rtl_fm_streamer chain; the
  new chain reads about 2 dB more noise on the same recordings (station B
  -44.0 vs -46), which has not been re-tuned yet.
- AGC: per 8 chunks, fraction of ADC samples at the rails > 0.05 % -> step
  the tuner gain down 1..3 steps; peak < 64/128 for 2 s -> step up; hold
  1.5 s after a change for the USB pipeline; start 28 dB, cap 40.2 dB.
  Quality feedback: four seconds after a step up the smoothed 21 kHz noise
  probe is compared with its value before the step; 2 dB worse means the
  front end is being overloaded by other strong signals the histogram
  cannot see (seen live: a weak station went from pilot +17 to +8 dB as
  the AGC climbed from 28 to 33 dB), the step is taken back and no step up
  is tried for a minute.
- RDS: 57 kHz carrier from the pilot phasor cubed, 3-pole low-pass 3 kHz,
  decimated to 24 kHz, biphase matched filter, early/late timing, block sync
  with the five offset words, groups 0A/0B (PS, TP/TA, PTY) and 2A/2B (RT).
  RadioText is published only when complete and kept until the next one.
- ICY: `icy-metaint: 16384`; every body byte including the FLAC header counts.
  Title `"PS - RT"`, re-sent only on change and at least 2 s apart.

## Measurements (x86, replay sources)

`tools/stereo_test.sh build/rtl_fm2stream 250 200 150 110 80` with the
synthetic 1 kHz left-only signal at 80 % modulation (8-bit IQ with 1.5 LSB
noise, i.e. a strong station):

| IF  | separation | H3     | THD+N  |
|-----|-----------:|-------:|-------:|
| 250 | 57.6 dB    | -80.6  | -55.2  |
| 200 | 63.1 dB    | -67.9  | -54.9  |
| 150 | 38.4 dB    | -49.1  | -48.2  |
| 110 | 22.3 dB    | -29.8  | -29.6  |
| 80  | 10.7 dB    | -34.1  | -32.0  |

An ideal decoder on the same signal gets 72 dB (brick-wall +-125 kHz), 65 dB
(+-110), 39 dB (+-96, i.e. what a 192 kHz chain can do) and 35 dB (+-75). The
noise floor of the 8-bit test signal limits THD+N; the R-channel residual at
-61 dBFS is at the noise.

Before the 384 kHz front end and the sinc equaliser the same test gave
26 dB separation and H3 -51 dB (IF 150, 192 kHz chain) - the old streamer's
numbers.

Real recordings (1.536 MS/s, +384 kHz) of a strong, a medium and a weak
station: pilot +37 / noise -56, +25 / -44 and +27 / -45; all decode PS/RT. DSP 2.6..3.4 % of one x86 core per
station.

## Testing

- `tools/stereo_test.sh` - separation / THD (no hardware).
- `--file rec.bin` replays a recording as a virtual receiver; several
  `--file` make several receivers, so the station sharing / 503 logic can be
  exercised with curl: three listeners on two files, a fourth station gets
  503, `/api/status` shows the RDS of each.
- `--dump-mpx FILE` writes the 192 kHz MPX (float32) for analysis with numpy.
- Validate a captured stream with the reference decoder: strip the ICY
  metadata (16384-byte blocks + length byte * 16) and run `flac -d`.

## Measured on the Pi 3 (2026-12-01, live sticks)

`tools/dspbench.c` on a live recording, one station, per second of signal:
channel (decimate + IF) 183 ms, demod 49 ms, stereo 50 ms, RDS 24 ms,
FLAC 11 ms: **32 % of one core**; the service shows ~37 % with thread
overhead. The FIR loops are vectorised (gcc 14, `-fopt-info-vec`) but run
at about 2 cycles per MAC on the in-order Cortex-A53; NEON intrinsics with
several independent accumulators, or a half-band pair for the decimator,
could roughly halve the channel stage. Not needed: two stations plus
a DAB decoder on the other stick (1.2 cores) fit comfortably in four cores at 58 C.

The station used as "strong local" in the tests is in fact 14 dB weaker than a
station 550 kHz above it and 10 dB weaker than one 400 kHz below: the 8-bit
ADC's dynamic range is spent on the neighbours, so the 62 kHz noise probe
reads -42..-45 dB at the optimum gain (28 dB) no matter what the receiver
does (a gain sweep: 8.7 dB -36, 15.7 -39, 19.7 -41.5, 22.9 -42, 28 -44, 33
-32 overloaded, 38.6 -17). A DX station: -47..-49 from 29.7 to 38.6
dB, overloaded at 43.9. The AGC landed on the optimum on both stations
without any clipping being reported (0.014 % rails at 28 dB on it), so
its two rules (step down on rails, step up only below -6 dBFS peak) are
confirmed as is. Tuning 384 kHz below instead of above the station gave
only 2 dB more ADC headroom here, so an automatic choice of the offset side
was not implemented.

Narrow IF settings read a lower 62 kHz noise partly because the IF filter
itself attenuates the RF noise at +-62 kHz (110 kHz: -15 dB at 65 kHz), not
only because interference is excluded; the blend thresholds are calibrated
for the 150..250 kHz settings.

All three live stations decoded RDS (PS and RadioText) within 10 s and the
captured streams pass `flac -t`. No chunk drops in 15 minutes.

## Open items

1. CPU on the Pi: see above; NEON intrinsics for `dot()` in channel.c and
   the stereo FIR are the next step if a third station is ever wanted.
2. The blend thresholds (-51/-45/-33 dB, stereo.c) hold the audio noise at
   about -50 dBFS on test signals; they are constants, not options.
3. Auto IF bandwidth: done (spectrum.c, channel_auto_if, auto_if_update in
   station.c); the thresholds come from the synthetic two-station tests in
   the README. Untested so far with real adjacent stations other than the
   real adjacent-channel case.
4. Latency: defaults are 8 USB transfers in flight (only ~2 are latency),
   10.7 ms chunks, FLAC block 2048. `latency_ms_estimate` in the status
   reports queue depth * 10.67 + block + USB. Clients buffer far more.
5. Recording is a server-ended download (`?rec=<id>` adds
   Content-Disposition, `/api/record/stop` or `minutes=` detaches the client
   from the station and closes after the queue has drained), because the
   browser file APIs are not available on plain http in the LAN. The saved
   stream has no total length in STREAMINFO; rewriting the header would need
   a seekable sink, i.e. storage on the server.
6. The HTTP server speaks HTTP/1.0 with `Connection: close`; enough for all
   tested players. No TLS, no auth - keep it on the LAN.
