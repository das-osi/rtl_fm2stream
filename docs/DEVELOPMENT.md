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
src/source_file.c   real-time paced loop replay of rtl_sdr recordings; PATH@MHZ: a band of them that receivers tune between
src/station.c/h     one station = up to two receiver chains (struct rx) + DSP thread + output (cross-fade, mute) + FLAC encoder + clients;
                    the output ring and follow_*: a station sending another one's output (same programme, one stick)
src/af.c/h          AF following: the check on a spare stick, the single-stick search, the audio alignment
src/compare.c/h     which of two receptions of one programme sounds cleaner (AF following)
src/fft.c/h         radix-2 complex FFT (the alignment's cross-correlation, the comparison)
src/channel.c/h     u8 IQ 1.536 MS/s -> complex 384 kHz, IF filter (two FIR stages)
src/cancel.c/h      a stronger neighbour 100 kHz away taken out ahead of the IF filter
src/track.c/h       near the FM threshold: a filter that follows the programme, for the mono sum
src/demod.c/h       discriminator + inverse-sinc + decimation -> MPX 192 kHz
src/stereo.c/h      pilot/noise resonators, 16.6 kHz FIR, decimation, de-emphasis
src/side.c/h        L-R by frequency and moment: what is only noise goes to mono, its noise from the quadrature of 38 kHz
src/agc.c/h         software AGC on the ADC histogram
src/rds.c/h         RDS decoder (from the rtl_fm_streamer work; soft-decision block repair)
src/flacenc.c/h     libFLAC stream encoder wrapper (header kept for late joiners)
src/broadcast.c/h   refcounted buffers, per-client queues, ICY metadata insertion
src/http.c/h        epoll HTTP server thread, routes, station lookup/creation, idle reaping, share_check (who shares whose reception)
src/watchdog.c/h    systemd's service watchdog (sd_notify READY=1 / WATCHDOG=1 over $NOTIFY_SOCKET, no libsystemd)
src/json.c/h        tiny JSON writer
src/fir.c/h         windowed-sinc FIR design (Hamming / Blackman), and the fast symmetric filter of cancel.c and track.c
src/fastmath.h      atan2, sine and cosine for loops
tools/              synthetic signal generators (stereo test, AF band), measurement scripts, stereo test
contrib/            systemd unit
```

## Threads and data flow

- librtlsdr's async thread (one per stick) calls `station_on_chunk()` with
  32768-byte chunks (10.67 ms) and the `struct device` as context; the
  device's `rx` (set under the station's `qm`) says which receiver chain
  gets it, so a stick can change hands (AF probe, swap of roles, release)
  without restarting its stream. The chunk goes into that chain's 16-deep
  queue; when the DSP falls behind, the oldest chunk is dropped
  (`chunk_drops` in the status, both chains together) so latency can never grow.
- The station's own chain always comes first. When both chains have a chunk waiting, a helper
  thread takes the other one's at the same time (`helper_thread`, chain only: AGC to audio
  ring; the DSP thread waits for it, and every decision stays there). In one thread the spare
  receiver of an AF check got what was left of the core: with a neighbour taken out (70 % of a
  Pi 3's) 34 to 43 % of its chunks were dropped, and the audio of 93.8 and 100.8 could not be
  aligned (2026-12-28). `dsp_cpu_percent` is both threads', up to 140 % during such a check.
- The DSP thread (one per station) runs, per chunk of either chain, AGC ->
  channel -> demod -> RDS -> stereo into the chain's 4 s audio ring, then
  the output pump moves frames of the active chain's ring (or the
  cross-fade of two, or silence while muted) into the FLAC encoder. The FLAC write callback hands each frame to
  `station_broadcast()`, which enqueues a refcounted buffer to every client
  and wakes the HTTP thread through an eventfd.
- The HTTP thread owns all sockets. Clients have a bounded send queue
  (512 kB); a client that does not drain it is dropped. New listeners get the
  FLAC header (STREAMINFO, total samples 0) and then join at the next frame
  boundary. A connection that has sent no request after 15 s is closed, as is
  one that has taken nothing of its answer for 60 s; with no file descriptor
  left, accepting pauses for a second (`close_stale_clients`, `on_accept`).
- A station whose receiver delivers no samples for 2 s (stick unplugged,
  USB error) has its listeners closed, so the players reconnect, and is
  destroyed, which closes the stick; the next request opens it afresh.
- Sticks are opened and closed by the HTTP thread only (as before): for an
  AF check the DSP thread sets `af.want_probe`, the HTTP thread (`af_broker`
  in its loop) tries `device_try_acquire()`, attaches the stick as
  `rx[!act]` and answers with `af.probe_result`; the DSP thread hands back
  sticks it is done with through `station.release[]`, which the HTTP thread
  stops and closes. When a station or a scan needs a stick and none is free,
  `af_reclaim()` sets `af.give_up` on a station that holds a probe and waits
  (up to 0.3 s) for it to be released; a probe in the middle of a cross-fade
  is not taken.
- Stations stop `idle_timeout_s` after the last listener leaves (checked in
  the HTTP thread's timer), or at once when a request for another station
  finds no free receiver (`station_create` takes over the station that has
  been idle longest). A station with listeners is never taken: HTTP 503.
  Listeners of a station that shares its reception count (`listened`,
  `idle_since`, kept up by `reap_idle_stations`).
- Which stick a station is on is certain only once its DSP thread has ended:
  an AF cross-fade can finish while `station_stop()` waits for the sticks'
  streams, and then the stick that was active before has been closed.
  `station_stop()` therefore returns the active one; using
  `station_device()` from before the call handed the closed one on (a crash,
  or a stick in use for good; fixed 2026-12-21).

## Signal chain and conventions

- The tuner is set onto the station (default) and `channel.c` removes the
  converter's DC offset with a ~10 s time constant (it must not follow the
  station's own carrier in quiet passages, see the comment there). With
  `--offset-tune`, for replay files and during a band scan the tuner is
  384 kHz above, the station sits at -fs/4 and is multiplied by j^n (a
  fixed 4-sample pattern, no multiplications) to bring it to DC. The
  tuning trial (a strong neighbour holding the gain down) may tune any
  offset: -fs/4 gets the (-j)^n pattern, anything else a complex
  oscillator (float recurrence within a block, renormalised in double
  between blocks). dspbench on the Pi 3, channel stage per second of
  signal: 178 ms centre, 182 ms fs/4, 187 ms oscillator.
- Stage 1: 64-tap Blackman low-pass, cutoff 190 kHz at 1.536 MS/s, decimate
  by 4 -> 384 kHz. Flat to 130 kHz, -58 dB at 250 kHz, -77 dB at 260 kHz.
- IF filter: 64-tap Hamming at 384 kHz, cutoff = bw/2 + 10 kHz, so the
  response is -0.1 dB at the nominal band edge and -50 dB 20 kHz beyond.
  60/80/110/150/200/250 kHz; auto mode (default) picks one from a 256-point
  spectrum of the IF input, see README. A change cross-fades old and new
  taps over one block. A band moved away from a one-sided neighbour
  (`channel_set_if_band`, lo/hi half widths) uses the symmetric filter of
  width lo + hi on the input turned by -(hi - lo)/2 and turns each output
  back by the value at its newest input sample, which equals the complex
  filter h[k] e^(jwk) whatever the phase reference, so the rotation table
  starts anew in each block; the stage-1 output (and so the IF spectrum)
  stays centred on the carrier. Cost (dspbench, x86): channel stage 11.1 ->
  14.6 ms/s. When it is used: see "A neighbour 100 kHz away".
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
  38 kHz carrier comes from the pilot phasor, normalised per sample (next
  item). sum = MPX, dif = 2 * MPX * subcarrier; both through the same
  192-tap 16.6 kHz FIR (-0.04 dB at 15 kHz, -59 dB at 19 kHz and for anything
  folding back from above 24 kHz; 128 taps at 16 kHz until 2026-12-14 lost
  1.7 dB at 15 kHz), evaluated every 4th sample (48 kHz), then L/R,
  de-emphasis (50 us default, 75 us option; matched pole plus a fitted zero,
  within 0.06 dB of the analogue curve to 15 kHz), output scale 0.98 / 2.454
  (100 % mono modulation = -1.1 dBFS before de-emphasis).
- 38 kHz subcarrier: -Im(c^2)/|c|^2 of the pilot phasor, i.e. sin(2wt) for a
  pilot sin(wt) as ITU-R BS.450 has it. Until 2026-12-13 it was cos(2 phi),
  90 degrees off, and `synth_mpx.py` / `synth_af.py` made their signals
  with cosine pilot and subcarrier, so every synthetic test passed while
  real stations lost their L-R programme and kept only its noise: on a
  recording of a pop station the decoded L and R correlated 0.998 (L-R at
  -45 dB, the noise floor); with the standard phase 0.676 (L-R at -22 dB).
  The generators now use sine pilot and subcarrier; left1k gives 57 dB of
  separation, the old decoder 0 dB on the same file.
- Pilot: found 4 dB above the 62 kHz noise, lost at 2 (2027-01-02, 8 and 4 before): with a pilot of 6.75 kHz it reads 6.5 at a noise
  reading of -25.6, 4.1 at -23.4, without one -6 at most at any noise.
- Quality (`gain` in stereo.h): with a pilot, linear in dB
  between noise -45 (1) and -33 dB (0). Until 2027-01-02 this was the blend's position (the highs of L-R above 2 kHz
  from -45 to -40, the lows to -33; `--flat-blend`, `--blend-start`); AF following and the filter near
  the threshold still go by it, L-R does not (see "L-R by frequency and moment").
  Calibration (2026-12-13, harness of channel + demod + stereo on
  `synth_mpx.py --mode silence` at noise 0.015..0.34): unweighted S/N in
  full stereo = -N - 3.6 dB (+-0.3) against a 75 kHz sine, 20 Hz..15 kHz;
  BS.468 weighting (rms) makes it 7.8 dB worse, quasi-peak a few dB more.
  Why -45: full stereo at -51 (47 dB, an ITU-style quality goal) was
  stricter than car tuners (Silicon Labs' blend patent US8417206 uses -40 dB
  of noise at the last full-stereo level as its example; Si47xx defaults:
  full stereo above 27 dB RF SNR, mono below 14 dB, i.e. -46 / -33 by the
  CNR measured below if that SNR is per 200 kHz, 2..3 dB less negative if
  it is narrower) and out of reach of a stick whose ADC range
  goes to the neighbours (the "strong local" below reads -42..-45 at the
  best gain), so locals never played full stereo. The blend was at -51/-45/-33
  from 2026-12-01 to 2026-12-13, and before that
  -44/-32 until it turned out that rtl_fm_streamer, on which that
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
  quality. On the DX station between two neighbours 100 kHz away
  (both about 11 dB weaker) even the 21 kHz probe wanders by several dB
  over seconds: with two interferers inside the IF the discriminator's
  second-order products sweep the whole MPX, so no probe band is clean
  there, and the estimate (3 s floor) still moves -43..-35 dB.
- L-R by frequency and moment (side.c, 2027-01-01, in this form 2027-01-02). L-R and its quadrature through one complex FFT of
  1024 points at 48 kHz (sine window twice, hop 512), L+R through another. The gain of a bin is x / (1 + x), not below -30 dB,
  x = programme to noise, the larger of two estimates: the decision-directed one (Ephraim and Malah, 0.993 of the last block),
  which hardly moves on noise alone, so that no single tones are left ("chirps"), but is late where something starts; and the
  hint of L+R: its power in this bin and block times what L-R had of it, mean of 65 bins and a quarter of a second, at most twice
  that of the last 50 ms (the stereo may have stopped), the noise taken 1.12 times for it (else chirps in mono programmes).
  The noise is the quadrature's power: its shape over the bins learnt over 0.7 s, its level from this block alone, over 33 bins.
- How the settings were found. Made-up signals first (five pieces of music, known programme), then real ones: both sticks on
  91.5 at once, one at 25.4 dB and one turned down to 12.5..0 dB (readings -42..-30), and 17 other stations as they came in
  (-59..-23). The error against the programme without its noise can be had without knowing it (Stein 1981): mean of
  |out - in|^2 - |noise|^2 + 2 noise * d out / d in, the last one by running it again with a little noise of the same strength added
  (Ramani 2008), strength from the quadrature at that moment and frequency (over 3 blocks and 17 bins). Checked where the
  programme is known: within 0.2 dB and the right order down to 0.1 dB, for steady noise, near the FM threshold and for bursts.
  (The first probe was the quadrature half a second later: wrong for bursts, it found slow noise estimates best, which
  are the worst.) The stations' own web streams are no use for this: other processing, 6 dB at best for 100.8 and 103.6.
  What turned out, error in L-R in dB, mono = 0, full stereo / L-R alone / with the hint and blocks of 512 / now:
  91.5 at -42.3: -12.5 / -10.5 / -12.7 / -12.9; at -36.9: -7.8 / -6.6 / -9.4 / -9.8; at -30.0: -2.7 / -3.2 / -5.7 / -6.2;
  100.8 at -39.7: -13.0 / - / -13.2 / -13.5; 101.8 at -29.3: 11.2 / - / -2.0 / -2.4; 102.2 at -26.4: 5.4 / - / -2.5 / -2.9;
  90.4 at -27.1: 7.9 / - / -1.2 / -1.3; 104.7 at -30.7: 13.6 / - / -0.2 / -0.6; 105.0 at -30.7, interference in bursts: 7.2 / - / -4.6
  / -10.6; two of 17 are 0.2 worse than with 512 (96.9, 104.9: L-R 9 and 14 dB below its noise). L-R alone was worse than full stereo
  on processed programmes at good reception, which the unprocessed test music had not shown.
  Blocks of 2048 gain another 0.3 dB on tones, but noise 20 ms ahead of every attack. Nothing in it: a better curve than
  x / (1 + x), the last 30 ms of the bin itself, neighbouring bins (+0.1..0.4 dB, all with chirps); a gain that is told the programme's
  power would be 1..1.5 dB better.
- Where stereo ends: -33..-28 dB with the blend. L-R is better than mono down to -23 (made-up, reading -28.7: L and R 13.6 dB against 6.1
  in mono; -25.3: 9.5 / 5.6) and adds 0.4 dB of noise in silence, less near the threshold, and no clicks that are not in L+R as well. So
  -26..-23 now, where the pilot goes. Share of L-R kept, lows / highs, before and now, the same reception through both:
  90.4 (-26.9): 0 / 0 -> 77 / 82 %, 102.2 (-25.9): 0 / 0 -> 76 / 61, 101.8 (-26.9): 0 / 0 -> 68 / 70, 96.9 (-29.1): 13 / 18 -> 62 / 75,
  104.7 (-30.1): 27 / 25 -> 71 / 63, 105.0 (-30.8): 49 / 47 -> 91 / 85, 89.8 (-32.2): 50 / 64 -> 78 / 91; 100.8, 103.6, 89.4: 0..2 more.
- The quadrature as the measure of the noise, on real stations: 2 to 3 % of the programme's amplitude leaks into it (1..2 degrees), its
  power is that of the noise in L-R within 0.3 % (95.1 and 105.9, hardly any L-R).
- Logic test (tools/logic_test.c, 2027-01-02). It found: the hint outlasting the stereo by half a second; chirps in mono
  programmes; and that the fade between stereo and mono never was one: `warm` ends at 3 and the code waited for more, so `cap` (and the
  blend's gain before, since 2026-12-12 at the latest) followed each reading at once, in steps every 85 ms. Now 0.3 s from all
  to nothing. The quality (`gain`) is left at once, without the dead band and the slow steps that never ran: AF following and the
  tracking filter were tuned and tested that way.
- The log reports what holds stereo back as a whole (`cap`: no pilot, echoes, a reading above -26). The band scan leaves
  it out (`blend_enabled` 0): it only wants the readings.
- Real stations (2026-12-13, rtl_sdr recordings of seven stations at the
  service's AGC gain and IF, readings -62..-32, replayed through channel +
  demod + stereo): CNR in 200 kHz from the IQ spectrum (noise = 10th
  percentile of the bins) = -N - 19 (+-0.7) on six of them (synthetic:
  -N - 19.8), so the old rtl_fm_streamer table (-46 ~ 27 dB, -41 ~ 20,
  -32 ~ 10) still holds and the "2 dB more" did not show. The seventh, a
  strong station (39 dB CNR), reads 7 dB more noise than its spectrum
  suggests (noise inside the channel, not under the floor). The stereo
  S/N of the reading: in those recordings, decoded with the subcarrier
  still 90 degrees off, L-R held nothing but noise, which measured within
  0.7 dB of -N - 3.6 for readings -51..-32; the two strongest came out
  2..3 dB noisier than their readings (-62, -52) say. The MPX gaps agree
  where they are clean: 16..22 kHz holds about -45 dB of the transmitters'
  own processing products on strong stations (the 62 kHz probe is right
  there), 61..66 kHz is fouled on one (there the 21 kHz probe wins).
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
  A failed block in sync is repaired by soft decisions (`soft_fix`: the up
  to six least sure symbols, every combination, the cheapest passing one;
  a symbol flips two adjacent data bits). `tools/rdsbench.c`, built with
  `-DRDS_TEST_HOOK`, counts blocks right and wrong against the groups
  `tools/synth_af.py --groups` sent; RDS_SOFT_L, RDS_SOFT_COST,
  RDS_SOFT_EACH and RDS_HARD in the environment change the decoder for
  such comparisons.
- ICY: `icy-metaint: 16384`; every body byte including the FLAC header counts.
  Title `"PS - RT"`, re-sent only on change and at least 2 s apart.

## AF following

See af.h for the overview and the README for the behaviour. Details:

- Measure: the stereo decoder's per-block noise reading (`block_db`, the
  lower of the 62 and 21 kHz probes, before the 3 s floor) is collected per
  chain from the third block after tuning; the median of up to 24 blocks,
  with what a neighbour 100 kHz away is worth added (`rx_reception`), is
  the frequency's figure. A spare stick measures 2 s (2.5 s at most while
  the PI has not come in), tuned 384 kHz off: its DC estimate (10 s time
  constant, centre tuning only) has not settled, and the converter's offset
  would sit on the carrier. Same stick, same gain (the station's, stepped
  down 3 at a time when the ADC clips after 0.25 s) for the current
  frequency and the AFs. The single stick measures 0.75..1.2 s, centre
  tuned like the station.
- Retune: `rx_tune()` sets the frequency, replaces the queued chunks and the
  next 6 (64 ms, PLL settling plus transfers in flight; the scan uses 4)
  with silence frames, so the chain's audio clock keeps running, and resets
  the pipeline (keeping the DC estimate) at the first real chunk.
- Schedule (`af_interval`, holds): see the README. On the Pi a check costs
  a second chain for its duration (37 -> ~70 % of a core); RMF FM with 25
  AFs, none of them better here, checked six of them every 45 s before.
- Decide: an AF with the PI followed and 3 dB (`AF_BETTER_DB`) lower noise
  than the current frequency, in the check and again in a second round of
  both. The AF list counts an AF only after it was received twice (`af_seen`
  in rds.c): a weak station's RDS invented 99.4 MHz once in testing.
- The quick way (`quick` in af.h, poor reception only): see the README. `start_check` glances
  (`glancing`), `quick_plan` sorts by level, `probe_next` takes the first AF that is 8 dB
  (`AF_CLEAR_DB`) better than the station's own chain reads (which is another stick at another gain,
  hence nothing below 8), `try_align` has the second look (`unproven`, `AF_PROVEN_DB`). Synthetic, home
  -31 dB and AF -42: switched 9.4 s after the start, 22 before; on the Pi 93.8 (-24) -> 100.8 (-38)
  after 11.8 and 11.3 s, 29.9 before (2026-12-28).
- Align (`af_align`): mono 48 kHz averaged to 8 kHz; 1 s of the active
  chain ending 0.75 s ago is correlated (FFT, 32768 points) against the last
  2.5 s of the new one, normalised per lag; the peak must reach 0.5. Then
  +-9 frames at 48 kHz on 0.25 s. The result is k: frame i of the old ring
  is frame i + k of the new one, independent of when the chunks came in.
  Needs 2.5 s of audio from the new frequency; tried every 0.5 s for 12 s.
- Cross-fade: raised cosine over 4096 frames from the current output
  position; the pump waits while the new ring has not reached i + k yet,
  then continues from i + k + 4096 on the new chain: the backlog (new audio
  early) goes out at once. Then `act` flips, the old stick is released, and
  `freq` is the new frequency (`home_freq` stays, `station_find()` matches
  both).
- Texts: the ICY title and the status show the programme's PS/RT, kept per
  station (`text_ps/rt`, updated once a second from the active chain, reset
  when the PI changes), so a switch does not blank them.
- Logged `lead` ms is approximate (+- one chunk: the two chains' chunks are
  processed in arrival order); k itself is exact.

Synthetic results (x86, band of `tools/synth_af.py` files, two virtual
receivers): home noise -36 dB, AF -51 dB with the audio 40 ms late, a decoy
with another PI at -61 dB: decoy skipped, AF confirmed and switched 23 s
after the start, the capture has a single programme offset over 42 s (no
frame skipped or repeated), the 10 ms correlation with the programme never
falls below 0.99 around the switch and the residual has no step (no click).
AF 60 ms early: the same, backlog sent at once. One receiver, home at -32 dB
(`--af-poor -36` to trigger it with RDS still decodable): 1.75 s of silence
for two AFs, then on the AF (its 40 ms of delay skipped, as expected without
a second stick). A station or band scan takes the probe's stick
within 5 ms; a station stopped while its probe is aligning shuts down cleanly
(ASan/UBSan clean). The receive path is unchanged: `stereo_test.sh` gives
exactly the figures below.

More synthetic cases (ASan/UBSan clean): four AFs with nothing there
(band frequencies without a recording) take 0.25 s each by the quick look;
with one receiver a search of five AFs, four empty, pauses 2.2 s. An AF
with a neighbour 100 kHz away at 0 dB: PI read at 150 kHz, noise at 60 kHz
(-43..-47 dB against -32), switched. The AF changing to another PI 53 s
in (`cat` of two recordings): after 3 s "looking for the programme", the
home frequency measured, cut back to it; with one receiver the search goes
back home in 1.3 s. Regional variants D4C1/D7C1: switched by default, held
as another programme with `--af-reg`.

On the Pi (two R820T sticks, eastern Saxony): MDR KULTUR 96.2 -> 95.4
(-39 -> -47 dB, aligned 4 ms, correlation 1.00), MDR Sachsen 98.2 (D7C1)
-> 92.2 (D4C1) with REG off (-42 -> -51 dB, 8 ms, 1.00); DSP 72 % of a core
during checks, no drops. Deutschlandfunk and RMF FM list many AFs none of
which is receivable there: all held. With one stick and KULTUR made to
count as poor, a search of six empty AFs took 10 s of silence before the
quick look, 3.6 s after it.

On the synthetic signal RDS fails at about -33 dB (44 % bad blocks at
-34.8), which is why `--af-poor` defaults there: beyond it the PI and the
AF list are only known from before. (Measured with the hard-decision
correction; soft decisions, 2026-12-05, roughly double the blocks there.)
Real stations do better (2026-12-13, PR3 recorded at -40.9 with noise
added): 1.5 % bad blocks at -37.0, 3.3 % at -34.2, 5.2 % at -32.9, 12 %
at -31.7 with PS still complete, 24 % at -30.4 without a PS in 21 s, no
sync at -24. PR1 live at -32.2: 10 %. So RDS lasts about 3 dB beyond
`--af-poor`; -33 stays as the point where the audio is mono.

### Listening before switching (2026-12-27)

A station squeezed between two others 100 kHz away (103.6 here, IF moved to
100 kHz below and 30 above) read -40 dB, its AF -38: it stayed, and sounded
off-tune. With one side of the IF below 75 kHz only the 21 kHz probe is left,
and what the neighbour and the cut sidebands do to the audio does not reach
that gap. (Most of what was wrong there was the filter itself, see "A
neighbour 100 kHz away".) So the sound itself is compared (compare.c), on both
sticks at once:

- With A = S + Na and B = gS + Nb (S the programme, both lined up), the
  cross-spectrum over 2 s holds only S; |A|^2 - |AB*|/g is what A has of its
  own, |B|^2 - |AB*|g what B has. g by 280 Hz groups from the loudest cells,
  where the noise does not count. ITU-R 468 weighted, 0.3..15 kHz. It sees
  down to about 30 dB below the programme (g is not known better). Repeats
  within 1 dB over 7 s.
- 17 programmes on two frequencies each, live, 28 s, mono sum, with the filter
  as it was then (dB, +: the first is better):

  | pair (MHz)   | reading | sound | |
  |--------------|--------:|------:|---|
  | 93.9 / 105.9  | +17.3 | +4.4 | |
  | 101.0 / 102.4 | +15.2 | 0.0  | regional versions: their differences hide the noise |
  | 103.0 / 90.8  | +12.3 | +2.0 | |
  | 88.2 / 96.0   | +10.5 | +5.9 | |
  | 100.8 / 93.8  | +9.9  | +0.5 | |
  | 95.4 / 96.2   | +7.7  | +1.2 | |
  | 91.1 / 103.5  | +7.1  | +7.2 | |
  | 99.0 / 92.5   | +7.1  | +0.4 | |
  | 103.9 / 104.5 | +4.8  | +2.5 | |
  | 103.0 / 106.7 | +3.7  | -3.4 | **the reading is wrong** |
  | 90.9 / 95.9   | +3.7  | -1.9 | **the reading is wrong** (the first one's IF 30+100) |
  | 92.2 / 98.2   | +2.8  | +0.7 | |
  | 103.6 / 96.7  | +2.5  | +4.2 | (103.6 at 75+75 this time) |
  | 97.3 / 99.5   | -1.5  | +1.4 | |
  | 90.1 / 91.8   | -3.2  | +1.5 | |
  | 105.2 / 105.6 | -8.0  | 0.0  | regional versions |
  | 89.2 / 106.2  | -20.1 | -3.5 | |

  Beyond 8 dB the reading was never wrong, so such an AF is taken without
  listening, and one that much worse is not listened to.
- What it cannot tell: whether the two transmitters send the same. 103.0 and
  106.7 (one national programme) differ by some 20 dB down in mono, both ways
  alike and at any IF width, 8 dB above what the noise readings explain; so do
  97.3 and 99.5. Differences of 2..3 dB mean nothing there: on the first
  evening 103.0 (reading -45.5, full stereo) was left for 106.7 (-39.9, highs
  mono) for 2.4 dB. So it takes 4 dB now to go against the readings and 3 to
  hold a switch back (2 and 1.5 at first), and the blend's position counts, 2 dB
  from mono to full stereo (at first only a filter that forces mono, 1 dB).
- compare.c agrees with the analysis in numpy within 0.3 dB; 265 ms of CPU for
  10 s on the Pi 3 (2.7 % of a core).

### A neighbour 100 kHz away (2026-12-27)

The rules for a neighbour 100 kHz away came from `tools/synth_mpx.py`: a tone
in the wanted station, THD+N at the output. That says how much of the neighbour
gets in, and nothing about what the filter does to a real programme, whose
loud passages reach much further out than a tone at 80 %. With the comparison
above the same recording (both stations of a pair, raw samples) could be
judged through different filters. Programme over noise and distortion, weighted, dB:

| station | its neighbour | the rules then          | 150 kHz fixed | the rules now          |
|---------|--------------:|------------------------:|--------------:|-----------------------:|
| 103.6   | -8 dB         | 6.2 (100 + 30, mono)    | 19.8          | 18.6 (150 kHz, stereo) |
| 90.9    | -5 dB         | 11.7 (30 + 100, mono)   | 11.1          | 11.7 (110 kHz, stereo) |
| 104.5   | -2 dB         | 11.2 (20 + 100, mono)   | 16.9          | 17.5 (40 + 75, mono)   |
| 90.8    | +5 dB         | 6.9 (100 + 20, mono)    | no programme  | 11.3 (55 + 30, mono)   |
| 96.0    | +8 dB         | 11.7 (20 + 75, mono)    |               | 10.7 (30 + 55, mono)   |
| 103.5   | +11 dB        | 10.3 (100 + 20, mono)   | no programme  | 10.6 (55 + 30, mono)   |

(55 is 75 since the same evening, see below. kHz below + above the carrier; the narrow side is the neighbour's. RDS blocks decoded, good / bad, in 38 s: 104.5
1345 / 130 then, 1656 / 53 now; 90.8 1008 / 264 and 1094 / 209. 96.0 is a weak one,
-26 dB, and went back and forth between two bands under the old rules.)

So the rules were measured again on real programmes: a recording of a strong
station (101.0 loud pop, 93.9 talk, 90.1 pop), filtered to +-105 kHz, another
one's moved 100 kHz beside it at -14..+20 dB, noise 26 dB below the station,
through the receiver's own channel, demodulator and stereo decoder for each of
12 bands; the reference is the station alone at 250 kHz, and what the output
has in common with it over 1..4 s is the programme (here at one and the same
clock, so it sees down to 45 dB). The table is in the README. In short:

- up to -6 dB 150 kHz is as good as anything, and it keeps the stereo; 110 kHz
  (stereo with 22 dB of separation) is better by 0..13 dB at -4 dB;
- from there a moved band, mono: 75 / 40 wins to +3..+6 dB, 75 / 30 to +13..+15,
  75 / 20 above. 40 / 40 is 1..3 dB behind 75 / 40 at 0 dB for pop and 7 for talk;
- the far side must not be much wider than the near one: 100 / 40 instead of
  75 / 40 costs the talk station 10 dB, 100 / 30 instead of 75 / 30 7..8, 100 / 20
  instead of 75 / 20 8..9. Narrower (55 / 30, 55 / 20) sounds the same within
  1 dB and costs RDS: 55 / 30 was in use for a few hours, until its RDS was
  measured (good blocks of 100 on a recording of 101.0, noise 32 dB down):

  | neighbour | 75 / 75 | 75 / 40 | 55 / 30 | 75 / 30 | 75 / 20 | 100 / 20 |
  |----------:|--------:|--------:|--------:|--------:|--------:|---------:|
  | -6 dB     | 61      | 96      | 93      | 97      | 93      | 93       |
  | 0 dB      | 17      | 90      | 92      | 96      | 95      | 94       |
  | +3 dB     | 2       | 88      | 92      | 96      | 93      | 94       |
  | +6 dB     | 0       | 79      | 84      | 92      | 92      | 93       |
  | +9 dB     | 0       | 71      | 77      | 91      | 91      | 92       |
  | +12 dB    | 0       | 51      | 59      | 84      | 92      | 92       |
  | +15 dB    | 0       | 22      | 39      | 73      | 85      | 86       |
  | +22 dB    | 0       | 0       | 0       | 13      | 66      | 69       |

- the same table says how an AF check has to look for the PI: it read it through
  at least 150 kHz, and so an AF beside a neighbour from about +2 dB up never had
  one ("no PI", on hold for up to 2 h): 90.8, 93.8 and 89.8 here, whose PI the
  scan does find. It takes 75 / 30 or 75 / 20 now (rds_band in station.c);
- the spectrum criterion (12 dB between the station and everything beyond
  60 kHz) asked for 110 kHz from about -12 dB on; it is left out now on a side
  with a neighbour 80..125 kHz away (`known` in channel_auto_if), and the
  measured steps decide alone;
- in stereo the neighbour comes through much more: programme over noise and
  distortion of left and right together, neighbour at -6 dB, 150 kHz, hardly any
  noise added: 101.0 20.0 dB (mono sum 49.1), 100.4 13.3 (45.3), 90.1 17.2
  (48.7); 110 kHz 1..2.4 dB better. It goes with the neighbour's level, 1 dB per
  dB, and so does noise with the noise reading, so the one can be given in the
  other: level - 37 dB through 150 kHz (36.8, 37.2, 36.5), - 39 through 110
  (38.4, 39.6, 38). The probes leave it out on purpose (it comes in bursts), so
  the blend adds it to the noise reading (`neighbour_db` in stereo.c): full
  stereo up to about -8 dB, and at -4 dB the highs of L-R mostly mono, which
  holds what is heard at the level the blend holds noise at;
- the same figure fits mono in the moved bands, where it is the sum that suffers:
  the noise reading at which the station alone sounds as bad (468 weighted, by the
  sweeps without a neighbour; 93.9 has none, so by 101.0's, 3 dB lower) against
  level - 39 dB:

  | neighbour | band    | 101.0 | 93.9 | 90.1 | level - 39 |
  |----------:|---------|------:|-----:|-----:|-----------:|
  | 0 dB      | 75 / 40 | -36   | -40  | -39  | -39        |
  | +2 dB     | 75 / 40 | -31   | -37  | -37  | -37        |
  | +4 dB     | 75 / 40 | -29   | -36  | -33  | -35        |
  | +6 dB     | 75 / 30 | -30   | -32  | -30  | -33        |
  | +10 dB    | 75 / 30 | > -28 | -31  | -29  | -29        |
  | +14 dB    | 75 / 20 | > -28 | > -28| > -28| -25        |
  | +20 dB    | 75 / 20 | > -28 | > -28| > -28| -19        |

  (> -28: worse than with noise 8 dB down, where the sweeps end; 1..8 dB worse.)
  So AF following goes by both together (`rx_reception` in station.c), and so do the
  page's noise tile and graph and the bars of the station list. It went by the probes
  alone at first, as nothing beside such a neighbour ever gave a PI; once it did
  (see above), that would have sent a single stick from a station at -31 dB to one
  beside a neighbour at +14 or +20 dB, which "read" -37 and -35 (synthetic test,
  reproduced). And 93.8 beside 93.9 (+24 dB) read -38..-46, a decent station, as
  good as its AF 100.8. On the air with both: 93.8 (-15 now) goes to 100.8 (-34)
  35 s after tuning in, and 104.5 (neighbour at 0 dB, mono, -35.5 instead of
  about -39) to 103.9 (-39.5), which sounds the same (10.9 dB against 10.6) and
  has two thirds of the stereo;
- (90.1's figures were taken with 93.9 as the neighbour at first, whose
  recording has 93.8 in it, 100 kHz below and 21 dB down, which then sat on the
  station itself: 30 dB of programme where there are 49. With 101.0 as the
  neighbour the three stations agree. The neighbour's own loudness counts, too:
  with 100.4, a quiet programme, beside it 90.1 has 25.1 dB, 7 more);
- a neighbour on both sides, equally strong (101.0 between 93.9 and 90.1, 90.1
  between 101.0 and 100.4): each side by its own level, as it is, is 2..9 dB
  short of the best at -3 dB (110 kHz up to -2 would do) and 2..5 dB at +5..+7
  (80 kHz up to +7). Left as it is: the few such stations here are too weak to
  listen to;
- the hysteresis is 1.5 dB there (and ten seconds), as the steps are close
  together and a band that is too narrow costs as much as one that is too wide.
  90.9 with its neighbour at -5 dB stayed in the mono band for good after a
  first look that said +1 (once -3); so there is none in the first 13 s, and the
  wide view averages 31 short spectra spread over each second instead of 16
  from one 5 ms stretch, and 28 over the first 0.15 s.

### Taking the neighbour out, and following the programme (2026-12-28)

What started it: 106.6 (weak, 5 to 6 dB over the noise), 106.7 21 dB stronger, 106.5 2 dB
weaker. The spectrum showed that 106.7's envelope is constant within 6 %, and one
limiter with a five-tap fit took it from -22 to -57 dBFS, the noise floor. In cancel.c:

- the first stage has the middle between the two at DC (`CN_MID_HZ`), so that both are in
  its flat part (+-140 kHz); the output has the station at DC, 121 samples late. When it is
  switched on or off the output is held for the filters' length (0.5 ms, `hold`), and the
  discriminator starts anew (`restart`);
- limiter in a band of +-75 kHz at first: wider follows the neighbour's peaks better, but
  the station gets in. What of it is in the limiter's input comes out at half its level plus
  a mirror image on the other side of the neighbour; the subtraction then takes half of the
  station too. So the station as found (+-60 kHz, its envelope limited) is taken out of the
  input for the second and third pass, with +-100 kHz. One pass gives 13 dB where three
  give 17..21 (101.0 beside 90.1 at +21 dB); 47 taps are as good as 97;
- the fit must be held (`FIT_HOLD`): five free taps on a neighbour that is silent for a
  moment are only pinned at its carrier, and least squares uses the rest to take out the
  station, whose traces the limiter's output has. 101.0 beside 100.4 at +21 dB: 0 dB of
  programme without, 27 with. Loud neighbours gain as well (at +5 dB 18 -> 26, synthetic).
  All first tests were with loud ones, which hid it;
- more taps (9, 15, 25) help with late echoes (10..20 us, 24..28 dB down) only at +28 dB, by
  3..6 dB, and cost 1..6 dB at +5; the limiter at 90 / 115 kHz for strong neighbours is 1..2 dB worse;
- what is left is strongest near the neighbour's carrier, hence 40 kHz on its side from
  +16 dB and 30 from +25 (101.0 beside 100.4 at +21 dB: 75 / 75 10, 55 / 55 25, 75 / 40 27);
- the same steps hold near the threshold with track.c on (5.5 and 8 dB of carrier over noise):
  at +10 dB 55 / 55 is level or up to 1.3 dB better than 55 / 40, at +17 between level and
  3 dB worse, at +21 2..4 dB worse. 40 / 40, which it is with a neighbour from -3.5 dB on the
  other side, costs up to 1.5 dB. Synthetic, very loud programmes had 55 / 55 6 dB better at
  any level, and 106.6 (loud, too) is on their side by 0.2 to 1.1 dB, see below;
- `cancelled_noise` is the noise reading that AF following and the page compare by, by the
  tables in the README (mono programme over the rest is about the reading less 6 dB);
- recordings limit the test at +28 dB: the neighbour's has noise and neighbours of its own.

track.c: the discriminator's output through a low-pass (8 kHz; 12 and 16 are 1..4 dB worse
at the threshold) is the turning; +-40 kHz there (30 and 50 up to 1 dB worse). It gives
nothing from 8 dB of carrier over noise on, so it is on from a noise reading of -28 dB
(`track_decide`) and faded in and out over a block (`sum_mix` in stereo.c).

The noise reading does not show either gain: with a neighbour in the band the probes read
the neighbour's clean signal at times. On the air it was a listening test on 106.6 (preferred
to the version before and to a mere 80 kHz filter), the RDS of 93.8, and the station's web stream:

106.6 carries ESKA's network programme, and so do the web streams of all its stations. A minute
of IQ (rtl_sdr, 1.536 MS/s, 384 kHz above) together with the MP3 stream, the IQ played through
each version with `--file`, and the stream as the reference: programme over the rest by coherence
(1024 points, one second), ITU-R 468 weighted, mono sum. The two drift against each other by up to
1 ms in 20 s and jump by 0.3 s between songs, so the lag is taken every half second and the
reference resampled along it; without that nothing above 1 kHz is coherent. In dB, three minutes
within two hours (106.7 at +18..+21 dB; 106.5 at -3.5 in the first, above -1.5 in the second):

| recording | before (75 / 20) | before, 80 kHz | cancel=0 | 40 / 40 | 55 / 40 | 75 / 40 | 55 / 55 |
|-----------|-----------------:|---------------:|---------:|--------:|--------:|--------:|--------:|
| 1         | -3.3             | -1.1           | -0.8     | 0.6     | 1.6     | 1.2     | 2.0     |
| 2         | -7.9             | -2.9           | -4.9     | -1.8    | -1.5    | -2.7    | -0.4    |
| 3         | -4.2             | -0.5           |          | 0.0     | 0.2     |         | 0.4     |

(The last four with the neighbour taken out and track.c on.) The scale ends early, as FM and web
are processed differently: 101.0, a strong station, has 14.3 dB against its own stream, before and
after alike. Following 5 or 12 kHz instead of 8, or +-30 or +-50 kHz instead of 40, is within 0.2 dB.
So the free side stays at 55 kHz up to a neighbour of -1.5 dB there while the filter follows the
programme (`FREE_SIDE_EASE_DB`). 55 / 55 is not worth it: up to 1.1 dB more here, 2..4 less with the
recordings at +21 dB. Before, 75 / 20 was the wrong choice for a station this weak: a plain 80 kHz
filter had 2 to 5 dB more. `--no-cancel` still does that.

Tried and dropped (2027-01-01): taking out the weaker neighbour on the other side as well (106.5 beside
106.6). The station and that neighbour were estimated in turn (followed with +-40 kHz, constant envelope,
soft decisions), three rounds. Synthetic, the strong one at +20 dB, 5.5 or 8 dB of carrier over noise: nothing
with the weak one at -6 dB, 0.2 to 0.3 dB at -3.5, 0.5 to 0.7 at -1.5; without it altogether 0.2, 0.4 and 0.6
to 1.0. On the air, three minutes of 106.6 against its web stream, 106.5 at -5.2, -3.3 and -3.7 dB:
0.0 dB in all three (-5.8, -8.3 and -6.9 dB before and after). It only repairs what a filter too
wide lets in (75 / 40: 0.5 dB better), and the filter in use is not.

Same day: 2.304 MS/s instead of 1.536 gives weak stations nothing. The noise of 90.4, 93.8 and 103.6, five
pairs of recordings each, changed by +0.3 to -0.9 dB, no clear direction. The Pi 3 takes it in
beside a station on the other stick (56 bytes lost in 30 s).

Tried behind it and dropped (2026-12-28): noise reduction by frequency and moment (a
decision-directed Wiener filter on the sum, its noise level from a probe at 17 kHz between programme
and pilot). It measured 0.8 to 1.1 dB better on 106.6 against the web stream and 1 to 3 dB on synthetic stations
near the threshold, but by ear 106.6 and 90.4 were best without it. A treble cut that goes with
the noise measured worse than nothing on nearly all programmes.

### 200 kHz away, no neighbour, gain, multipath (2026-12-27)

The same check for the other rules that came from test tones:

- a neighbour 200 kHz away (101.0 + 90.1, 100.4 + 101.0, 100.4 + 90.1, 90.1 +
  101.0): 250 kHz to 200 at -3 dB is early enough (250 lets it in from +5..+10
  dB), 200 to 150 kHz at +22 dB was too late: with 101.0 as the neighbour 200
  kHz breaks down from +17 dB (at +20 dB 26 dB of programme against 44 through
  150), while from +10 dB on 150 kHz is never worse, stereo included. Now at
  +12, and 110 kHz from +28 (+35 dB: 27 against 9). Table in the README;
- no neighbour, noise 40..8 dB down, three stations: 250, 200 and 150 kHz are
  the same within 0.2 dB from 14 dB up, 110 is as good in mono and better by
  1..2 dB at 8 dB (reading -28), 80 never. So 150 kHz from -44 dB and 110 near
  the threshold stay;
- the AGC against fixed gains, the same station on the other stick at the same
  time, eleven stations: it sat within about 1 dB of the best fixed gain (the
  optimum is flat, 20..33 dB, on most; 90.4, at -21 dB, jumps too much to tell);
- the multipath figure does not mistake a neighbour 100 kHz away for an echo
  (-16..-7 dB, three stations: 3, 6 and 2..3 % with and without).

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
- `tools/logic_test.sh` - what the stereo decoder has to do on any signal (no hardware, 5 s).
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

FLAC levels (2026-12-29, `flacenc.c` alone, block 2048, 21 to 24 s of audio of each station;
kbit/s; % of one Pi 3 core, the same for all of them):

| level | CPU    | 101.0 | 100.4 | 103.6 (mono) |
|------:|-------:|------:|------:|-------------:|
| 0     | 0.65 % | 1119  | 799   | 1002         |
| 1     | 0.74 % | 1112  | 742   | 687          |
| 2     | 0.92 % | 1110  | 736   | 686          |
| 4     | 1.04 % | 970   | 668   | 604          |
| 5     | 1.53 % | 967   | 663   | 604          |
| 8     | 4.71 % | 913   | 638   | 576          |

The default is 1 (2 until then): the least load that still has mid/side stereo. Without it, at
level 0, a station in mono costs as much as two channels. Blocks of 4096 make 1 % less data at most.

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
was not implemented. (Later the tuning trial, 2026-12-04: it moves a strong
neighbour 100 kHz beyond the edge of the samples and searches the gain.
99.8 MHz with 100.4 at +46 dB: 268 kHz below, gain 19.7 -> 25.4 dB, noise
-10.9 -> -13.2 dB, kept. 100.8 with 100.4 at +27 dB, 468 kHz above, and
106.7 with 106.2 at +14 dB, 368 kHz above: the gain went up to 28 / 36
dB without clipping, but the noise stayed within 0.3 dB, so these two
are limited by the signal itself, not by the receiver.)

Narrow IF settings read a lower 62 kHz noise partly because the IF filter
itself attenuates the RF noise at +-62 kHz (110 kHz: -15 dB at 65 kHz), not
only because interference is excluded; the blend thresholds are calibrated
for the 150..250 kHz settings.

All three live stations decoded RDS (PS and RadioText) within 10 s and the
captured streams pass `flac -t`. No chunk drops in 15 minutes.

## Real-signal checks (2026-12-13)

rtl_sdr recordings of eight stations (readings -62..-32, both sticks),
replayed through channel + demod + stereo + RDS + a copy of the multipath
detector (`realcheck`), against things the synthetic tests cannot know:

- L/R orientation (after the 38 kHz fix): an independent reference decoder
  (FFT filters, Hilbert pilot, exact analogue de-emphasis) on two stations'
  MPX gives L-R correlation +0.98 / +1.00 with ours: left is left.
- De-emphasis: against that reference the one-pole filter was +0.6 dB at
  10 kHz, +1.0 at 12.5 kHz (identical on synthetic and real signals); the
  fitted filter is within 0.07 dB to 12.5 kHz, -0.3..-0.7 dB at 14..15 kHz
  from the 16 kHz low-pass of that time (the 16.6 kHz one since
  2026-12-14: whole chain within 0.06 dB to 15 kHz on the synthetic test,
  separation and THD+N unchanged).
- Clocks: the Polish stations' pilots (four transmitters, apparently
  GPS-locked) all read 18999.986 Hz: stick 0 runs 0.7 ppm fast; stick 1 on
  the same station reads the same within 0.3 ppm. German pilots are off by
  -41..+26 ppm (within the +-2 Hz of BS.450), one wanders by 190 degrees.
  Tuning errors are 50..350 Hz: nothing to correct.
- Both sticks on the same station and gain: noise reading -61.9 / -61.6 dB
  (AF item 7: within 1 dB).
- Deviation: peaks 69..100 kHz on clean stations, audio peaks -4.0..-1.25
  dBFS, no clipping except noise clicks on a station at -32 (0.0001 %).
- Auto IF: on the two stations with neighbours the choice (200, 150 kHz)
  was the one with the lowest reading and no interference peaks.
- Multipath: clean stations read 2..6.5 % (threshold 12 %); IF 150 does
  not raise it on clean stations (3.5 / 6.1 / 11.8 % at 150 against 3.5 /
  6.1 / 11.1 at 250); a weak station with a neighbour reads more at narrow
  IF (9.7 -> 15 %), the neighbour's power diluting the figure at wide IF.
  The 12..30 % calibration (synthetic echoes) has no real reference here.
- RDS corrections: a corrected block A that is not the PI (false repair)
  in 0.4..6 % of the corrected A blocks, none uncorrected; the PI guard
  keeps them out. Adding the hard-decision fallback (`RDS_HARD=2`) repairs
  4..5 % more blocks on weak stations with no more false PIs.
- FM threshold clicks (2026-12-14; MPX samples over 100 kHz deviation,
  grouped within 1 ms): none on four stations at -62..-41 at their IF; the
  weak one with no neighbours (-32 at 250 kHz) had 81 a second. At fixed IF
  widths 250 / 200 / 150 / 110 / 80 / 60 kHz: clicks 81 / 2.9 / 0.4 / 0.1 /
  1.4 / 0.6 per second, RDS 484 / 723 / 720 / 609 / 59 / 0 blocks right,
  reading -32.2 / -33.6 / -33.8 / -33.6 / -33.4 / -33.2. 150 kHz is the best
  compromise for stereo, RDS and clicks; 110 still has the RDS and the
  lowest click rate (the existing step near -27). The automatic IF had
  picked 130 kHz there (30 below, 100 above) for a "neighbour 100 kHz
  below", 7 clicks a second: it was a narrow signal 135 kHz below that
  spilled into the -100 kHz window of the wide view. Both are fixed (150
  kHz from -44 dB; wide-view candidates must be centred within 20 kHz of
  their raster point); on the replay it now goes 250 -> 200 (adjacent) ->
  150 (weak) with 0.9 clicks a second. Six synthetic neighbour cases (+-100,
  +-200, +150 kHz, -12..+8 dB) gave the same IF as before; the +150 one is
  now named at its real offset (+153) instead of +100.

## Band scan (2026-12-27)

The scan of the first weeks measured 64 ms per capture at a fixed gain and
listed the channels 8 dB over the floor and above both neighbours. What it
missed was measured on 8.5 s rtl_sdr recordings of the whole band (19
captures at 28 dB, a new aerial), every channel demodulated with four IF
shapes (75/75, 30/100, 100/30 and 20/20 kHz below/above).

- Whose pilot is it: over 8.5 s a pilot's frequency reads to 0.02 Hz, and
  the transmitters differ by more (-1.0..+0.8 Hz here; the GPS-locked ones
  sit together within 0.1). A leaking neighbour shows up with the
  neighbour's frequency, a carrier 60..100 kHz off the channel, or a
  deviation under 3 kHz. By that the band had 91 stations, down to ones
  that are only just there, and three mixing products (99.8, 100.1, 101.6).
- On the recordings: the old scan listed 51 of the 91, four of them marked as
  mixing products; the new one 83, 79 and 83 at three moments of them, one
  marked wrongly once. Both list the three products and mark two. Besides
  the old one listed two channels with nothing on them, the new one 5..7
  faint ones (32..38 dB-Hz in the glance) that the reference read below its
  own limit (30 dB-Hz over 8.5 s, 3.3..9 kHz). Leaks of strong neighbours
  read up to 39 dB-Hz, but with the carrier 25 kHz or more off, or with
  little deviation: hence 32 dB-Hz, 3.5..9 kHz and a carrier within 15 kHz.
- Live, both in turn three times within a minute (weak stations had faded
  since): old 53, 53, 53 channels, each time 48 of the 91; new 79, 73, 73,
  of them 75, 69, 69. Among the ones never listed before: a station 7 dB
  below its neighbour 100 kHz above, noise reading -40 dB with its RDS, and
  one 26 dB below its neighbour, -35 dB, with its PI. The four that only
  the old one had go away with the gain the new one takes there (99.8: from
  23 to 7 dB over the floor): products of the overdriven converter.
- Mixing products by the pilot's deviation: 99.8 and 101.6 read 11.6 and 13.4
  kHz (10..20 in single glances), with the pilot frequencies of both
  parents; the stations 4.9..8.6 kHz. By frequency and level alone the old
  rule had also marked four stations (91.1, 92.5, 105.2, 107.2: 4.9..6.4 kHz).
- `pilot_dbhz` against the receiver's noise reading, below 50 dB-Hz: noise =
  16 - dB-Hz, within 6 dB for nearly all; strong stations read better than
  that.
- With RDS, side by side: 70 s for 80 stations, 42 PIs and 37 names (the old
  one, one after another, minutes later: 108 s for 52, 39 PIs, 33 names).
  Stations that have not one good block after 2.5 s are given up; three
  worker threads at nice 10, a station streaming at the same time had no
  chunk drops, no samples lost by the scan (it says so in the log if there
  are).
- Two stations 100 kHz apart and about equally strong: neither gets the 150
  kHz band (the one momentarily stronger would win both), each the band
  moved away from the other.
- A glance is 171 ms of samples of which the pilot spectrum uses 128
  (7.8 Hz bins); all looks for the band together take 11 s of one Pi 3
  core.

## Open items

1. CPU on the Pi: see above; NEON intrinsics for `dot()` in channel.c and
   the stereo FIR are the next step if a third station is ever wanted.
2. Blend: gone (2027-01-02), see "L-R by frequency and moment". What is left of it, the quality from -45 to -33 dB,
   was set by car-radio practice, converted with the calibration measured on real stations
   (stereo S/N = -N - 3.6, CNR in 200 kHz = -N - 19): Si47xx defaults
   full stereo above 27 dB SNR -> -46, mono below 14 dB -> -33; Silicon
   Labs' blend patent, -40 dB of noise at the last full-stereo level ->
   -43.6. -45 lies between the two (Silicon Labs does not say in what
   bandwidth its SNR is measured; a narrower one moves that point 2..3 dB
   towards -44).
3. Auto IF bandwidth: done (spectrum.c, channel_auto_if, auto_if_update in
   station.c); the thresholds come from recordings of real stations for a
   neighbour 100 or 200 kHz away and from the synthetic two-station tests for
   the rest (off the raster), see the README. The neighbours come from the wide view (wide_update, every
   chain, once a second just before the decision), the IF spectrum's own
   reading only off the raster and as the fallback within the hysteresis.
   A wide-view window (+-48 kHz around a raster point) only counts as a
   station there when its power-weighted centre is within 20 kHz of the
   point. Weak signals: 150 kHz from a noise reading of -44 dB (3 dB and
   5 s hysteresis; on the recordings 150 read 0.2 dB better than 250 at -41
   and than 200 at -34, well inside it), 110 kHz near the threshold.
   On the Pi: 100.8 MHz with a station 21 dB stronger 200 kHz away plays at
   200 kHz without the crackle it had at 250 (150 kHz since 2026-12-27).
4. Latency: defaults are 8 USB transfers in flight (only ~2 are latency),
   10.7 ms chunks, FLAC block 2048. `latency_ms_estimate` in the status
   reports queue depth * 10.67 + block + USB + 10.67 (side.c). Clients buffer far more.
5. Recording is a server-ended download (`?rec=<id>` adds
   Content-Disposition, `/api/record/stop` or `minutes=` detaches the client
   from the station and closes after the queue has drained), because the
   browser file APIs are not available on plain http in the LAN. The saved
   stream has no total length in STREAMINFO; rewriting the header would need
   a seekable sink, i.e. storage on the server.
6. The HTTP server speaks HTTP/1.0 with `Connection: close`; enough for all
   tested players. No TLS, no auth - keep it on the LAN.
7. AF following has only run on synthetic recordings. On the Pi with two
   sticks, to check: the retune settling (6 chunks; is the first real chunk
   clean? `-v` logs every measurement, a first reading that is much worse
   than the next ones would say no), the measured figures of the current
   frequency on both sticks (should agree within ~1 dB if the sticks are
   alike), the alignment against real transmitters (log: offset and
   correlation; real networks differ by up to a few hundred ms), the switch
   itself by ear and with af_check-like analysis of a recording, CPU with two
   chains (~65 % of a core expected), and that a DAB program can open the
   spare stick between checks.
8. AF thresholds (3 dB, -33 dB poor, 2 s windows) are first guesses on
   synthetic signals. Regional variants (PI differing in the second nibble)
   are followed by default ("REG off" on car radios), not with `--af-reg`;
   a station sharing another's reception ends when that one moves to a
   variant, as its PI is another then. Method-B AF lists are read as
   one list (the PI check sorts out the rest). The DC estimate of a probe
   that takes over starts from zero, as at any station start; it could be
   learnt while the probe measures offset-tuned.
