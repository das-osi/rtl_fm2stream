# rtl_fm2stream

FM broadcast receiver for RTL-SDR sticks that streams stations as FLAC over
HTTP, built to behave like a real tuner: software AGC, a selectable IF filter,
noise-controlled stereo blend, an RDS decoder with the station name and
RadioText delivered as ICY stream titles, AF following (the station moves,
seamlessly, to whichever of its alternative frequencies is received best),
and low latency.

Several sticks are supported, and they are shared with other programs: a
stick is opened only when a station needs it and closed again a few seconds
after its last listener leaves. The first listener of a station takes a free
stick; further listeners of the same station share it, and a different
station tries the next stick that is neither used here nor by another
program. A receiver whose station has no listeners left is kept warm for a
few seconds but handed over at once to a request for another station, so
changing stations in a player works on a single stick. When every stick is
taken, a request waits up to 2 s for one to come free (players such as
Poweramp open the new station a moment before they close the old one, whose
stick is then handed over) and is refused with HTTP 503 after that.

Sticks are told apart by their serial number. Several with the same one
(many come with 00000001) work too, each as a stick of its own, but `-d`
with that serial means all of them, and a stuck one is not reset over USB
(see below). `rtl_eeprom -s` gives a stick a serial of its own.

Works with MPD, VLC, Poweramp and anything else that plays FLAC over HTTP.

## Build

Debian / Raspberry Pi OS:

```
sudo apt install build-essential cmake pkg-config libflac-dev librtlsdr-dev
git clone https://github.com/das-osi/rtl_fm2stream
cd rtl_fm2stream
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
sudo cmake --install build          # installs /usr/local/bin/rtl_fm2stream
```

`-DWITH_RTLSDR=OFF` builds without librtlsdr (replay of recordings only).

## Run

```
rtl_fm2stream                       # any stick that is free, port 2346
rtl_fm2stream -d 1                  # only stick 1 (index or serial, comma separated)
rtl_fm2stream --max-sticks 1        # never more than one stick at a time
```

Then play `http://host:2346/stream/100.4.flac` (frequency in MHz, 1 kHz
resolution) in any player:

```
mpc add http://host:2346/stream/100.4.flac && mpc play
vlc http://host:2346/stream/100.4.flac
```

Players that send `Icy-MetaData: 1` (MPD, VLC, Poweramp, foobar2000, ...)
get the RDS programme service name and RadioText as the stream title,
`"PS - RadioText"`, updated whenever it changes.

A receiver is released a few seconds after its last listener leaves
(`--idle`), or immediately when another station is requested.

### Options

```
  -p, --port N          HTTP port (default 2346)
  -b, --bind ADDR       bind address (default 0.0.0.0)
  -g, --gain DB         fixed tuner gain in dB instead of the software AGC
      --max-gain DB     highest gain the AGC may use (default 40.2)
      --if-bw KHZ       IF bandwidth: auto (default), 40, 60, 80, 110, 150, 200 or 250
      --flac-level N    FLAC compression level 0..8 (default 1)
      --flac-block N    FLAC block size in samples, 16..4608 (default 2048 = 43 ms)
      --smart-stereo 0|1|2  stereo by frequency and moment: 0 off (the plain blend), 1 on
                        (default), 2 more stereo and a little more noise
      --no-blend        full stereo regardless of signal quality
      --mono            mono for every station
      --flat-blend      blend all of L-R to mono equally instead of the highs first
      --blend-start DB  noise reading up to which stereo stays full (default -45, about 41 dB
                        signal-to-noise); the rest of the blend moves with it
      --offset-tune     tune the stick 384 kHz above the station instead of onto it (tuners with a DC spike)
      --tuner-bw KHZ    experimental: analog IF filter of the tuner (R820T: 350, 450, 550, 700, ...)
      --deemphasis US   de-emphasis time constant: 50 (Europe, default) or 75 (Americas, Korea)
      --idle S          release a receiver after S seconds without listeners (default 5)
      --no-cancel       do not take out a stronger neighbour 100 kHz away
      --no-af           do not follow the RDS alternative frequencies
      --af-interval S   check the AFs on a spare stick every S seconds while reception is
                        poor (default 30); fair: twice, good: four times as far apart
      --af-poor DB      noise reading above which reception counts as poor (default -33)
  -d, --device LIST     RTL-SDR sticks to use, by index or serial, comma separated (default: all)
      --max-sticks N    use at most N RTL-SDR sticks
      --file PATH       replay an rtl_sdr recording (1.536 MS/s u8 IQ) instead of a stick;
                        may be given several times, one virtual receiver each;
                        PATH@MHZ: the recordings form a band that --max-sticks receivers tune in
      --dump-mpx FILE   debug: write the demodulated MPX (float32, 192 kHz) to FILE
  -v, --verbose         debug logging
```

Per-station overrides can be given in the stream URL when the station is
started (the first listener decides; later listeners share the receiver as it
is): `/stream/100.4.flac?if=150&blend=0&gain=28` with
`if=auto|40|60|80|110|150|200|250`, `smart=0|1|2` (see "Smart stereo" below), `blend=0|1`, `hiblend=0` (equal instead
of frequency-dependent blend), `blendstart=DB` (as `--blend-start`), `mono=1` (force mono, a DX listener's first
move), `gain=DB` (fixed gain, disables the AGC), `agc=0|1`, `centre=0`
(tune 384 kHz above the station), `tbw=KHZ` (tuner filter, experimental),
`cancel=0` (leave a stronger neighbour in, see "Automatic IF bandwidth") and
`af=0` (no AF following: stay on this frequency).

### Status page, status JSON, band scan

`http://host:2346/` is a small radio and status page, for phones and wide
screens. At the top a player for this browser (Chrome and Firefox play FLAC):
the frequency (type it, or step by 0.1 MHz), play, seek, record, and the
stream's address for other players. Below it the stations of the last band
scan, to tap and play, with a filter, sorted by frequency or by signal; the
bars go by the noise reading when the scan identified the stations (four of
five: good enough for full stereo), else by the level over the floor (for a
station found by its pilot only, by that); a dimmed one is hardly receivable.
Then a card for each running station with its noise, stereo blend, IF, gain, spectrum,
RDS and AF following, and the last scan's readings as a table. On a phone a
small player stays at the bottom while the page is scrolled, and the lock
screen's previous and next buttons seek. The page polls `/api/status` once a
second.

A stereo station's card has a switch for smart stereo (plain blend, smart, smart with more
stereo) that works at once, for everybody who listens to the station. It is
`/api/stereo?f=103.6&smart=0|1|2` (or `?id=`), lasts until the station stops, and starts as
`--smart-stereo` or `?smart=` says.

In a station's card, "Signal over time" folds out a graph of its
signal over the last hour (or 15 or 5 minutes), one reading a second (the
page remembers whether it was open, and fetches nothing while it is folded): its level as it reaches the stick
(the power within +-48 kHz with the tuner gain taken out, so the AGC's steps
do not show; dB against an arbitrary zero that stays the same on one stick,
so a fade, a day with better propagation or another amplifier setting shows
as it is), on request its strongest neighbour in the samples on the same scale, and
the noise reading (`blend_noise_db`; dashed: the AF following's "poor" line).
Pointing at the graph gives the readings of that moment (with pilot, gain
and the neighbour's frequency); ticks along the top mark gain changes, dashed
upright lines a change of frequency. The server keeps the hour per station
(about 70 KB each, nothing measurable in CPU): `GET
/api/history?f=100.8` (or `?id=`, the station's `id` in the status: two
stations can have one frequency, one of them with `af=0`) returns it as columns in tenths of dB (`t` seconds
since the station started, `level`, `nb_level`, `noise`, `pilot`, `gain`,
`mhz100` in 10 kHz, `nb_k` the neighbour in 100 kHz steps; `null` where there
was no reading: retuning, the audio paused for an AF search, or the first
3 s after a gain change), `&after=N` only the readings after the first N
(the status has `history_n`, the count so far), which is how the page fetches
just what is new each second. It starts when the station starts; a station
sharing another's receiver shows that one's graph.

The page's seek buttons (◀◀ and ▶▶) go to the next
station down or up, like a car radio: a free stick measures from the current
frequency onwards, only as far as the next channel that stands out by its
level (the band scan's first rule), wrapping at the band edges, while the station keeps playing;
that takes well under a second (`/api/seek?from=MHZ&dir=1|-1`). With no free
stick the page stops its playback, the station's own stick seeks (a seek may
take the stick of a station without listeners, like a new station may) and the
page plays what it found, or the old station again; only when even that stick
is wanted elsewhere (another listener, a recording) does it step through the
last band scan's stations. The last scan's
result is kept by the server (`/api/scan/last`), so it is there again after a
reload or on another device. A running scan shows its progress
(captures while it measures the band, then the stations done with the time
left when it identifies them), also on every other device that has the page
open: the status has it as `"scan": { "running", "phase", "done", "total",
"mhz", "elapsed_s", ... }`. While anything is being recorded a red light
blinks next to the title (and in the tab title).

Recording is a download: the record button starts a second stream of the
station that the browser saves into its downloads, so the file lands on the
disk of the device the page is open on and nothing is written on the server.
"Stop & save" (or the length chosen next to the button) makes the server end the
stream at a frame boundary, which completes the file. Running recordings are
listed on the page of every device, so one can be stopped after a reload or
from somewhere else. Recording a station that is playing needs no second
receiver. The file is the FLAC stream as sent (about 5-8 MB per minute) and
plays anywhere; like any saved stream it has no length in its header, which
`flac -d rec.flac -o rec.wav && flac rec.wav` adds if a player wants it.

The same works without the page:
`/stream/100.4.flac?rec=<id>` is sent with `Content-Disposition: attachment`
(`name=<file name>` names the file, default `<MHz>MHz_<date>_<time>.flac`),
`GET /api/record/stop?id=<id>` ends it, and `minutes=N` ends any stream by
itself after N minutes:

    curl -OJ 'http://host:2346/stream/100.4.flac?rec=night&minutes=60'

After a scan the page offers the result as playlists: all stations in one
`.m3u8`, or one per station (in the table of readings), each entry `#EXTINF:0,<RDS name>` (or `FM <MHz> MHz`
when the scan did not identify the stations) and the stream URL on the address
the page was opened with.

An overdriven antenna amplifier (or tuner) makes stations of its own: two
strong ones at f1 and f2 give third-order mixing products at 2 f1 - f2 and
2 f2 - f1, which a scan finds like any station. With an 18 dB amplifier in
line, 99.8 (2 x 100.4 - 101.0), 101.6 and 100.0 came in 19..30 dB over the
floor; with less gain in front of the stick they were gone. The scan turns
the tuner's gain down where the converter clips, which avoids those made in
the stick, and marks a channel as a probable mixing product (`"mixing_of":
[f1, f2]`, and `"mixing_products"`, their count) when it sits at 2 f1 - f2 of
two stations at most 1 MHz apart, f1 at least 35 dB over the floor, the
channel at least 10 dB weaker than f1 and not more than 3 dB stronger than
f2, and its stereo pilot does not say otherwise: a product swings twice as
far as f1, so its pilot reads 10 to 20 kHz of deviation where a station's
reads 7.5 at most. (Without a pilot to go by, the pair's other product, 2 f2
- f1, must be there where it should stand out clearly.) With `rds=1` a
channel that has a programme of its own (a PI neither of the two has) is not
marked either, and the marked ones are left out of the page's playlist of all
stations; the quick scan takes roughly one product in four for a station, when
the two pilots in it happen to cancel. The page shows the mark in the list
and the table. If a scan finds them, turn the amplifier down: they cost
reception on the real stations around them too.

`GET /api/scan` scans the band on a free receiver, about 8 s for 87.5-108
MHz on a Pi 3: 1.5 MHz captures every 1.1 MHz, the power of each 100 kHz
channel, and on every channel with something on it a look for a stereo pilot.
A station is a channel that stands out by its level (8 dB over the floor and
above both neighbours; `"clear": true`), or one with a pilot of its own
(`"clear": false`): the weak ones, and those 100 kHz beside a stronger
station, which show no peak in the band's spectrum but can come in well once
the IF is moved away from the neighbour. For the latter `above_floor_db` is
mostly the neighbour's; `pilot_dbhz`, the pilot over the noise density beside
it, tells how a station comes in: well above 50, and down at 32 there is
next to nothing left to listen to (40 is a noise reading of about -25 dB).
Weak mono stations are not found this way.

`?rds=1` then receives all stations of a capture side by side, for up to 6 s
or until each has its RDS, and adds pilot, noise, stereo, the IF it would
get, the strongest neighbour within 200 kHz and the RDS (70 s for a band of
80 stations on a Pi 3, with up to three threads at low priority). Channels
that turn out to be neither a pilot, a programme nor a quiet carrier are
dropped. `?from=&to=` limit the range, `?gain=` sets the tuner gain for the
level measurement (it is turned down where the converter clips; the levels
are given as if it had not been). 503 when no receiver is free. Levels are
dB relative to a full-scale tone per 1.5 kHz bin, i.e. only comparable with
each other.

`GET /api/status` returns JSON with the receivers (the sticks present at the
last look for a free one, and those in use), the running stations and
their listeners:

```json
{
  "name": "rtl_fm2stream", "port": 2346,
  "devices": [ { "name": "rtlsdr:0:00000001", "in_use": true }, { "name": "rtlsdr:1:00000002", "in_use": false } ],
  "stations": [ {
    "frequency": 100400000, "device": "rtlsdr:0:00000001", "listeners": 1, "uptime_s": 7.0,
    "gain_db": 28.0, "agc": true, "if_bandwidth_khz": 250, "if_below_khz": 125, "if_above_khz": 125, "if_auto": true, "neighbour_khz": 200, "neighbour_db": -18.3,
    "pilot_db": 37.4, "noise_db": -56.3, "stereo_percent": 100.0,
    "home_frequency": 100400000,
    "dsp_cpu_percent": 3.2, "chunk_queue": 0, "chunk_drops": 0,
    "latency_ms_estimate": 74.7, "flac_kbps": 897.8,
    "rds": { "synced": true, "pi": "D123", "ps": "EXAMPLE",
             "radiotext": "Example RadioText", "pty": 10, "pty_name": "Pop music",
             "tp": 1, "ta": 0, "blocks_ok": 287, "blocks_bad": 13,
             "ecc": "E0", "country": "DE", "ptyn": "", "af_mhz": [100.4, 98.1, 103.3],
             "clock": "2026-12-01T13:05+01:00", "clock_age_s": 12.4,
             "groups": { "0A": 163, "1A": 11, "2A": 123, "4A": 1 } },
    "af": { "enabled": true, "state": "waiting", "pi": "D123", "probe": "", "next_check_s": 12.0, "switches": 0,
            "frequencies": [ { "mhz": 100.4, "current": true, "noise_db": -47.9, "pi": "D123", "age_s": 18.0, "by": "spare receiver" },
                             { "mhz": 98.1, "noise_db": -41.2, "pi": "D123", "age_s": 16.0, "by": "spare receiver" } ] },
    "clients": [ { "peer": "192.168.0.10:45854", "icy": true, "queued_bytes": 0,
                   "sent_bytes": 786258, "connected_s": 7.0 } ]
  } ]
}
```

A client that is a recording also has `"rec": "<id>"`, and `"ends_in_s"` when
it ends by itself.

`pilot_db` is the 19 kHz pilot above the noise. `noise_db` is the receiver
noise the blend works with: the lower of two probes, the empty band at
62 kHz (`noise_62k_db`) and the guard band between the pilot and the stereo
sidebands at 21.2 kHz (`noise_21k_db`, 14.5 dB lower for the same noise),
taken as the minimum over the last 3 s. Splatter from a neighbour 100 kHz
away reaches 62 kHz with every loud passage but not 21 kHz, multipath
products the other way round, so the clean probe wins and the blend does not
pump with somebody's programme. What such a neighbour does to the stereo
part of the sound is counted by its level instead (automatic IF only): it is
worth a noise reading of its level less 37 dB (39 through 110 kHz), so one at
-6 dB counts like noise at -43 dB. `blend_noise_db` is the noise and that
together, which the blend goes by; the page says "held back by a neighbour"
when that is what takes some of the stereo away. In mono the same figure fits
what the neighbour does to the sound as a whole (mostly within 3 dB, three
stations, neighbours from 0 to +10 dB), so it is also the noise that the page
shows, the graph records and AF following compares.

A noise reading N stands for an unweighted signal-to-noise ratio of about
-N - 3.6 dB in full stereo (each channel, 20 Hz..15 kHz, 50 us, against a
75 kHz deviation sine); mono is 20 dB better. Full stereo is kept down to
-45 dB (41 dB), about where car-radio tuners start to blend; then the plain blend
(`--smart-stereo 0`) holds the audio noise at that level by giving up stereo in two steps
(`stereo_high_percent`, `stereo_low_percent`; `stereo_percent` is the
position along the whole range; `blend_start_db` the start in use). Measured with pilot-only synthetic signals:

| noise reading | L-R above 2 kHz | L-R below 2 kHz | S/N full stereo | S/N with the blend |
|--------------:|----------------:|----------------:|----------------:|-------------------:|
| -51.7 dB      | 100 %           | 100 %           | 48.1 dB         | 48.1 dB            |
| -47.7 dB      | 100 %           | 100 %           | 44.0 dB         | 44.0 dB            |
| -44.6 dB      | 91 %            | 100 %           | 40.5 dB         | 41.2 dB            |
| -41.6 dB      | 33 %            | 100 %           | 37.5 dB         | 41.4 dB            |
| -38.8 dB      | 0 %             | 82 %            | 34.5 dB         | 41.5 dB            |
| -35.7 dB      | 0 %             | 39 %            | 31.4 dB         | 44.5 dB            |
| above -33 dB  | mono            | mono            |                 | mono               |

The highs go first because they carry two thirds of the stereo noise and
little of the image. `--flat-blend` or `?hiblend=0` blends all of L-R
equally between -45 and -33 dB instead. `--blend-start` (or
`?blendstart=`) moves the whole curve. Until 2026-12-13 the blend started
at -51 (full stereo only at 47 dB), which an RTL-SDR seldom reaches even on
a strong local, because the 8-bit ADC shares its range with
the neighbours; `blend=0` keeps full stereo regardless. For comparison,
ITU-R figures are weighted quasi-peak (BS.468), which reads about 11 dB
worse than these unweighted numbers on FM stereo noise: BS.704 bases
stereo receiver sensitivity on 40 dB, BS.412's protection ratios aim at
about 50 dB, a planning goal that a crowded band rarely gives.

**Smart stereo** (the default) does better than turning L-R down as a whole. It looks at L-R in steps of
94 Hz, 187 times a second (`side.c`): what stands out of the noise stays in stereo, what does not
goes to mono. The noise is measured, not guessed: L-R is modulated on the sine of 38 kHz, so the
cosine carries no programme, only the same noise at the same moment, whatever makes it, the
receiver, a neighbour or echoes. The sum is not touched, so the mono part sounds as before. It
works up to a noise reading of -33 dB and fades to mono until -28; where the IF filter or a neighbour taken out
cuts the 38 kHz signal, the station is in mono as before. With `smart_stereo` above 0 in the status,
`stereo_low_percent` and `stereo_high_percent` are the share of the programme's L-R that is kept
below and above 2 kHz, `stereo_percent` their mean. Four recordings of a minute, as received, against the stations' web streams:

| station, noise reading | L-R kept: plain blend | smart (1) | more stereo (2) | L and R against the web stream |
|------------------------|------:|------:|------:|------------------------:|
| 100.8, -39.5 dB        | 40 %  | 84 %  | 90 %  | 2.7 / 3.9 / 3.9 dB      |
| 100.8, -40.2 dB        | 50 %  | 92 %  | 95 %  | 0.0 / 0.7 / 0.7 dB      |
| 103.6, -43.2 dB        | 74 %  | 94 %  | 97 %  | 7.7 / 8.4 / 8.4 dB      |
| 103.6, -44.3 dB        | 83 %  | 90 %  | 94 %  | 6.7 / 7.0 / 7.1 dB      |

(FM and web sound are processed differently, hence the low numbers; full stereo with all its noise
was no closer than 1.) In silence 1 leaves 1 dB more noise than mono at any reading, 2 leaves 6, the plain blend 12 at
-42 and 7 at -39. It costs about 7 % of a Pi 3 core and 10.7 ms of delay. `--no-blend` overrules it.

`multipath_percent` is the part of the IF envelope's ripple that moves in step
with the station's own modulation: an echo makes the envelope a function of
the instantaneous frequency, noise and neighbours do not (they show up in
`envelope_ripple_percent`, the total, instead). With synthetic echoes 5 %
still leaves 30 dB of separation, 20 % only 17 dB with -35 dB THD+N; noise
up to a 13 dB pilot-to-noise ratio and neighbours up to -4 dB at 100 kHz
read below 2 %. The blend goes towards mono between 12 and 30 %. It needs
modulation to see anything and a 150 kHz or wider IF (-1 otherwise: a
narrower filter's skirts do the same thing to the envelope). `if_level_db` is the
signal level after the IF filter relative to full scale. `neighbour_khz`/`neighbour_db`
is the strongest signal beyond +-75 kHz and its level relative to the wanted
station (below -10 dB it is just the station's own sidebands). `neighbours` lists the stations around this one as the whole 1.5 MHz
the stick delivers shows them (100 kHz raster, out to +-700 kHz, strongest
first, dB against this station), and `spectrum` is that view in 6 kHz bins
(dB against the station's peak), drawn on the status page under the IF with
the filter shaded. Unlike `neighbour_*`, which come from the +-192 kHz of the
IF spectrum, they show a neighbour 200 kHz away once and at its real level,
and the ones further out at all; the automatic IF goes by them (see below).
`taken_out_mhz` is there only while a stronger neighbour 100 kHz away is being
taken out, `tracking` is true while the filter follows the programme (both under
"Automatic IF bandwidth").

### AF following

Like a car radio with RDS, a station follows its alternative frequencies:
the RDS AF lists (method A, as received from the station, an AF counting once
it has come in twice) name the other transmitters of the programme, and the
station moves to one that is received clearly better. Like a car radio with
REG off, a regional variant of the programme counts too (same country and
programme number, both with a regional area code, e.g. MDR Sachsen's
D4C1 Dresden and D7C1 Bautzen: the regional windows then come from the
other region; outside them the audio is the same). `--af-reg` keeps a
station to its exact PI (REG on).

With a second stick that nobody uses at the moment, this happens in the
background and without a gap. From time to time the spare stick is opened,
measures the current frequency and up to six AFs for about two seconds each
(the stereo decoder's noise reading, and what a neighbour 100 kHz away is
worth on top of it, see `blend_noise_db` above; all on the same stick, so the numbers
compare) and is closed again. Each frequency gets a quick look first (0.15
s: the channel against the floor of the 1.5 MHz the stick sees); an empty
one, less than 6 dB over the floor, is done with at once instead of
waiting 2.5 s for a PI that cannot come. Then two steps: first the PI, with
the IF at 150 kHz or wider (narrower filters cut into RDS: on a weak AF it no
longer decodes at 80 kHz), or beside a neighbour 100 kHz away with one that
is moved away from it, 75 kHz on the free side and 30 or 20 on the other
(through 150 kHz RDS is gone from about +2 dB up; until 2026-12-27 such an AF
counted as "nothing there"), then the noise in the band the
station would get on that frequency (through 150 kHz such a neighbour would
make the AF read -32 dB where it plays at -45); an AF that gives no PI is not the programme,
and its noise is not read at all. How often depends on the reception: every 30 s
(`--af-interval`) while it is poor, every minute when it is fair (noise
reading -38 dB or lower), every 2 minutes when it is good (-45 dB or lower,
mostly stereo), always going by the reception as it is at the moment. A
check is brought forward when the reception drops: 6 dB worse than at the
last check for 5 s, or poor (above `--af-poor`) for 10 s. Tuning in
starts with a sweep: the first check 10 s after the start (or after the first
listener comes back to a station kept warm; 5 s with poor reception), then one every 5 s until every
AF the station has named has been measured once. An AF where
a check finds nothing usable (no PI: not receivable here; or another
programme's PI) is left alone for 10 minutes, then 20, 40, 80, at most 2
hours, so a station with a long list of AFs that cannot be received here
soon has nothing left to check, and the second stick stays closed. The
status shows these as `hold_s`, the page fades them. An AF that is 3 dB better is measured
once more against the current frequency; if it wins again, the spare stick
stays on it.

While the reception is poor (above `--af-poor`) a check goes a quicker way: a look at
up to twelve AFs first (0.25 s each: is there a station, and how strong), then the strongest
is measured first, for 1.2 s, and one that reads 8 dB better than the station does at the
moment is taken at once. The second measurement is then the time that lining up the audio
takes: if the AF is not still 6 dB better by then, the station stays, and the next five
minutes' checks go the thorough way. Without such an AF the current frequency is measured
last and everything goes on as above. So when another transmitter comes in well, a station
that hisses is left some 10 s after tuning in instead of 30.

Before it switches, the station listens to both (unless the AF reads 8 dB
better or more). The noise reading comes from beside the audio band and does
not know what a neighbour 100 kHz away does to the sound, nor the filter that
is moved away from it, nor multipath. So the two audio streams are lined up
and compared for six seconds: what they have in common is the programme, the
rest is each one's own noise and distortion, weighted as the ear hears it. An
AF that sounds 3 dB worse is left alone after all. And an AF that reads
only a little better, or up to 8 dB worse, is listened to as well (ten
seconds, while the current frequency reads worse than -50 dB): one that
sounds 4 dB cleaner is taken against the readings (full stereo against mono
counts as 2 dB). Less than that says nothing: the transmitters of one
programme have a limiter each, and what they send differs a little, too. The verdict stands for ten minutes, or until one of the readings has
moved by 4 dB; the status has it as `sound_db`, the page as ♪ with the dB.
It takes the spare stick some 15 seconds, 3 % of a Pi 3 core, and a common
programme: where the regions send their own, the comparison sees no difference
and the readings decide. With one stick there is nothing to compare.

For the switch the two streams are aligned by cross-correlation and
cross-faded over 85 ms, and the old stick is closed: the stations' roles have
swapped. Transmitters of one programme are not in step (tens of ms are
common), so the switch neither skips nor repeats anything: when the new
frequency's audio runs late, the stream pauses for that long (the players'
buffers cover it), when it runs early, that much more is sent at once (the
players then lag the air by that much more). Up to 0.75 s either way is
handled; beyond that, or in silence, it is not switched.

The spare stick is only held for the check itself (about 2 s per frequency,
the current one included) and given up at once when a station request or a band scan needs it, so
it stays usable for other programs most of the time (a DAB decoder that
opens it while it is free keeps it, and AF checks then wait). A longer
`--af-interval` leaves it free for longer.

With one stick only, checking an AF means retuning the stick that plays the
programme. That is done only when the reception has been poor (noise reading
above `--af-poor`, -33 dB, i.e. fully blended to mono with hiss) for 10 s:
the audio fades out, each AF is measured, the best one is kept (or the old
frequency, if nothing is 3 dB better) and the audio fades in again. An
empty AF costs about 0.2 s of the pause (the quick look), one with a
station about 1 s (up to 1.7 s when it has to narrow the IF for a
neighbour). The station's gain stays as it is during the search (a clipping
AF is stepped down, then it comes back), so the playing station does not
start over with a gain the AGC has to find again. After a search that found
nothing better, the next one waits twice as long: 2, 4, 8, 16, then every
30 minutes while the reception stays poor; a switch or a sudden drop starts
over at 2 minutes. Only AFs worth the pause are searched this way: an AF
that had nothing twice in a row (10 minutes apart, see the holds above) is
left to the background check on a spare stick.

When the frequency a station has moved to starts sending another
programme's PI (another transmitter coming in, a split), that programme is
not taken over: after 3 s the AFs are checked at once, the station's own
frequency included, the station moves to one that carries its programme,
and if none does it goes back to its own frequency (cross-faded without
lining up the audio, or retuned with one stick). Only on its own frequency
does a new PI (for 10 s) become the station's programme.

The stream keeps its URL: `/stream/100.4.flac` stays the station after it
has moved to 98.1, a new request for 98.1 joins it too, and the status shows
both (`frequency`, `home_frequency`). The RDS texts and the ICY title stay
as they were across the move. `?af=0` in the URL (or `--no-af`) keeps a
station on its frequency; with `af=0` a request for 98.1 also gets a station
of its own rather than the one that moved there.

The `af` object of a station in the status: `state` (`waiting`,
`measuring`, `confirming`, `aligning`, `comparing`, `cross-fading`; with one stick
`fading out`, `searching`, `settling`), the PI followed, the stick used
for the check (`probe`), `next_check_s`, `spare` (false when the last check
found every stick in use: the status page then says "no free stick for
checks" instead of counting down, and the check is tried again as soon as a
stick is given back), `candidates` (how many AFs a check would look at
now; 0 when none is known yet or all are on hold, and the page says which),
`reg` (`--af-reg` given), `foreign` (the frequency it moved to sends another
programme now), every known frequency of the programme with its last
measurement (`noise_db`, lower is better, with what a neighbour 100 kHz away
is worth, like the station's `blend_noise_db`; `pi`; `other`: another
programme's; `level_db`: the channel over the band's floor at the quick look;
`sound_db`: how much cleaner it sounded than the current frequency, and
`sound_age_s`; `by`: spare receiver or retune) and the `last_switch` (from, to, both noise
readings, how: `cross-fade`, `retune` or `cut` (back from another
programme, not lined up), and for a cross-fade `sound_db`, the audio offset and the
correlation found, for a retune the length of the pause, `gap_s`). The log has a line for every switch; `-v`
adds every measurement.

Two stations with AF following that turn out to carry the same programme
(the same PI, 3 s or more after both started; say `/stream/100.8.flac` in a
player and `/stream/93.8.flac` started on the page, which then moved to
100.8 as well) share one stick: the newer one aligns its audio with the
older one's output and cross-fades onto it as at an AF switch (or, when
the audio cannot be lined up within 10 s, cuts over in 50 ms), then gives
its own stick back. It keeps its URL, its listeners and its stream; AF
following is the older one's business from then on, for both. The older
one runs, and checks its AFs, as long as either has listeners; when its receiver fails, or it
carries another programme for 10 s, the sharing stations end with it (their
players reconnect and get a station of their own). Stations with `af=0`
never share. Status: `shared_from_mhz` and `sharing` (`switching` or `on`)
on the sharing station, which shows the older one's reception, and
`shared_to_mhz` on the older one; the page says "shares the … MHz
station's receiver" and "also feeds …". Tested with two recordings of one
programme, 250 ms apart (`tools/synth_af.py --delay-ms 250`, band mode):
"aligned: it ran 250 ms behind, correlation 1.00", and `tools/af_check.py`
finds the stream without a jump across the switch.

### Log

The service log (journal) reports, per station: start with IF bandwidth
and gain mode, AGC gain steps with the reason, IF bandwidth changes with the
neighbour that caused them, stereo/mono and blend changes (`full stereo`,
`stereo lows 41 % highs 0 %`, `blended to mono`, `pilot lost, mono`) with
the pilot and noise readings, RDS PI and name, every RadioText, listeners
joining and leaving, and every 30 s a summary line:

```
100.4 MHz: gain 29.7 dB, IF 250 kHz (auto), level -18 dBFS, multipath 5 %, pilot +29.3 dB, noise -48.0 dB, stereo lows 100 % highs 50 %, RDS 'EXAMPLE', 2 listeners, dsp 36 %, queue 0, drops 0, 974 kbit/s
```

`-v` adds the summary every 5 s, dynamic PS changes and request details.

### systemd

`contrib/rtl_fm2stream.service` runs it as a service:

```
sudo cp contrib/rtl_fm2stream.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now rtl_fm2stream
```

Edit `ExecStart` for the port, a fixed gain or `-d` to restrict the sticks.
The service runs as the `pi` user; change `User=` to suit, that user needs
access to the sticks (udev rules from librtlsdr, or group `plugdev`).

The unit uses systemd's watchdog: the server sends a heartbeat every few
seconds while its HTTP thread turns and every station's DSP thread gets
through the samples coming in. If the heartbeats stop for 20 s (a hang, say
in the USB driver), systemd kills the service and starts it again
(`Restart=on-failure`); a stop that hangs is cut short after 10 s. The log
then shows `Watchdog timeout`. Outside systemd nothing changes.

A stick can also get stuck on its own: it opens and starts, but no samples
come (seen on the Pi after hours of AF checks opening and closing it; the
`rtl_sdr` tool then got nothing either). Every start therefore waits for
the first samples (normally some 20 ms); after 1.5 s without, the stick is
reset over USB, as if it had been unplugged and plugged in again (the
`USBDEVFS_RESET` ioctl on its `/dev/bus/usb` node, found by its serial,
which the user that may open the stick may also do), opened and set up again
and started once more. If it stays silent, the request fails, and AF checks
leave that stick alone for 10 minutes (a station request still tries it).

## How it works

Each stick runs at 1.536 MS/s, tuned onto the station; the converter's DC
offset is removed. (`--offset-tune` tunes 384 kHz above instead, for tuners
with a strong DC spike such as the E4000. On two R820T2 sticks centre tuning
was equal on three stations and clearly better on a fourth: RDS block errors
down from a third to 5 %.) `--tuner-bw` sets the R820T's analog IF filter;
on the same sticks 350..700 kHz brought nothing on a station with strong
neighbours 400..550 kHz away and broke one with a neighbour at 133 kHz, so
it is left at the driver's default. The filter is centred on the tuned
frequency, so with `--tuner-bw` there is no tuning trial (see below): tuned
away, the station would land outside it.

The software AGC steps the tuner gain down when the 8-bit samples clip and
up after 2 s of headroom. A strong station can overload the tuner and the
converter before anything clips, though, so it also goes by the demodulated
noise (the mean of three seconds): a step up that makes it 1 dB worse is
taken back, and every two minutes one step down is tried and kept if the
noise gets 0.7 dB better (then the next step down is tried soon after, and
no step up for 10 minutes). The status page shows "held down: overload" or
"step up taken back" under the gain for half an hour after such a decision
(`agc_note` in the status).

Centre tuning puts +-768 kHz of the band into the samples, and a much
stronger station 400..600 kHz away then sets the gain: on the Pi 100.8 MHz
next to 100.4 MHz (29 dB stronger) ran at 15.7 dB. So when the strongest
station in view is at least 10 dB stronger, 370 kHz or more away, everything
else that would stay in the samples is 6 dB weaker than it, and the gain has
had to come down for clipping (on this frequency since it was tuned, or in the
AF check just before an AF switch to it, within 10 min), the stick is tuned
away from it for a trial:
by as much as puts the strong one 100 kHz beyond the edge of the samples
(768 + 100 kHz minus its distance: 468 kHz for a station 400 kHz away, 268
for one 600 kHz away; the stick's own filter is not a wall at the edge, 16
kHz beyond it was not enough), no more, since the farther, the more of the
other side comes in, and at most 520 kHz, where the stick's filter is still
flat for the station. Any offset works: +-384 kHz shift the channel by sign
flips, anything else by an oscillator (checked with shifted recordings: the
same THD+N and separation within 0.2 dB; on the Pi 3 the oscillator costs
0.5 % of a core). Then the
strong one is out of the samples, and the gain is searched
(the AGC would only climb with 6 dB of headroom, but the best gain is where
the overload begins): one step up every 5 s while nothing clips and the
noise does not get 1 dB worse than the best so far, then 8 s at the best
one. If its noise is 0.5 dB better than before the trial, it stays (and the
AGC takes over from there); otherwise it goes back on the station, once per
frequency. No AF search with the only stick during the trial. Tuned
off, the strong station still reaches the tuner and the converter: on 100.8
(numbers from 2 x 2 runs alternating) on the station 15.7 dB, noise -34.2 ..
-35.2 dB, 6..12 % stereo, 5..6 % RDS errors; tuned 384 kHz above at
20.7 dB -35.6 .. -36.2 dB, 15..18 %, 3..4 %; at 25.4 dB (where the AGC got
to by clipping alone) -33.0 .. -33.5 dB, 0..3 %, 24..30 %. Each retune
leaves a gap of some 60 ms in the audio. The status has it under `tuning`
(`offset_khz`, `tried_khz`, `auto`: `watching`, `trial`, `kept`, `back` or
`off`, the station left out, noise and gain before and after, `trial_s`);
the page says "trying 468 kHz above · 19.7 dB · 12 s", "tuned +468 kHz,
leaves out 100.4" or "468 kHz off was no better", with the numbers on hover. Not with `--offset-tune`, a fixed gain or replay files.

Per station one DSP thread:

```
u8 IQ 1.536 MS/s
  -> AGC (ADC histogram: clipping / headroom -> tuner gain steps)
  -> DC removal, 64-tap FIR, decimate by 4 -> 384 kHz complex
  -> IF filter, 64 taps: 40 / 60 / 80 / 110 / 150 / 200 / 250 kHz wide, chosen automatically
  -> phase-difference discriminator
  -> inverse-sinc equaliser + 48-tap FIR, decimate by 2 -> MPX 192 kHz
  -> RDS decoder (57 kHz, from the pilot phasor cubed)
  -> stereo decoder: pilot and 62 kHz noise resonators, 16.6 kHz FIR, decimate by 4,
     smart stereo or the plain blend, de-emphasis (50 us, or 75 us with --deemphasis 75) -> 48 kHz stereo
  -> FLAC encoder -> listeners (one HTTP thread, epoll, per-client queues)
```

The 384 kHz intermediate rate matters: at full deviation a stereo signal
occupies more than +-100 kHz, and demodulating at 192 kHz (as rtl_fm does)
truncates it to +-96 kHz, which limits stereo separation to about 40 dB and
adds distortion. The discriminator's sinc roll-off (-0.14 dB at 38 kHz) is
equalised; without that the separation is capped at 42 dB.

Measured with a synthetic 1 kHz left-only signal at 80 % modulation
(`tools/stereo_test.sh`, 8-bit IQ with a realistic noise floor):

| IF bandwidth | separation | H3     | THD+N (noise limited) |
|-------------:|-----------:|-------:|----------------------:|
| 250 kHz      | > 57 dB    | -80 dB | -55 dB                |
| 200 kHz      | > 60 dB    | -68 dB | -55 dB                |
| 150 kHz      | 38 dB      | -49 dB | -48 dB                |
| 110 kHz      | 22 dB      | -30 dB | -30 dB                |
| 80 kHz and below | mono   |        |                       |

Mono at 100 % modulation: -1.5 dBFS, H3 -92 dB (250 kHz) / -70 dB (150 kHz).
The narrow settings are for DX with neighbours at +-100/200 kHz; like a real
tuner they trade separation and distortion for selectivity. 80, 60 and
40 kHz cut the stereo subcarrier, so they play mono, and they distort loud
passages of the station itself (mono at 100 % modulation through 80 kHz:
THD+N -18 dB): only better than the alternative when a neighbour would
otherwise drown the station.

### Automatic IF bandwidth

By default (`--if-bw auto`) each station starts at 250 kHz and a 256-point
spectrum of the IF input (1.5 kHz bins, averaged every second, first look
after 0.15 s) decides: the widest filter that keeps the adjacent-channel
energy 12 dB below the wanted station is used, and a strong neighbour caps
it further; for one 100 kHz away the table below decides alone (measured, see
there; in `station.c`). The neighbours come from the wide view (the whole 1.5 MHz,
see `neighbours` above), where they show at their real place and level; the
IF spectrum only reaches +-192 kHz and shows a neighbour 200 kHz away as a
sideband at about 177 kHz, 4 dB low and depending on its programme, and an
unmodulated carrier 100 or 200 kHz away at about 150 kHz. Its own reading is
still used for what is off the 100 kHz raster, and on a side where the wide
view sees no station 100 or 200 kHz away.

| neighbour's distance          | its level against the station | IF      |
|------------------------------:|-------------------------------|--------:|
| 100 kHz                       | -15 dB or more                | 150 kHz |
| 100 kHz                       | -6 dB or more                 | 110 kHz |
| 100 kHz                       | -3.5 dB or more               | 75 / 40, moved away from it |
| 100 kHz                       | +5 dB or more                 | taken out, then 110 kHz |
| 100 kHz                       | +16 dB or more                | taken out, then 75 / 40 |
| 100 kHz                       | +25 dB or more                | taken out, then 75 / 30 |
| 100 kHz, not taken out        | +4.5 dB or more               | 75 / 30, moved away from it |
| 100 kHz, not taken out        | +13.5 dB or more              | 75 / 20, moved away from it |
| 126..165 kHz (off the raster) | +5 dB or more                 | 110 kHz |
| 126..165 kHz (off the raster) | +15 dB or more                | 75 / 30, moved away from it |
| 200 kHz                       | -3 dB or more                 | 200 kHz |
| 200 kHz                       | +12 dB or more                | 150 kHz |
| 200 kHz                       | +28 dB or more                | 110 kHz |
| 300 kHz and more              | any                           | -       |

Measured with recordings of real stations: 90.1 with 101.0 moved 200 kHz
beside it, and 100.4 with 90.1; noise 35 dB down, the station alone as the
reference. Programme over noise and distortion, ITU-R 468 weighted, dB, mono
sum and (in brackets) left and right in full stereo:

| neighbour 200 kHz away | 250 kHz | 200 kHz | 150 kHz | 110 kHz |
|-------:|------------------|----------------------|----------------------|----------------------|
| +8 dB  | 35, 23 (25, 18)  | **48, 44 (28, 24)**  | 48, 44 (28, 24)      | 48, 44 (27, 24)      |
| +12 dB | 20, 15 (17, 12)  | 48, 43 (28, 23)      | **48, 43 (28, 23)**  | 47, 43 (27, 23)      |
| +16 dB | 12, 8 (10, 7)    | 46, 42 (26, 21)      | **47, 42 (26, 22)**  | 46, 42 (26, 22)      |
| +20 dB | 6, 3 (4, 2)      | 26, 40 (20, 18)      | **44, 40 (24, 19)**  | 44, 40 (24, 20)      |
| +26 dB | -2, -2 (-3, -3)  | 11, 27 (9, 12)       | **40, 35 (19, 14)**  | 40, 35 (20, 15)      |
| +30 dB | -7, -7 (-8, -10) | 6, 5 (5, 0)          | 36, 31 (15, 10)      | **36, 31 (16, 12)**  |
| +35 dB |                  |                      | 12, 9 (8, 3)         | **31, 27 (11, 7)**   |

(Bold: the automatic choice. Until 2026-12-27 it went by test tones and kept
200 kHz up to +22 dB.) How strong a neighbour 200 kHz stands depends on how
loud that neighbour is: 101.0 breaks through from +17 dB, 90.1 from +24.

Neighbours 300 and 400 kHz away get through no IF filter: 30 dB stronger
they cost the station some 12 dB of THD+N (-43 dB) at every width from
110 kHz up, 40 dB stronger 16 dB. What is lost there is the 8-bit
converter's dynamic range, not selectivity.

A neighbour 100 kHz away is the hard case: what is wide enough for the
station lets the neighbour in, and what keeps it out cuts into the station's
own modulation, which distorts. When it is on one side only (the other side
free, or held to 150 kHz by a station 200 kHz away), the passband is moved
away from it: narrow on its side, wider on the other, in mono, as the stereo
subcarrier does not survive a side of 40 kHz or less. The filter is the same,
the signal is turned by half the difference before it and back after it.
Neighbours on both sides get a narrow filter on both.

From +5 dB on such a neighbour is taken out of the signal instead (`cancel.c`; with the
automatic bandwidth only).
An FM transmitter sends a constant level, so its signal is known once its phase
is: a band-pass around the neighbour and a limiter give the phase, a short
adaptive filter turns that into what the aerial delivers (echoes included), and
the difference is subtracted; three times over, each time with the station as
found so far removed first. What is left needs far less of a filter. It plays in
mono. This needs a neighbour on one side only: one on the other side that is at
most 6 dB weaker, and the bands above stay as they were. Recordings of real
stations again, programme over noise and distortion in dB, before (moved bands)
and with it, with little noise (30 dB down) and near the reception limit (7 dB):

| neighbour | quiet neighbour, 30 dB | loud neighbour, 30 dB | quiet neighbour, 7 dB | loud neighbour, 7 dB |
|----------:|-----------------------:|----------------------:|----------------------:|---------------------:|
| +6 dB     | 26 -> **31**           | 24 -> **31**          | 15 -> **18**          | 15 -> **17**         |
| +10 dB    | 25 -> **31**           | 21 -> **30**          | 15 -> **18**          | 14 -> **17**         |
| +15 dB    | 18 -> **31**           | 17 -> **24**          | 9 -> **18**           | 8 -> **15**          |
| +21 dB    | 18 -> **27**           | 14 -> **18**          | 9 -> **17**           | 8 -> **12**          |
| +28 dB    | 16 -> **21**           | -                     | 8 -> **13**           | -                    |

(101.0 beside 100.4, a quiet talk and music station, and beside 90.1, a loud pop
station; 90.1 beside 100.4 comes out like the first.) On the air 93.8, 25 dB below
93.9, lost 6 to 11 % of its RDS blocks with it and 15 to 29 % without, and 106.6, some
20 dB below 106.7 and close to the noise, came 4 to 6 dB closer to its own web stream
(with the filter below). It takes 25 to 30 % of a core on a Pi 3. `--no-cancel` or `?cancel=0` turns it off; the status has
`taken_out_mhz` and the page says so under the IF width.

How narrow and how wide was measured with recordings of real stations: one
of the strong ones here, another one at a known level 100 kHz beside it and
noise added, the station alone as the reference. Programme over noise and
distortion, mono sum, ITU-R 468 weighted, in dB for a loud pop station (101.0),
a talk station (93.9) and a second pop station (90.1):

| neighbour | 150 kHz        | 110 kHz        | 75 / 40        | 75 / 30        | 75 / 20        |
|----------:|----------------|----------------|----------------|----------------|----------------|
| -10 dB    | **41, 38, 40** | 41, 39, 40     | 33, 28, 40     | 25, 25, 24     | 18, 19, 18     |
| -6 dB     | 41, 38, 39     | **41, 38, 40** | 32, 38, 39     | 25, 24, 24     | 18, 18, 17     |
| -4 dB     | 40, 24, 39     | **40, 38, 39** | 33, 33, 39     | 25, 24, 24     | 18, 18, 18     |
| -2 dB     | 19, 11, 18     | 24, 33, 32     | **36, 33, 39** | 26, 24, 24     | 18, 18, 18     |
| 0 dB      | 7, 3, 5        | 18, 26, 24     | **31, 32, 33** | 25, 24, 24     | 19, 17, 17     |
| +2 dB     | 2, -2, -1      | 15, 17, 16     | **26, 29, 31** | 25, 26, 24     | 19, 17, 17     |
| +4 dB     | -1, -5, -5     | 11, 13, 12     | **21, 28, 26** | 24, 26, 24     | 18, 18, 17     |
| +6 dB     | -3, -7, -7     | 9, 9, 9        | 19, 24, 22     | **24, 24, 23** | 18, 18, 17     |
| +10 dB    | -5, -11, -10   | 5, 2, 3        | 14, 16, 14     | **20, 23, 21** | 18, 17, 17     |
| +14 dB    | -7, -15, -13   | 2, -3, -2      | 10, 9, 9       | 17, 18, 15     | **17, 17, 16** |
| +20 dB    | -14, -18, -16  | -2, -9, -8     | 6, 1, 1        | 12, 8, 8       | **15, 14, 13** |

(Bold: the automatic choice, from +5 dB on when the neighbour is not taken out; noise
26 dB down.) 75 kHz on the free side is no
compromise: 100 gives the talk station 9 dB less, 55 sounds the same and costs
RDS (at +9 dB 77 of 100 blocks against 91). Until 2026-12-27 the choice went by the
distortion of test tones, which put the band at 100 / 30 from -14 dB and at
100 / 20 from -3 dB on, and by the spectrum alone at 110 kHz from about
-12 dB: 17 dB for the talk station with a neighbour at -6 dB, 9 dB from -3 dB
up. A programme's loud passages reach far further out than a test tone's, and
a lopsided band distorts them more the more lopsided it is.
A weak station (the 110 kHz rule below, or one whose filter follows the
programme) gets 55 kHz at most on the free side.
For a neighbour 200 kHz away the filter stays symmetric, which keeps the stereo.
The status has `if_below_khz` and `if_above_khz`, the page shows the band
under the IF width and shades it in the spectrum.

A weak station gets 150 kHz once its noise reading is worse than -44 dB
for five seconds (back to the other rules when it is 3 dB better for five):
where the stereo blend begins, 150 kHz's separation (38 dB) and distortion
(-48 dB) are below the noise, and it keeps the noise of the wider filters out
of the discriminator. A real recording of a station with no neighbours at
-32 dB (PR1, 99.0 MHz) had 81 clicks a second over 100 kHz of deviation at
250 kHz, 2.9 at 200 and 0.4 at 150, RDS lost 91, 28 and 24 blocks in 18 s,
and the reading was 1.6 dB better at 150. Close to the FM threshold (62 kHz
noise probe above -27 dB for five seconds) it goes on to 110 kHz.
Closest to the threshold (noise reading above -28 dB) the filter also follows the
programme (`track.c`): the signal is turned back by its own modulation up to some
8 kHz, passes +-40 kHz there and is turned forth again, where a filter that stands
still must let +-75 kHz of noise through for the same peaks. Fewer clicks, that is
programme over noise in dB for three real stations with noise added (101.0, 100.4,
90.1):

| carrier over noise (200 kHz) | 110 kHz       | following the programme |
|-----------------------------:|---------------|-------------------------|
| 3 dB                         | 7, 2, 5       | **12, 8, 10**           |
| 5 dB                         | 15, 10, 13    | **18, 15, 17**          |
| 8 dB                         | 23, 19, 21    | 23, 19, 21              |

It works on the mono sum only, stereo is long gone there; RDS and the noise probes
go on with the unfiltered signal. The status has `tracking`. About 8 % of a Pi 3's core.
Narrowing happens at once, widening after five clean seconds with
6 dB of hysteresis (ten seconds and 1.5 dB for a neighbour 100 kHz away, where
too narrow costs as much as too wide; none in the first 13 s); the filters are
cross-faded so the switch is silent. At 80 kHz and below the stereo subcarrier's sidebands are cut, so those
settings play mono (like a real tuner's narrow mode). RDS at 57 kHz suffers
too, how much depends on the signal: on the synthetic test signal (blocks
decoded in 10 s) a strong station decodes perfectly at 110 and 80 kHz and
not at 60, a weak one (noise -33 dB) about half as well at 110 kHz as at
250 and not at 80; a real station at 60 kHz still delivered its PI and AF
list. The choice and the neighbour are logged and shown in the status.

With a speech-like neighbour 20 dB stronger (`tools/synth_mpx.py --neighbour
100 20`): 250 kHz locks onto the neighbour, 60 kHz gives the wanted station
with THD+N -11 dB; at 150 kHz spacing -37 dB (60 kHz) against -9 dB
(150 kHz); at 200 kHz spacing the 150 kHz filter keeps 30 dB of separation.
Anything within 125 kHz that is 20 dB stronger remains rough: its modulation
peaks sweep through the channel, and no IF filter can remove that.

Latency: 10.7 ms USB transfers, 10.7 ms DSP chunks, 10.7 ms smart stereo (also when it is
off, so that it can be switched without a jump), 43 ms FLAC blocks,
about 80 ms in total before the player's own buffer. The DSP takes about 3 %
of an x86 core per station.

### RDS

Groups 0A/0B (programme service name, TP/TA, PTY, alternative frequencies),
2A/2B (RadioText), 1A (extended country code, from which the country is
derived), 4A (clock time, shown as the station's local time with its UTC
offset and the age of the last reading) and 10A (programme type name) are
decoded; the RDS character set is converted to UTF-8. The status also counts
the group types received, which tells what a station transmits. A name is
taken only from the four PS segments received in order, so a dynamic PS does
not produce mixed names, and the RadioText is kept until the next complete
one arrives, so titles do not flicker between RadioText rotations.

A block that fails its check is repaired with soft decisions: of the
symbols the matched filter was least sure of, every combination of up to six
is tried flipped and the least costly one that passes is taken (a hard-
decision table of single bits and bursts of two did this before). Near the
point where RDS gives up, about -33 dB noise reading, that decodes 40 to 100
% more blocks with half as many wrong ones (`tools/rdsbench.c`, blocks right
/ wrong: -33.5 dB 1109 / 33 before, 1556 / 14 now; -33.1 dB 562 / 39, 943 /
17; -31.9 dB 183 / 20, 371 / 17); strong signals decode as before. That is
where AF candidates are judged: a PI read sooner, and wrong ones less often.
A repaired block A only sets the PI when the group before had the same one.
On air, 20 s recordings here: 100.8 MHz 236 blocks before, 388 now, and the
old decoder ended on a false PI (FF24 for 3F44); 101.4 MHz 21 and 35.

### Testing without a stick

`--file` replays an `rtl_sdr -s 1536000 -f <station + 384000>` recording in a
loop as a virtual receiver, so everything except the tuner can be tested on
any machine. `tools/` has the synthetic signal generator and the measurement
script used for the table above.

For AF following, recordings given as `--file PATH@MHZ` form a band: each
stands for the transmitter on that frequency, and `--max-sticks` virtual
receivers (default: one per file) tune between them, all in step with one
clock, with receiver noise where nothing was recorded. `tools/synth_af.py`
makes transmitters of one programme with RDS (PI, PS, RadioText, AF list),
each with its own noise and audio delay, and `tools/af_check.py` checks a
captured stream for skips, repeats and breaks against that programme:

```
python3 tools/synth_af.py home.bin --af 100.4 98.1 103.3 --noise 0.3 --ref ref.f32
python3 tools/synth_af.py af.bin --af 100.4 98.1 103.3 --noise 0.05 --delay-ms 40
python3 tools/synth_af.py other.bin --pi D3C2 --ps OTHER --af 103.3 --programme 2
rtl_fm2stream --max-sticks 2 --af-interval 10 --file home.bin@100.4 --file af.bin@98.1 --file other.bin@103.3 &
curl -s -m 40 -o cap.flac http://localhost:2346/stream/100.4.flac
flac -d cap.flac && python3 tools/af_check.py cap.wav ref.f32
```

## License

GPL-2.0-or-later. The demodulator and the stereo/RDS ideas descend from
rtl_fm (rtl-sdr project) and rtl_fm_streamer.
