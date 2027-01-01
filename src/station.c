#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <math.h>
#include <stddef.h>
#include "station.h"
#include "fft.h"
#include "log.h"

extern void http_wake(void);	/* ask the HTTP thread to flush queues / close released receivers */
static void log_state(struct station *s, double now);
static void hist_second(struct station *s, struct rx *r, double now);

/* the probe's chain logs at debug level: it hops between frequencies */
#define RXLOG(r, ...) do { if ((r) == station_rx((r)->owner)) LOGI(__VA_ARGS__); else LOGD(__VA_ARGS__); } while (0)

#define RETUNE_SKIP_CHUNKS	6		/* after retuning: PLL settling plus the USB transfers in flight (64 ms) */

/*
 * Multipath detector. An echo makes the envelope a function of the station's
 * own instantaneous frequency (the echo cancels more or less depending on
 * where the carrier is at the moment); noise and neighbours also put ripple
 * on the envelope, but not in step with the modulation. So: envelope power
 * and discriminator output (both low-passed to 20 kHz), mean envelope per
 * frequency bin over a second, and the spread of those bin means relative to
 * the overall mean is the multipath figure. Without modulation there is
 * nothing to see and it reads 0. Only meaningful with a 150 kHz or wider IF:
 * a narrower filter's own skirts do the same thing.
 */
static void multipath_feed(struct rx *s, const float *re, const float *im, const float *f, int n)
{
	const float a = 0.279f;						/* one pole, 20 kHz at 384 kHz */
	const float scale = MP_BINS / 2.6f;			/* bins cover +-1.3 rad/sample = +-79 kHz */
	float env = s->mp.env, freq = s->mp.freq;
	int i;
	for (i = 0; i < n; i++)
	{
		env += a * (re[i] * re[i] + im[i] * im[i] - env);
		freq += a * (f[i] - freq);
		if ((i & 3) == 0)
		{
			int b = (int) ((freq + 1.3f) * scale);
			if (b >= 0 && b < MP_BINS) { s->mp.sum[b] += env; s->mp.cnt[b]++; }
		}
	}
	s->mp.env = env; s->mp.freq = freq;
	if (++s->mp.chunks >= 94)
	{
		double total = 0, mean, var = 0;
		unsigned ntot = 0, used = 0;
		int b;
		for (b = 0; b < MP_BINS; b++) ntot += s->mp.cnt[b];
		for (b = 0; b < MP_BINS; b++) if (s->mp.cnt[b] * 100 >= ntot) { total += s->mp.sum[b]; used += s->mp.cnt[b]; }	/* bins with >= 1 % of the samples */
		mean = used ? total / used : 0;
		for (b = 0; b < MP_BINS; b++)
			if (s->mp.cnt[b] * 100 >= ntot) { double d = s->mp.sum[b] / s->mp.cnt[b] - mean; var += d * d * s->mp.cnt[b]; }
		{
			float v = mean > 0 && used ? (float) (100 * sqrt(var / used) / mean) : 0;
			s->multipath_percent += 0.4f * (v - s->multipath_percent);
		}
		memset(s->mp.sum, 0, sizeof(s->mp.sum)); memset(s->mp.cnt, 0, sizeof(s->mp.cnt));
		s->mp.chunks = 0;
		s->st.multipath = channel_if_min_half(&s->chan) >= 75 ? s->multipath_percent : 0;
	}
}

#define AUTO_IF_MARGIN_DB		12.0f	/* adjacent energy must stay this far below the wanted signal */
#define AUTO_IF_WIDEN_EXTRA_DB	6.0f	/* and this much further, for five evaluations, before widening again */
#define IF_START_CHUNKS			1200	/* the first look (0.15 s) may be off: no hysteresis on the neighbours' levels in the first 13 s */
#define IF_WIDER_S				5		/* evaluations (seconds) in a row that ask for a wider band before it is given, */
#define IF_WIDER_NB_S			10		/* ... with a neighbour 100 kHz away, whose level has less hysteresis */

/*
 * A neighbour that is about as strong as the wanted station or stronger sweeps
 * into the channel with its modulation peaks, which the static spectrum
 * criterion underestimates; a narrow filter, on the other hand, cuts into the
 * station's own modulation, and test tones say little about how much that costs.
 * So for 100 kHz spacing: measured with recordings of real stations (loud pop and
 * talk, the neighbour another one at a known level, noise added; the station
 * alone as the reference; programme over noise and distortion in mono, ITU-R 468
 * weighted; see "A neighbour 100 kHz away" in docs/DEVELOPMENT.md): 150 kHz up to
 * -6 dB, 110 kHz up to -3.5 dB; stronger ones get a band moved away from them,
 * 75 kHz on the free side and on theirs 40 up to +4.5 dB, 30 up to +13.5 dB,
 * 20 beyond (shift_band).
 * At 133..150 kHz spacing (tools/synth_mpx.py, THD+N) 150 kHz is fine up to 0 dB, 110 kHz
 * is better at +10 dB and only mono (60 kHz) works at +20 dB; at 200 kHz
 * spacing 150 kHz works at +30 dB. Returns the widest IF allowed for such a
 * neighbour, twice what its side gets, 250 when there is none; the thresholds get
 * thresh_db added (0 for narrowing, negative for the hysteresis before widening; a
 * quarter of it at 100 kHz, where the steps are close together and too narrow costs as much as too wide).
 */
static int if_cap_for_neighbour(int nb_khz, float nb_db, float thresh_db, int slack_khz)
{
	int a = abs(nb_khz) - slack_khz;			/* slack > 0: the neighbour must be further away before widening */
	if (a > 165) return 250;
	if (a <= 125)
	{
		float d = nb_db - 0.25f * thresh_db;
		if (d >= 13.5f) return 40;
		if (d >= 4.5f) return 60;
		if (d >= -3.5f) return 80;
		if (d >= -6) return 110;
		return d >= -15 ? 150 : 250;
	}
	if (nb_db >= thresh_db + 15) return 60;
	if (nb_db >= thresh_db + 5) return 110;
	return 250;
}

/*
 * The same for a station on the 100 kHz raster as the wide view (wide_update) sees it: at its
 * real place and level, also 200 kHz and more away, where the IF spectrum (+-192 kHz) shows
 * only part of it and misplaced (a sideband at about 177 kHz, 4 dB low and depending on the
 * programme; a carrier 100 or 200 kHz away read at 150 kHz). 200 kHz away, measured like the ones 100 kHz
 * away with real programmes (four pairs of stations, programme over noise and distortion, mono sum): 250 kHz lets
 * the neighbour in from +5..+10 dB, 200 kHz from +16..+24 dB depending on how loud it is (+20 dB: 26 dB of 44,
 * 20 of 41, 46 of 46, 40 of 40), and from +10 dB on 150 kHz is as good or better, in stereo too; from about +30 dB
 * 110 is needed (+35: 27 dB against 9). (Test tones had put 150 kHz at +22 dB, and 110 nowhere.)
 * 300 and 400 kHz away the width makes no difference (30 dB stronger: -43 dB at every width
 * from 110 kHz up): what is lost there is the stick's dynamic range, not selectivity.
 */
static int if_cap_for_raster(int khz, float db, float thresh_db)
{
	int a = abs(khz);
	if (a == 100) return if_cap_for_neighbour(khz, db, thresh_db, 0);
	if (a == 200)
	{
		if (db >= thresh_db + 28) return 110;
		if (db >= thresh_db + 12) return 150;
		if (db >= thresh_db - 3) return 200;
	}
	return 250;
}

static void set_band(struct rx *s, int lo, int hi)
{
	int m = lo < hi ? lo : hi;
	channel_set_if_band(&s->chan, lo, hi);
	s->st.force_mono = s->owner->cfg.mono || m <= 40 || s->chan.cancel_side;		/* 40..80 kHz (a side of 20..40) cut the subcarrier's sidebands (RF +-23..53 kHz) */
	s->st.use_62k = m >= 75;			/* below that the 62 kHz noise probe sits in the filter's skirt */
}

/*
 * A neighbour 100 kHz away on one side only (or 133..150 kHz, which the wide view puts on the raster):
 * rather than a narrow filter around the carrier (40..80 kHz), the passband stays that narrow on
 * the neighbour's side and is 75 kHz on the other, mono as well. More is not better on real programmes, as a
 * lopsided band distorts: with a neighbour at 0 dB 75 / 40 gives a talk station 35 dB of programme over noise and
 * distortion, 100 / 40 25 dB and 40 / 40 27 dB; at +9 dB 75 / 30 23, 100 / 30 16; at +15 dB 75 / 20 17, 100 / 20 9.
 * Less is no better either (55 / 30 within 1 dB) and costs RDS (blocks of 100 at +9 dB 77 with 55 / 30, 91 with
 * 75 / 30; +15 dB 39 / 73). (Test tones had said 100 kHz, and 30 or 20 on the narrow side from -14 dB up: 17 dB for
 * that station with a neighbour at -6 dB, where 150 kHz gives it 38.)
 */
#define SHIFT_FAR_KHZ			75
#define SHIFT_FAR_WEAK_KHZ		55		/* near the FM threshold, where 110 kHz is the limit */

/* the moved band (kHz below and above the carrier) for a neighbour on one side, by what each side allows ([1] above), if the other side is freer; 0 if not */
static int moved_band(const int *cap, int weak, int *lo, int *hi)
{
	int side, far, near;
	for (side = 0; side < 2; side++)
	{
		near = cap[side] / 2;
		if (near > 40) continue;
		far = weak ? SHIFT_FAR_WEAK_KHZ : SHIFT_FAR_KHZ;
		if (far > cap[!side] / 2) far = cap[!side] / 2;		/* a station 200 kHz away on the free side may still hold it to 75 */
		if (far <= near) continue;
		*lo = side ? far : near;
		*hi = side ? near : far;
		return 1;
	}
	return 0;
}

static int shift_band(struct rx *s, const float *power, float margin_db, int width, const int *cap, int known, int *lo, int *hi)
{
	return width <= 80 && moved_band(cap, s->weak_ref_db != 0 || s->tracking, lo, hi) && channel_band_ok(power, margin_db, *lo, *hi, known);
}

/*
 * A stronger neighbour 100 kHz away is taken out of the signal instead (cancel.h), from CANCEL_FROM_DB on, until it is below
 * CANCEL_UNTIL_DB, if nothing comparable is on the other side. What is left of it is strongest near its carrier, so its side of
 * the band is 55 kHz wide, 40 from +16 dB on and 30 from +25 (the table in the README). Mono: the stereo part has 8..12 dB less.
 */
#define CANCEL_FROM_DB			5.0f
#define CANCEL_UNTIL_DB			3.0f
#define CANCEL_OTHER_DB			6.0f	/* the other side's one must be this much weaker */
#define CANCEL_HYST_DB			2.0f
/*
 * On the free side of a station so weak that the filter follows the programme, a neighbour 100 kHz away may be this much
 * stronger before that side goes from 55 to 40 kHz: with 106.5 at -3.5 dB, just at the limit, 106.6 was 1.0 dB closer to
 * ESKA's web stream with 55 / 40 than with 40 / 40, in two other minutes 0.2 and 0.3. (Synthetic: at -6 dB 1.6, at -2 the same.)
 */
#define FREE_SIDE_EASE_DB		2.0f
static int cancelled_cap(float db, int widening)
{
	if (widening) db += CANCEL_HYST_DB;
	return db >= 25 ? 60 : db >= 16 ? 80 : 110;
}
/* the noise reading at which the station alone sounds about as bad as with what stays of the neighbour */
static float cancelled_noise(float db) { return db < 10 ? -35.0f : -35.0f + 0.7f * (db - 10); }
/* which side's neighbour (dB against the station, [1] above) is taken out: 1 above, -1 below, 0 none; old: as it is now */
static int cancel_choice(const float *near_db, int old)
{
	int side = near_db[1] > near_db[0], as_is = old == (side ? 1 : -1);
	return near_db[!side] < near_db[side] - CANCEL_OTHER_DB && near_db[side] >= (as_is ? CANCEL_UNTIL_DB : CANCEL_FROM_DB) ? (side ? 1 : -1) : 0;
}

/* for the scan: the IF a station gets with neighbours at these levels, 200 and 100 kHz below, 100 and 200 above (dB against it) */
int station_if_width(const float nb_db[4], int cancel)
{
	int cap[2] = { 250, 250 }, k, c, lo, hi, gone = cancel ? cancel_choice(nb_db + 1, 0) : 0;
	for (k = 0; k < 4; k++)
	{
		int khz = (k < 2 ? k - 2 : k - 1) * 100;
		c = khz == gone * 100 ? cancelled_cap(nb_db[k], 0) : if_cap_for_raster(khz, nb_db[k], 0.0f);
		if (c < cap[k > 1]) cap[k > 1] = c;
	}
	return moved_band(cap, 0, &lo, &hi) ? lo + hi : (cap[0] < cap[1] ? cap[0] : cap[1]);
}

/*
 * A neighbour 100 kHz away also gets into the stereo difference signal, far more than into the sum: at -6 dB the sum has
 * 45..49 dB of programme over noise and distortion through 150 kHz, full stereo 13..20 dB, as much as with noise at a
 * reading of about -43 dB. Measured like the bands above, with three stations and neighbours from -14 to -2 dB: a
 * neighbour is worth a noise reading of its level less 37 dB through 150 kHz (36.5..37.2), less 39 dB through 110
 * (38..39.6). The blend takes it as such. (That is for a neighbour that is loud as most are; 100.4, a quiet one, was
 * worth 7 dB less.)
 * In mono, in the moved bands, the same figure is about right for what the neighbour does to the sum: at 0 dB (75 / 40)
 * the station sounds like with noise at a reading of -36..-40, at +6 dB (75 / 30) -30..-32, at +10 -29..-31 or worse,
 * from +14 on worse than at -28 (three stations, 468 weighted programme over the rest). So it stands for the reception
 * as a whole, too (rx_reception). Without it 93.8 read -40 beside 93.9, which is 24 dB stronger, a decent station, and
 * for a single stick a better frequency than one at -31 that sounds 10 dB cleaner.
 */
#define NB_NOISE_WIDE_DB		37.0f
#define NB_NOISE_110_DB			39.0f
static float nb_noise(const float *near_db, int known, int wide)
{
	float power = 0;
	int i;
	for (i = 0; i < 2; i++) if (known & (1 << i)) power += powf(10.0f, near_db[i] / 10.0f);
	return power > 0 ? 10.0f * log10f(power) - (wide ? NB_NOISE_WIDE_DB : NB_NOISE_110_DB) : -99;
}

/* a noise reading and what a neighbour is worth, together */
static float with_neighbour(float noise_db, float nb_noise_db)
{
	return nb_noise_db < -90 ? noise_db : 10.0f * log10f(powf(10.0f, noise_db / 10.0f) + powf(10.0f, nb_noise_db / 10.0f));
}

/* the same for the scan, by the neighbours' levels as in station_if_width() */
float station_reception(float noise_db, const float nb_db[4], int cancel)
{
	float near_db[2] = { nb_db[1], nb_db[2] };
	int gone = cancel ? cancel_choice(near_db, 0) : 0, known = (near_db[0] >= -20 && gone >= 0 ? 1 : 0) | (near_db[1] >= -20 && gone <= 0 ? 2 : 0);
	if (gone) noise_db = with_neighbour(noise_db, cancelled_noise(near_db[gone > 0]));
	return with_neighbour(noise_db, nb_noise(near_db, known, station_if_width(nb_db, cancel) >= 150));
}

/*
 * RDS beside a neighbour 100 kHz away, for an AF measurement, which wants the PI and does not mind the sound: 30 kHz on
 * its side, 20 for a stronger one, and 75 on the other, where one sideband of the 57 kHz subcarrier gets through whole.
 * Good blocks of 100 on a recording of a real station with another one beside it, noise 32 dB down (150 kHz / 75 and
 * 30 / 75 and 20): neighbour at -6 dB 61 / 97 / 93, 0 dB 17 / 96 / 95, +3 dB 2 / 96 / 93, +9 dB 0 / 91 / 91,
 * +15 dB 0 / 73 / 85.
 */
#define RDS_NB_FROM_DB			-8.0f
#define RDS_NB_STRONG_DB		10.0f
static int rds_band(const float *near_db, const int *cap, int *lo, int *hi)
{
	int side = near_db[1] > near_db[0], near, far = cap[!side] / 2;
	if (near_db[side] < RDS_NB_FROM_DB || near_db[!side] >= RDS_NB_FROM_DB) return 0;		/* none, or one on both sides */
	near = near_db[side] >= RDS_NB_STRONG_DB ? 20 : 30;
	if (far > 75) far = 75;
	*lo = side ? far : near;
	*hi = side ? near : far;
	return 1;
}

static int cancel_neighbour(struct rx *s, const float *near_db, const int *near_khz)
{
	int side = near_db[1] > near_db[0], old = s->chan.cancel_side, to = 0;
	if (s->owner->cfg.cancel && s->wide_ok && abs(near_khz[side]) == 100) to = cancel_choice(near_db, old);
	if (to == old || channel_set_cancel(&s->chan, to) < 0) return s->chan.cancel_side;
	spectrum_init(&s->spec);					/* it is taken after that */
	set_band(s, s->chan.if_lo_khz, s->chan.if_hi_khz);		/* for mono or not */
	if (to) RXLOG(s, "%.1f MHz: taking out %.1f MHz (%+.0f dB)", s->freq / 1e6, (s->freq + to * 100000.0) / 1e6, near_db[side]);
	else RXLOG(s, "%.1f MHz: %.1f MHz no longer taken out", s->freq / 1e6, (s->freq + old * 100000.0) / 1e6);
	return to;
}

#define WEAK_NOISE_DB			-27.0f	/* 62 kHz probe: close to the FM threshold, 110 kHz */
#define WEAK_RECOVER_DB			3.0f	/* widen again when the 21 kHz probe has improved this much */
/*
 * First step, 150 kHz from a noise reading of -44 dB (where the stereo blend is about to start, and 150 kHz's
 * distortion, -48 dB, is below the noise): less noise through the discriminator, and no clicks near the FM
 * threshold. Measured on a recording of PR1 99.0 (no neighbours, -32 dB at 250 kHz): clicks over 100 kHz
 * deviation 81/s at 250 kHz, 2.9 at 200, 0.4 at 150; RDS bad blocks 91 / 28 / 24 in 18 s; reading -32.2 /
 * -33.6 / -33.8. Back to the other rules when the reading is 3 dB better, for five seconds.
 */
#define WEAKER_NOISE_DB			-44.0f
#define WEAKER_RECOVER_DB		3.0f

/* whether a band passes what the neighbours (caps per side), an AF measurement (floor), weakness and the spectrum ask for */
static int band_acceptable(const struct rx *s, const float *power, int lo, int hi, const int *cap, int known)
{
	if (2 * lo > cap[0] || 2 * hi > cap[1]) return 0;
	if (s->if_floor && (2 * lo < s->if_floor || 2 * hi < s->if_floor)) return 0;
	if (s->weak_ref_db != 0 && lo + hi > 110) return 0;
	if (s->weak150 && lo + hi > 150) return 0;
	return channel_band_ok(power, AUTO_IF_MARGIN_DB, lo, hi, known);
}

/* automatic IF bandwidth: narrow at once when the current filter lets a neighbour in, widen slowly */
static void auto_if_update(struct rx *s)
{
	float power[SPEC_N], near_db[2] = { -99, -99 };		/* per side, [1] above: the level of a neighbour 100..165 kHz away */
	float hyst = s->chunks_done > IF_START_CHUNKS ? -6.0f : 0.0f;
	int near_khz[2] = { 0, 0 };
	int current = s->chan.if_bw_khz, narrow = 250, wide = 250, cap, i, near_pos = 0, near_neg = 0, known = 0;
	int cap_n[2] = { 250, 250 }, cap_w[2] = { 250, 250 };	/* per side: what the neighbours there allow, narrowing and widening */
	int gone;							/* the side whose neighbour is taken out: 1 above, -1 below, 0 none */
	float ease;
	int cur_lo = s->chan.if_lo_khz, cur_hi = s->chan.if_hi_khz, lo_n, hi_n, lo_w, hi_w, moved_n, moved_w;
	const char *why = "adjacent channels";
	char nbtxt[64], bandtxt[48];
	if (spectrum_read(&s->spec, power) == 0) return;
	channel_auto_if(power, AUTO_IF_MARGIN_DB, 0, &s->nb_khz, &s->nb_db);
	for (i = 0; s->wide_ok && i < s->nb_count; i++)
	{
		int khz = s->nb_list[i].khz;
		if (abs(khz) <= 165 && s->nb_list[i].db > near_db[khz > 0]) { near_db[khz > 0] = s->nb_list[i].db; near_khz[khz > 0] = khz; }
	}
	gone = cancel_neighbour(s, near_db, near_khz);
	ease = gone && s->tracking ? FREE_SIDE_EASE_DB : 0;
	/* the stations around, from the wide view; 6 dB of hysteresis before widening (1.5 for one 100 kHz away) */
	for (i = 0; s->wide_ok && i < s->nb_count; i++)
	{
		int khz = s->nb_list[i].khz;
		float db = s->nb_list[i].db;
		if (khz > 0 && khz <= 200) near_pos = 1;
		if (khz < 0 && khz >= -200) near_neg = 1;
		cap = khz == gone * 100 ? cancelled_cap(db, 0) : if_cap_for_raster(khz, abs(khz) == 100 ? db - ease : db, 0.0f);
		if (cap < narrow) { narrow = cap; snprintf(nbtxt, sizeof(nbtxt), "neighbour at %+d kHz, %+.0f dB%s", khz, db, khz == gone * 100 ? ", taken out" : ""); why = nbtxt; }
		if (cap < cap_n[khz > 0]) cap_n[khz > 0] = cap;
		cap = khz == gone * 100 ? cancelled_cap(db, hyst != 0) : if_cap_for_raster(khz, abs(khz) == 100 ? db - ease : db, hyst);
		if (cap < wide) wide = cap;
		if (cap < cap_w[khz > 0]) cap_w[khz > 0] = cap;
	}
	/* the IF spectrum's own reading, for what is not on the raster, and for a neighbour 100 kHz away that
	   has dropped out of the wide view's list (below -10 dB) but is still within the hysteresis; on a side
	   where the wide view has a station 100 or 200 kHz away, it is that station, often misplaced */
	if (!(s->nb_khz > 0 ? near_pos : near_neg))
	{
		cap = if_cap_for_neighbour(s->nb_khz, abs(s->nb_khz) <= 125 ? s->nb_db - ease : s->nb_db, 0.0f, 0);
		if (cap < narrow) { narrow = cap; snprintf(nbtxt, sizeof(nbtxt), "neighbour at %+d kHz, %+.0f dB", s->nb_khz, s->nb_db); why = nbtxt; }
		if (cap < cap_n[s->nb_khz > 0]) cap_n[s->nb_khz > 0] = cap;
		cap = if_cap_for_neighbour(s->nb_khz, abs(s->nb_khz) <= 125 ? s->nb_db - ease : s->nb_db, hyst, 10);		/* and 10 kHz further away before widening */
		if (cap < wide) wide = cap;
		if (cap < cap_w[s->nb_khz > 0]) cap_w[s->nb_khz > 0] = cap;
		if (abs(s->nb_khz) <= 165 && s->nb_db > near_db[s->nb_khz > 0]) { near_db[s->nb_khz > 0] = s->nb_db; near_khz[s->nb_khz > 0] = s->nb_khz; }
	}
	/* what the spectrum itself asks for: everything but a neighbour 100 kHz away, for which the rule above is measured
	   (12 dB of distance, as for anything unknown, would be 110 kHz already at -12 dB) */
	for (i = 0; i < 2; i++) if (near_db[i] >= -20 && abs(near_khz[i]) >= 80 && abs(near_khz[i]) <= 125) known |= 1 << i;
	cap = channel_auto_if(power, AUTO_IF_MARGIN_DB, known, NULL, NULL);
	if (cap <= narrow) { narrow = cap; why = "adjacent channels"; }
	cap = channel_auto_if(power, AUTO_IF_MARGIN_DB + AUTO_IF_WIDEN_EXTRA_DB, known, NULL, NULL);
	if (cap < wide) wide = cap;
	/* and what these neighbours do to the sound */
	s->st.neighbour_db = nb_noise(near_db, gone ? known & ~(gone > 0 ? 2 : 1) : known, channel_if_min_half(&s->chan) >= 75);
	if (gone) s->st.neighbour_db = with_neighbour(cancelled_noise(near_db[gone > 0]), s->st.neighbour_db);
	/*
	 * A weak station is mono anyway, and a narrower IF lets less noise through the discriminator.
	 * Judged with the 62 kHz probe, which only works inside a 150 kHz or wider filter, for five
	 * seconds in a row; held at 110 kHz until the 21 kHz probe, which reads the same at any width,
	 * has improved by WEAK_RECOVER_DB over its value at the time of narrowing.
	 */
	if (s->st.warm >= 3)
	{
		/* 150 kHz: judged with the noise reading (its 3 s floor), which needs a 150 kHz or wider filter */
		if (current >= 150)
		{
			int towards = s->weak150 ? s->st.n62_db < WEAKER_NOISE_DB - WEAKER_RECOVER_DB : s->st.n62_db > WEAKER_NOISE_DB;
			s->weak150_count = towards ? s->weak150_count + 1 : 0;
			if (s->weak150_count >= 5) { s->weak150 = !s->weak150; s->weak150_count = 0; }
		}
		if (s->weak150)
		{
			if (narrow > 150) { narrow = 150; why = "weak signal"; }
			if (wide > 150) wide = 150;
		}
		if (s->weak_ref_db == 0)
		{
			if (current >= 150 && s->st.n62_raw_db > WEAK_NOISE_DB) s->weak_count++; else s->weak_count = 0;
			if (s->weak_count >= 5 && narrow > 110)
			{
				narrow = 110; why = "weak signal";
				s->weak_ref_db = s->st.n21_db;
			}
		}
		else if (s->st.n21_db < s->weak_ref_db - WEAK_RECOVER_DB) s->weak_ref_db = 0;	/* better now: let the other rules widen it */
		else if (wide > 110) wide = 110;
	}
	/* an AF measurement needs the PI: on a weak signal RDS decodes about half as well at 110 kHz and not at 80
	   (the noise reading itself is the same at any width) */
	if (!shift_band(s, power, AUTO_IF_MARGIN_DB, narrow, cap_n, known, &s->if_nat_lo, &s->if_nat_hi))
		s->if_nat_lo = s->if_nat_hi = (narrow < current || cur_lo != cur_hi ? narrow : current) / 2;
	if (s->if_floor && !gone && rds_band(near_db, cap_n, &lo_n, &hi_n))
	{
		if (lo_n != cur_lo || hi_n != cur_hi) set_band(s, lo_n, hi_n);
		return;
	}
	if (narrow < s->if_floor) narrow = s->if_floor;
	if (wide < s->if_floor) wide = s->if_floor;
	/* the target bands: symmetric, or moved away from a neighbour on one side (narrowing: as the neighbours
	   are now; widening: with their hysteresis, so a moved band also stays until the neighbour has gone).
	   A band is left at once for a narrower one, or when it no longer passes; one wider on a side and
	   narrower on the other is not "narrower" (the wide view lists a misplaced neighbour only now and then,
	   and the IF spectrum alone asks for 110 kHz then, which the moved band passes as well) */
	lo_n = hi_n = narrow / 2;
	lo_w = hi_w = wide / 2;
	moved_n = shift_band(s, power, AUTO_IF_MARGIN_DB, narrow, cap_n, known, &lo_n, &hi_n);
	if (!moved_n) lo_n = hi_n = narrow / 2;
	moved_w = shift_band(s, power, AUTO_IF_MARGIN_DB + AUTO_IF_WIDEN_EXTRA_DB, wide, cap_w, known, &lo_w, &hi_w);
	if (!moved_w) lo_w = hi_w = wide / 2;
	/* 60 and 80 kHz (a side of 30..40) cut the 38 kHz subcarrier's sidebands (RF +-23..53 kHz): what is left of L-R is garbage, stay mono */
	if ((lo_n != cur_lo || hi_n != cur_hi) && ((lo_n <= cur_lo && hi_n <= cur_hi) || !band_acceptable(s, power, cur_lo, cur_hi, cap_n, known)))
	{
		if (moved_n)
		{
			int side = hi_n < lo_n;		/* the neighbour's side: the narrow one */
			snprintf(bandtxt, sizeof(bandtxt), " (%d below, %d above)", lo_n, hi_n);
			if (why != nbtxt && near_khz[side]) { snprintf(nbtxt, sizeof(nbtxt), "neighbour at %+d kHz, %+.0f dB", near_khz[side], near_db[side]); why = nbtxt; }
		}
		else bandtxt[0] = 0;
		RXLOG(s, "%.1f MHz: IF %d -> %d kHz%s (%s)%s", s->freq / 1e6, current, lo_n + hi_n, bandtxt, why, (lo_n < hi_n ? lo_n : hi_n) <= 40 ? ", mono" : "");
		set_band(s, lo_n, hi_n);
		s->if_wider_count = 0;
	}
	else if (lo_w >= cur_lo && hi_w >= cur_hi && (lo_w > cur_lo || hi_w > cur_hi))
	{
		if (++s->if_wider_count >= (known && hyst != 0 ? IF_WIDER_NB_S : IF_WIDER_S))
		{
			if (moved_w)
			{
				/* which side opened: the neighbour's (it has weakened) or the other one (free now) */
				int side = hi_w < lo_w, near_wider = side ? hi_w > cur_hi : lo_w > cur_lo, far_wider = side ? lo_w > cur_lo : hi_w > cur_hi;
				snprintf(bandtxt, sizeof(bandtxt), " (%d below, %d above)", lo_w, hi_w);
				if (!near_wider) why = "the other side is free";
				else
				{
					if (near_khz[side]) snprintf(nbtxt, sizeof(nbtxt), "neighbour at %+d kHz weaker, %+.0f dB", near_khz[side], near_db[side]);
					else snprintf(nbtxt, sizeof(nbtxt), "the neighbour has gone");
					if (far_wider) snprintf(nbtxt + strlen(nbtxt), sizeof(nbtxt) - strlen(nbtxt), ", the other side free");
					why = nbtxt;
				}
			}
			else bandtxt[0] = 0;
			RXLOG(s, "%.1f MHz: IF %d -> %d kHz%s (%s)%s", s->freq / 1e6, current, lo_w + hi_w, bandtxt, why,
					(lo_w < hi_w ? lo_w : hi_w) <= 40 ? ", mono" : "");
			set_band(s, lo_w, hi_w);
			s->if_wider_count = 0;
		}
	}
	else s->if_wider_count = 0;
}

static double thread_cpu_s(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
	return ts.tv_sec + ts.tv_nsec * 1e-9;
}

/* --- source thread: hand chunks to the DSP thread --- */

/* ctx is the device: the chain it feeds can change (AF probe, hand-over), dev->rx says which, under the station's qm */
void station_on_chunk(const uint8_t *iq, size_t len, void *ctx)
{
	struct device *d = ctx;
	struct rx *r = d->rx;
	struct station *s;
	if (!r) return;
	s = r->owner;
	if (len > SOURCE_CHUNK_BYTES) len = SOURCE_CHUNK_BYTES;
	pthread_mutex_lock(&s->qm);
	if (d->rx != r || r->dev != d) { pthread_mutex_unlock(&s->qm); return; }		/* released meanwhile */
	r->last_chunk_at = now_s();
	if (r->qcount == CHUNK_QUEUE)
	{
		/* the DSP thread is behind: drop the oldest chunk, latency matters more than continuity */
		r->qr = (r->qr + 1) % CHUNK_QUEUE;
		r->qcount--;
		r->chunk_drops++;
	}
	memcpy(r->chunks + (size_t) r->qw * SOURCE_CHUNK_BYTES, iq, len);
	r->chunk_len[r->qw] = len;
	r->qw = (r->qw + 1) % CHUNK_QUEUE;
	r->qcount++;
	pthread_cond_signal(&s->qc);
	pthread_mutex_unlock(&s->qm);
}

/* --- encoder output: header kept, frames fanned out --- */

static void on_flac(const uint8_t *data, size_t len, int is_header, void *ctx)
{
	struct station *s = ctx;
	struct sbuf *b;
	struct client *c;
	char title[400];
	int frame_start = len >= 2 && data[0] == 0xFF && (data[1] & 0xFC) == 0xF8;

	if (is_header)
	{
		pthread_mutex_lock(&s->hm);
		if (!s->flac_header) s->flac_header = sbuf_new(data, len);
		else
		{
			struct sbuf *n = sbuf_new(NULL, s->flac_header->len + len);
			memcpy(n->data, s->flac_header->data, s->flac_header->len);
			memcpy(n->data + s->flac_header->len, data, len);
			sbuf_unref(s->flac_header);
			s->flac_header = n;
		}
		pthread_mutex_unlock(&s->hm);
		return;
	}

	s->flac_bytes += len;
	if (frame_start) s->flac_frames++;
	b = sbuf_new(data, len);
	if (!b) return;
	station_icy_title(s, title, sizeof(title));

	pthread_mutex_lock(&s->cm);
	for (c = s->clients; c; c = c->next)
	{
		if (!c->synced)
		{
			if (!frame_start) continue;		/* a new listener starts at a frame boundary */
			c->synced = 1;
		}
		client_enqueue_stream(c, b, title);
	}
	pthread_mutex_unlock(&s->cm);
	sbuf_unref(b);
	if (s->nclients) http_wake();
}

/* --- receiver chains --- */

static int rx_alloc(struct station *s, struct rx *r)
{
	r->owner = s;
	r->chunks = malloc((size_t) CHUNK_QUEUE * SOURCE_CHUNK_BYTES);
	r->ring = calloc((size_t) RX_RING_FRAMES * 2, sizeof(float));
	r->rds = rds_create(MPX_RATE);
	return r->chunks && r->ring && r->rds ? 0 : -1;
}

static void rx_free(struct rx *r)
{
	free(r->chunks);
	free(r->ring);
	channel_free(&r->chan);
	rds_destroy(r->rds);
}

/* the pipeline from scratch for a new frequency; the converter's DC estimate belongs to the stick and is kept */
static void rx_reset_chain(struct station *s, struct rx *r)
{
	float dc_re = r->chan.dc_re, dc_im = r->chan.dc_im;
	int shift = r->dev ? (int) r->dev->src.tune_offset : 0;
	r->if_auto = s->cfg.if_bw_khz == 0;
	r->if_nat_lo = r->if_nat_hi = r->if_auto ? 0 : s->cfg.if_bw_khz / 2;
	channel_init(&r->chan, r->if_auto ? chan_if_bandwidths[0] : (s->cfg.if_bw_khz < r->if_floor ? r->if_floor : s->cfg.if_bw_khz), shift);
	r->chan.dc_re = dc_re; r->chan.dc_im = dc_im;
	spectrum_init(&r->spec);
	demod_init(&r->dem);
	stereo_init(&r->st, s->cfg.deemphasis_us);
	r->st.hiblend = !s->cfg.flat_blend;
	r->st.force_mono = s->cfg.mono || r->chan.if_bw_khz <= 80;
	r->st.use_62k = r->chan.if_bw_khz >= 150;
	r->st.blend_enabled = s->cfg.blend;
	r->st.smart = __atomic_load_n(&s->smart, __ATOMIC_RELAXED);
	stereo_set_blend_start(&r->st, s->cfg.blend_start_db);
	rds_reset(r->rds);
	memset(&r->mp, 0, sizeof(r->mp));
	r->multipath_percent = 0;
	r->if_wider_count = r->weak_count = r->weak150 = r->weak150_count = 0;
	r->tracking = r->track_count = 0;
	r->weak_ref_db = 0;
	r->nb_khz = 0; r->nb_db = -99;
	r->wide_ok = 0; r->wide_nfft = 0; r->nb_count = 0; r->wide_station_db = r->wide_level_db = -99;
	r->if_level_db = -60; r->ripple_percent = 0;
	r->blocks_seen = 0;
	r->qn = r->qpos = 0;
	r->rails = r->bytes = 0;
	r->peak = 0;
	r->chunks_done = 0;
	r->tuned_at = r->produced;
	agc_retuned(&r->agc);
}

/*
 * Tune a chain (DSP thread, or before the thread starts): mode 0 as the station is configured,
 * mode 1 offset-tuned with the tuner's default filter, for measurements on a stick whose DC
 * estimate has not settled yet. Chunks queued or in flight are replaced by silence.
 */
void rx_tune(struct station *s, struct rx *r, uint32_t freq, int offset_tune)
{
	struct source *src = &r->dev->src;
	if (offset_tune || freq != r->freq) { r->tune_off = r->ao_tried_off = 0; r->ao_state = 0; r->ao_secs = r->ao_n = 0; r->ao_clips0 = r->agc.clips; }	/* another frequency: on it, and watching again */
	if (!r->dev->is_file)
	{
		src->tune_offset = offset_tune || s->cfg.offset_tune ? SOURCE_RATE / 4 : r->tune_off;
		src->tuner_bw = offset_tune ? 0 : (uint32_t) s->cfg.tuner_bw_khz * 1000u;
	}
	src->ops->set_freq(src, freq);
	pthread_mutex_lock(&s->qm);
	r->skip = RETUNE_SKIP_CHUNKS + r->qcount;
	pthread_mutex_unlock(&s->qm);
	r->freq = freq;
	r->fresh = 1;
}

void rx_set_if_now(struct rx *r, int lo, int hi)
{
	set_band(r, lo, hi);
	r->if_wider_count = 0;
	r->qn = r->qpos = 0;
}

float rx_quality(const struct rx *r, int *n)
{
	float v[RX_QHIST], t;
	int i, j, k = r->qn;
	if (n) *n = k;
	if (!k) return 0;
	memcpy(v, r->qhist, sizeof(float) * (size_t) k);
	for (i = 1; i < k; i++) for (j = i; j > 0 && v[j - 1] > v[j]; j--) { t = v[j]; v[j] = v[j - 1]; v[j - 1] = t; }
	return k & 1 ? v[k / 2] : 0.5f * (v[k / 2 - 1] + v[k / 2]);
}

float rx_reception(const struct rx *r, int *n)
{
	float q = rx_quality(r, n);
	return q == 0 ? 0 : with_neighbour(q, r->st.neighbour_db);
}

void station_release_rx(struct station *s, struct rx *r)
{
	pthread_mutex_lock(&s->qm);
	if (r->dev)
	{
		r->dev->rx = NULL;
		if (s->nrelease < 4) s->release[s->nrelease++] = r->dev;
		r->dev = NULL;
		r->qr = r->qw = r->qcount = 0;
	}
	pthread_mutex_unlock(&s->qm);
	http_wake();
}

static void ring_write(struct rx *r, const float *lr, int n)
{
	while (n > 0)
	{
		int pos = (int) (r->produced % RX_RING_FRAMES), k = RX_RING_FRAMES - pos < n ? RX_RING_FRAMES - pos : n;
		if (lr) memcpy(r->ring + 2 * pos, lr, sizeof(float) * 2 * (size_t) k);
		else memset(r->ring + 2 * pos, 0, sizeof(float) * 2 * (size_t) k);
		r->produced += (uint64_t) k;
		if (lr) lr += 2 * k;
		n -= k;
	}
}

static void wide_feed(struct rx *r, const uint8_t *chunk, size_t len, int nfft);
static void wide_update(struct rx *r);

/*
 * The filter that follows the programme (track.h) near the FM threshold, by the noise reading: with real stations it gains 4..5 dB at
 * -23..-25 dB, nothing at -28. The sum only, so not where stereo is kept regardless of the noise (at these readings the blend is at mono).
 */
#define TRACK_FROM_DB		-28.0f
#define TRACK_UNTIL_DB		-31.0f
#define TRACK_OFF_S			5
static void track_decide(struct rx *r)
{
	int blocks_a_second = 94, on = r->tracking == 1 || r->tracking == 2;
	if (!r->st.blend_enabled && r->st.pilot && !r->st.force_mono) { if (on) r->tracking = 3; return; }
	if (r->st.warm < 3 || r->st.gain > 0.01f) { r->track_count = 0; if (on && r->st.gain > 0.01f) r->tracking = 3; return; }
	if (!on)
	{
		/* a second of it, at once when just tuned in */
		r->track_count = r->st.n62_db > TRACK_FROM_DB ? r->track_count + 1 : 0;
		if (r->track_count < blocks_a_second && !(r->track_count && r->chunks_done < 2 * (unsigned) blocks_a_second)) return;
		track_init(&r->track);
		demod_init(&r->track_dem);
		r->tracking = 1;
		r->track_count = 0;
		RXLOG(r, "%.1f MHz: near the FM threshold (noise %.1f dB): the filter follows the programme", r->freq / 1e6, r->st.n62_db);
	}
	else
	{
		r->track_count = r->st.n62_db < TRACK_UNTIL_DB ? r->track_count + 1 : 0;
		if (r->track_count < TRACK_OFF_S * blocks_a_second) return;
		r->tracking = 3;
		r->track_count = 0;
		RXLOG(r, "%.1f MHz: noise %.1f dB: the filter stands still again", r->freq / 1e6, r->st.n62_db);
	}
}

static void rx_process(struct station *s, struct rx *r, const uint8_t *chunk, size_t len)
{
	int n_mpx, n_audio;
	size_t i;
	if (r->skip > 0)
	{
		/* still from the old frequency, or the PLL settling: keep the audio clock going with silence */
		r->skip--;
		ring_write(r, NULL, CHUNK_FRAMES);
		return;
	}
	if (r->fresh) { rx_reset_chain(s, r); r->fresh = 0; }
	{
		int lo = 255, hi = 0;
		for (i = 0; i < len; i++)
		{
			r->rails += chunk[i] == 0 || chunk[i] == 255;
			if (chunk[i] < lo) lo = chunk[i];
			if (chunk[i] > hi) hi = chunk[i];
		}
		if (hi - 127 > r->peak) r->peak = hi - 127;
		if (128 - lo > r->peak) r->peak = 128 - lo;
	}
	r->bytes += (unsigned) len;
	if (r->chunks_done <= 13 || r->chunks_done % 3 == 0) wide_feed(r, chunk, len, r->chunks_done <= 13 ? 2 : 1);
	if (r->chunks_done >= 13 && (r->chunks_done - 13) % 94 == 0) wide_update(r);		/* once a second, just before the IF decision */
	agc_process(&r->agc, chunk, len);
	channel_process(&r->chan, chunk, len / 2);
	r->if_level_db += 0.02f * (r->chan.level_db - r->if_level_db);
	r->ripple_percent += 0.02f * (r->chan.am_percent - r->ripple_percent);
	if (r->if_auto)
	{
		const float *re, *im;
		int n;
		channel_if_input(&r->chan, &re, &im, &n);
		spectrum_feed(&r->spec, re, im, n);
		if (r->chunks_done == 14 || (r->chunks_done > 14 && (r->chunks_done - 14) % 94 == 0)) auto_if_update(r);	/* after 0.15 s, then once a second */
	}
	if (r->chan.restart) { r->dem.prev_re = r->chan.out_re[0]; r->dem.prev_im = r->chan.out_im[0]; }
	n_mpx = demod_process(&r->dem, r->chan.out_re, r->chan.out_im, r->chan.out_len, r->mpx);
	multipath_feed(r, r->chan.out_re, r->chan.out_im, r->dem.buf + MPX_DECIM_TAPS, r->chan.out_len);
	if (s->dump && r == station_rx(s)) fwrite(r->mpx, sizeof(float), (size_t) n_mpx, s->dump);
	rds_process(r->rds, r->mpx, n_mpx);
	track_decide(r);
	r->st.sum_mpx = NULL; r->st.sum_to = 0;
	if (r->tracking)
	{
		track_process(&r->track, r->chan.out_re, r->chan.out_im, r->chan.out_len, r->track_re, r->track_im);
		demod_process(&r->track_dem, r->track_re, r->track_im, r->chan.out_len, r->track_mpx);
		r->st.sum_mpx = r->track_mpx;
		if (r->tracking == 2) r->st.sum_to = 1;
		if (r->tracking == 3) r->tracking = 0;		/* its last block fades it out */
		else r->tracking = 2;
	}
	r->st.smart = __atomic_load_n(&s->smart, __ATOMIC_RELAXED);
	n_audio = stereo_process(&r->st, r->mpx, n_mpx, r->audio);
	if (n_audio > 0) ring_write(r, r->audio, n_audio);
	if (r->st.blocks != r->blocks_seen)
	{
		r->blocks_seen = r->st.blocks;
		if (r->st.blocks > 2)		/* the first blocks after a retune still carry the filters' start */
		{
			r->qhist[r->qpos] = r->st.block_db;
			r->qpos = (r->qpos + 1) % RX_QHIST;
			if (r->qn < RX_QHIST) r->qn++;
		}
	}
	r->chunks_done++;
}

/*
 * The wide view: the whole 1.536 MHz the stick delivers, 31 averaged 512-point FFTs a second, one
 * from every third chunk (about 0.2 % of a core), smoothed over a few seconds. (All from one chunk, 5 ms,
 * until 2026-12-27: a loud station's carrier is anywhere within +-75 kHz in so short a time, and the first
 * look, after 0.15 s, once took a neighbour at -5 dB for +1; now it has two from each of its chunks.) Unlike the IF spectrum that the
 * automatic IF uses (+-192 kHz after decimation, where a neighbour 200 kHz away shows half and
 * folded), it shows the neighbours where they are, out to +-700 kHz: the list of stations on the
 * 100 kHz raster around this one (power within +-40 kHz of each raster point, local maxima,
 * 10 dB above the floor) and a coarse spectrum for the status page.
 */
static float wide_win[WIDE_N];		/* Hann window of the wide view, built once (wide_init) */
static pthread_once_t wide_once = PTHREAD_ONCE_INIT;
static void wide_init(void)
{
	int k;
	for (k = 0; k < WIDE_N; k++) wide_win[k] = 0.5f - 0.5f * cosf(2.0f * (float) M_PI * k / WIDE_N);
}

static void wide_feed(struct rx *r, const uint8_t *chunk, size_t len, int nfft)
{
	const float *win = wide_win;
	float re[WIDE_N], im[WIDE_N];
	int i, k;
	if (!r->wide_nfft) memset(r->wide_acc, 0, sizeof(r->wide_acc));
	for (i = 0; i < nfft; i++)
	{
		const uint8_t *x = chunk + len / 2 / (size_t) nfft * 2 * (size_t) i;
		if (x + 2 * WIDE_N > chunk + len) return;
		for (k = 0; k < WIDE_N; k++) { re[k] = (x[2 * k] - 127.5f) * win[k]; im[k] = (x[2 * k + 1] - 127.5f) * win[k]; }
		fft(re, im, WIDE_N, 0);
		for (k = 0; k < WIDE_N; k++) r->wide_acc[(k + WIDE_N / 2) % WIDE_N] += re[k] * re[k] + im[k] * im[k];	/* centre in the middle */
		r->wide_nfft++;
	}
}

static void wide_update(struct rx *r)
{
	float sorted[WIDE_N], floor_p, peak = 0;
	int k, b, toff = r->dev ? (int) r->dev->src.tune_offset : 0;
	double wpos[15], wcen[15];
	if (!r->wide_nfft) return;
	for (k = 0; k < WIDE_N; k++)
	{
		float p = r->wide_acc[k] / r->wide_nfft / (127.5f * 127.5f * WIDE_N * WIDE_N * 0.25f);			/* full-scale tone = 1 */
		r->wide_pow[k] = r->wide_ok ? 0.6f * r->wide_pow[k] + 0.4f * p : p;
	}
	r->wide_nfft = 0;
	r->wide_ok = 1;
	/* the converter's DC spike (centre bin and its neighbours) is not a signal */
	r->wide_pow[WIDE_N / 2] = 0.5f * (r->wide_pow[WIDE_N / 2 - 3] + r->wide_pow[WIDE_N / 2 + 3]);
	r->wide_pow[WIDE_N / 2 - 1] = r->wide_pow[WIDE_N / 2 - 2]; r->wide_pow[WIDE_N / 2 + 1] = r->wide_pow[WIDE_N / 2 + 2];
	memcpy(sorted, r->wide_pow, sizeof(sorted));
	for (k = 1; k < WIDE_N; k++) { float t = sorted[k]; int j = k; while (j > 0 && sorted[j - 1] > t) { sorted[j] = sorted[j - 1]; j--; } sorted[j] = t; }
	floor_p = sorted[WIDE_N / 5];
	/* power around each 100 kHz raster point from -700 to +700 kHz of the station (k = -7..7), and where
	   in that window it sits (kHz from the raster point, power over the floor) */
	for (k = -7; k <= 7; k++)
	{
		double sum = 0, wsum = 0, psum = 0;
		int c = WIDE_N / 2 + (int) lrint((k * 100000.0 - toff) / 3000.0), m = 0;
		for (b = c - 16; b <= c + 16; b++)
			if (b >= WIDE_N / 2 - 233 && b <= WIDE_N / 2 + 233)
			{
				double over = r->wide_pow[b] - floor_p;
				sum += r->wide_pow[b]; m++;
				if (over > 0) { wsum += over * (b - c) * 3.0; psum += over; }
			}
		wpos[k + 7] = m == 33 ? sum : -1;		/* only where the whole window (+-48 kHz) is in view */
		wcen[k + 7] = psum > 0 ? wsum / psum : 0;
	}
	/* stations: raster points 10 dB over the floor that are local maxima along the raster (looking away
	   from this station); the points next to it are filled by its own sidebands (-15..-25 dB, about
	   alike on both sides), so a neighbour there counts from -10 dB and 6 dB over the other side.
	   And only what is centred on the raster point (within 20 kHz): a signal off the raster spills into
	   the window of the nearest point and would be taken for a station there, 100 kHz away where it is
	   135 (seen on a recording: a 40 kHz wide signal 135 kHz below a weak station got it the 100 kHz
	   rule, 30 kHz on that side, and clicks from its own deviation, 7/s against 0.5/s at a symmetric
	   150 kHz, which keeps the signal out). Off the raster, the IF spectrum's own reading decides. */
	r->nb_count = 0;
	r->wide_station_db = wpos[7] > 0 && floor_p > 0 ? (float) (10.0 * log10(wpos[7] / (33.0 * floor_p))) : -99;
	r->wide_level_db = wpos[7] > 0 ? (float) (10.0 * log10(wpos[7])) : -99;
	if (wpos[7] > 0)
	{
		int cand[14], nc = 0, i2, j2;
		for (k = -7; k <= 7; k++)
		{
			double p = wpos[k + 7], inner = (k > 1 || k < -1) ? wpos[k + 7 + (k > 0 ? -1 : 1)] : 0, outer = (k < 7 && k > -7) ? wpos[k + 7 + (k > 0 ? 1 : -1)] : 0;
			if (k == 0 || p <= 0 || p < 330.0 * floor_p || p < inner || p < outer) continue;
			if ((k == 1 || k == -1) && (p < 0.1 * wpos[7] || p < 4.0 * wpos[7 - k])) continue;	/* and 6 dB over the other side */
			if (fabs(wcen[k + 7]) > 20.0) continue;		/* off the raster */
			cand[nc++] = k;
		}
		for (i2 = 1; i2 < nc; i2++) for (j2 = i2; j2 > 0 && wpos[cand[j2 - 1] + 7] < wpos[cand[j2] + 7]; j2--) { int t = cand[j2]; cand[j2] = cand[j2 - 1]; cand[j2 - 1] = t; }
		for (i2 = 0; i2 < nc && i2 < WIDE_NB; i2++)
		{
			r->nb_list[i2].khz = cand[i2] * 100;
			r->nb_list[i2].db = (float) (10.0 * log10(wpos[cand[i2] + 7] / wpos[7]));
		}
		r->nb_count = nc < WIDE_NB ? nc : WIDE_NB;
	}
	/* the picture: 6 kHz bins (pairs), dB against the strongest bin near the station */
	for (b = WIDE_N / 2 - 13; b <= WIDE_N / 2 + 13; b++)
	{
		int c = b - (int) lrint(toff / 3000.0);		/* the station's own bins */
		if (c >= 0 && c < WIDE_N && r->wide_pow[c] > peak) peak = r->wide_pow[c];
	}
	if (peak <= 0) peak = 1e-12f;
	for (k = 0; k < WIDE_SHOW; k++)
	{
		int c = WIDE_N / 2 - 234 + 2 * k;
		float v = 10.0f * log10f((r->wide_pow[c] + r->wide_pow[c + 1]) * 0.5f / peak + 1e-12f);
		r->wide_db[k] = (int8_t) (v < -99 ? -99 : (v > 30 ? 30 : lrintf(v)));
	}
	r->wide_from_khz = (-234 * 3000 + toff) / 1000;
}

/* --- the tuning: leave a strong neighbour out of the samples --- */

enum { AO_WATCH, AO_TRIAL, AO_KEPT, AO_CENTRE, AO_OFF };
#define AO_NB_DB		10.0f	/* the neighbour this much stronger than the station, */
#define AO_NB_MIN_KHZ	350		/* this far away (so that it can be put AO_OUT_KHZ outside with AO_MAX_KHZ), */
#define AO_HALF_KHZ		768		/* the samples cover +-768 kHz around the tuned frequency */
#define AO_OUT_KHZ		100		/* the strong one this far beyond that (the stick's own filter is not a wall at the edge) */
#define AO_MAX_KHZ		520		/* the station at most this far from the centre: its +-130 kHz stay where the stick's filter is flat */
#define AO_MIN_KHZ		150		/* (and at least this far, clear of the converter's DC) */
#define AO_OTHERS_DB	6.0f	/* and everything that stays in the samples this much weaker than it */
#define AO_WATCH_S		10		/* after tuning in, before deciding (the AGC has found its clipping limit) */
#define AO_SETTLE_S		5		/* the trial: after the retune, then */
#define AO_STEP_S		5		/* each gain step up this long (judged on its last 3 s), */
#define AO_MAX_STEPS	6		/* at most this many, */
#define AO_FINAL_S		8		/* and at the best gain this long, the mean of it compared with before */
#define AO_BETTER_DB	0.5f	/* that much better than before: kept */

static float ao_mean_n(const struct rx *r, int want)
{
	int i, n = r->ao_n < want ? r->ao_n : want;
	float sum = 0;
	for (i = 0; i < n; i++) sum += r->ao_noise[(r->ao_n - 1 - i) % 10];
	return n ? sum / (float) n : 0;
}
static float ao_mean(const struct rx *r) { return ao_mean_n(r, 8); }

int rx_trial_running(const struct rx *r) { return r->ao_state == AO_TRIAL; }

/* one gain step up for the search: the ADC counts from here on tell whether it clips */
static void ao_step(struct rx *r, int index)
{
	char why[64];
	snprintf(why, sizeof(why), "tuning trial: %d. step up", r->ao_steps + 1);
	agc_set(&r->agc, index, why);
	r->ao_rails = r->rails;
	r->ao_bytes = r->bytes;
}

/*
 * Centre tuning puts +-768 kHz of the band into the samples. A much stronger station 400..600 kHz
 * away then sets the gain (the AGC must keep it from clipping) and the wanted one is received at less
 * gain than it could have: on the Pi 100.8 MHz next to 100.4 MHz (29 dB stronger) ran at 15.7 dB.
 * Tuned away from it, the strong one is outside: by as much as puts it AO_OUT_KHZ beyond the edge
 * (100.4 MHz for 100.8 MHz: 468 kHz above; any offset, the channel shifts by an oscillator), no
 * more, since the farther, the more of the other side comes in, and at most AO_MAX_KHZ, where the
 * stick's own filter is still flat for the station. But the strong one still reaches the tuner and
 * the converter, which overload at too much gain without anything clipping (384 kHz off, 25.4 dB
 * was worse than before, 20.7 dB better: noise -34.5 -> -35.9 dB, RDS errors halved). So it is a
 * trial, with its own search for the gain, kept only if the noise is better than before; otherwise
 * back on the station, once per frequency. Once a second, active chain only, AGC on, sticks only
 * (not --offset-tune).
 */
static void auto_offset_second(struct station *s, struct rx *r)
{
	float q;
	int n, i;
	if (r->ao_state == AO_KEPT || r->ao_state == AO_CENTRE || r->ao_state == AO_OFF) return;
	/* (a narrowed tuner filter, --tuner-bw, is centred on the tuned frequency: tuned away, the station would be outside it) */
	if (!r->dev || r->dev->is_file || s->cfg.offset_tune || s->cfg.tuner_bw_khz || !s->cfg.agc || !r->agc.src || r->agc.src->gain_count < 2) { r->ao_state = AO_OFF; return; }
	if ((r->ao_state == AO_WATCH && !r->agc.enabled) || r->skip || r->fresh) return;	/* (in the trial the AGC is off on purpose) */
	q = rx_quality(r, &n);
	if (n >= 8) { r->ao_noise[r->ao_n % 10] = q; r->ao_n++; }
	r->ao_secs++;
	if (r->ao_state == AO_WATCH)
	{
		const struct wide_nb *nb = r->nb_count ? &r->nb_list[0] : NULL;		/* the strongest */
		int ok, off_khz, lo, hi;
		if (r->ao_secs < AO_WATCH_S || r->ao_n < 8 || !r->wide_ok || !nb) return;
		ok = abs(nb->khz) >= AO_NB_MIN_KHZ && nb->db >= AO_NB_DB
				&& (r->agc.clips > r->ao_clips0 || af_clipped(s, r->freq));	/* and it has clipped here (or an AF check before the switch did) */
		if (!ok) return;
		/* the tuning: away from it, far enough to put it AO_OUT_KHZ beyond the edge, no further (the
		   farther, the more of the other side comes into the samples) */
		off_khz = AO_HALF_KHZ + AO_OUT_KHZ - abs(nb->khz);
		if (off_khz < AO_MIN_KHZ) off_khz = AO_MIN_KHZ;
		if (off_khz > AO_MAX_KHZ) off_khz = AO_MAX_KHZ;
		if (nb->khz > 0) off_khz = -off_khz;
		lo = off_khz - AO_HALF_KHZ; hi = off_khz + AO_HALF_KHZ;		/* the samples then, against the station */
		for (i = 1; ok && i < r->nb_count; i++)
		{
			const struct wide_nb *o = &r->nb_list[i];
			int stays = o->khz > lo - AO_OUT_KHZ / 2 && o->khz < hi + AO_OUT_KHZ / 2;	/* (near the edge counts as in) */
			if (stays && o->db > nb->db - AO_OTHERS_DB) ok = 0;
		}
		if (!ok) return;
		r->ao_before = ao_mean(r);
		r->ao_nb_khz = nb->khz;
		r->ao_nb_db = nb->db;
		r->ao_index_before = r->agc.index;
		r->ao_gain_before = agc_gain(&r->agc);
		r->tune_off = r->ao_tried_off = off_khz * 1000;
		r->ao_state = AO_TRIAL;
		r->ao_secs = r->ao_n = 0;
		r->ao_steps = r->ao_step_at = r->ao_done_at = 0;
		r->agc.enabled = 0;					/* the trial searches the gain itself */
		LOGI("%.1f MHz: %.1f MHz (%+.0f dB) holds the gain at %.1f dB: tuning %d kHz %s for a trial (it is then %d kHz outside the samples)", r->freq / 1e6,
				(r->freq + nb->khz * 1000.0) / 1e6, nb->db, r->ao_gain_before / 10.0, abs(off_khz), off_khz > 0 ? "above" : "below",
				abs(nb->khz) + abs(off_khz) - AO_HALF_KHZ);
		rx_tune(s, r, r->freq, 0);
		return;
	}
	/*
	 * The trial: the AGC would only climb with 6 dB of headroom, and here the best gain is where the
	 * overload begins, not where the samples run out of room (on 100.8: 20.7 dB, the peaks at some
	 * 90 of 128). So the gain is searched: one step up every 5 s while nothing clips and the noise
	 * does not get 1 dB worse than the best so far; the best (0.3 dB better counts) is kept.
	 */
	if (r->ao_secs == AO_SETTLE_S)
	{
		r->ao_best_index = r->agc.index;
		r->ao_best_q = ao_mean_n(r, 3);
		r->ao_step_at = r->ao_secs;
		if (r->agc.index + 1 < r->agc.src->gain_count && r->agc.src->gains[r->agc.index + 1] <= r->agc.max_gain) ao_step(r, r->agc.index + 1);
		else r->ao_done_at = r->ao_secs;
		return;
	}
	if (!r->ao_done_at && r->ao_step_at && r->ao_secs == r->ao_step_at + AO_STEP_S)
	{
		float qs = ao_mean_n(r, 3);
		unsigned bytes = r->bytes - r->ao_bytes;
		double clip = bytes ? (double) (r->rails - r->ao_rails) / bytes : 0;
		int stop = clip > 0.0005 || qs > r->ao_best_q + 1.0f;
		LOGD("%.1f MHz: tuning trial at %.1f dB: noise %.1f dB, %.3f%% clipping", r->freq / 1e6, agc_gain(&r->agc) / 10.0, qs, 100 * clip);
		r->ao_steps++;
		if (!stop && qs < r->ao_best_q - 0.3f) { r->ao_best_index = r->agc.index; r->ao_best_q = qs; }
		if (!stop && r->ao_steps < AO_MAX_STEPS && r->agc.index + 1 < r->agc.src->gain_count && r->agc.src->gains[r->agc.index + 1] <= r->agc.max_gain)
		{
			ao_step(r, r->agc.index + 1);
			r->ao_step_at = r->ao_secs;
			return;
		}
		if (r->agc.index != r->ao_best_index) agc_set(&r->agc, r->ao_best_index, "tuning trial: the best gain");
		r->ao_done_at = r->ao_secs;
		return;
	}
	if (!r->ao_done_at || r->ao_secs < r->ao_done_at + AO_FINAL_S) return;
	r->ao_after = ao_mean_n(r, AO_FINAL_S - 3);		/* (the first seconds still have the last step in them) */
	r->ao_gain_after = agc_gain(&r->agc);
	r->agc.enabled = s->cfg.agc && r->agc.src->gain_count >= 2;
	if (r->ao_after <= r->ao_before - AO_BETTER_DB)
	{
		r->ao_state = AO_KEPT;
		LOGI("%.1f MHz: tuned %d kHz %s it stays (noise %.1f -> %.1f dB, gain %.1f -> %.1f dB)", r->freq / 1e6, abs(r->tune_off) / 1000, r->tune_off > 0 ? "above" : "below",
				r->ao_before, r->ao_after, r->ao_gain_before / 10.0, r->ao_gain_after / 10.0);
	}
	else
	{
		r->ao_state = AO_CENTRE;
		LOGI("%.1f MHz: tuned %d kHz off it was no better (noise %.1f -> %.1f dB, gain %.1f -> %.1f dB): back on the station", r->freq / 1e6, abs(r->tune_off) / 1000,
				r->ao_before, r->ao_after, r->ao_gain_before / 10.0, r->ao_gain_after / 10.0);
		r->tune_off = 0;
		rx_tune(s, r, r->freq, 0);
		agc_set(&r->agc, r->ao_index_before, "back on the station: its gain there");
	}
}

/* --- output: the active chain's audio (or the cross-fade between two) -> FLAC --- */

static void emit(struct station *s, const float *lr, int n, float gain)
{
	int i;
	uint64_t p = s->oproduced;
	for (i = 0; i < 2 * n; i++)
	{
		float v = lr[i] * gain * 32767.0f;
		s->pcm[i] = v > 32767.0f ? 32767 : (v < -32768.0f ? -32768 : (int32_t) v);
		s->oring[2 * ((p + (uint64_t) (i >> 1)) % RX_RING_FRAMES) + (i & 1)] = lr[i] * gain;
	}
	__atomic_store_n(&s->oproduced, p + (uint64_t) n, __ATOMIC_RELEASE);		/* the frames first, then the count */
	flacenc_process(s->enc, s->pcm, n);
}

/* --- sharing: sending another station's output (see station.h) --- */

#define SHARE_XF_FRAMES		4096		/* cross-fade onto the lead's audio, 85 ms */
#define SHARE_CUT_FRAMES	2400		/* ... when it could not be aligned: 50 ms */
#define SHARE_ALIGN_S		10.0		/* how long the alignment is tried */

/* the switch-over: once AF following is quiet, the own audio is aligned with the lead's output and
   cross-faded onto it (output_pump); AF following is the lead's business from now on */
static void follow_start(struct station *s)
{
	struct station *L = s->lead;
	struct rx *r = station_rx(s);
	uint64_t lp = __atomic_load_n(&L->oproduced, __ATOMIC_ACQUIRE);
	int64_t k = 0;
	float score = 0, lead_ms = 0;
	int rc;
	double now = now_s();

	if (s->fx.active || s->xf.active) return;
	if (s->af.state == AF_XFADE || s->af.state == AF_HUNT_FADE || s->af.state == AF_HUNT || s->af.state == AF_HUNT_SETTLE) return;
	if (s->af.state != AF_OFF)
	{
		pthread_mutex_lock(&s->qm);
		s->af.want_probe = 0;
		pthread_mutex_unlock(&s->qm);
		if (s->rx[!s->act].dev) station_release_rx(s, &s->rx[!s->act]);
		s->af.state = AF_OFF;
		s->follow_until = now + SHARE_ALIGN_S;
	}
	if (r->skip || r->fresh || now < s->follow_try_at) return;
	rc = af_align_ring(r, L->oring, lp, &k, &score, &lead_ms);
	if (rc != 0 && now < s->follow_until) { s->follow_try_at = now + (rc == -3 ? 0.1 : 0.5); return; }
	if (rc == 0) { s->fx.aligned = 1; s->fx.len = SHARE_XF_FRAMES; }
	else
	{
		/* nothing to line up (quiet, or no match): on from the lead's newest audio */
		s->fx.aligned = 0;
		s->fx.len = SHARE_CUT_FRAMES;
		k = (int64_t) lp - SHARE_CUT_FRAMES - (int64_t) s->out_pos;
	}
	s->fx.k = k;
	s->fx.start = s->out_pos;
	s->fx.score = score;
	s->fx.lead_ms = lead_ms;
	s->fx.active = 1;
}

/* the cross-fade is through: from now on the lead's output, and the own sticks go back */
static void follow_done(struct station *s, uint64_t lead_pos)
{
	char names[200];
	int i;
	names[0] = 0;
	for (i = 0; i < 2; i++)
		if (s->rx[i].dev)
		{
			snprintf(names + strlen(names), sizeof(names) - strlen(names), "%s%s", names[0] ? ", " : "", s->rx[i].dev->name);
			station_release_rx(s, &s->rx[i]);
		}
	s->fx.active = 0;
	s->lead_pos = lead_pos;
	s->following = 1;
	if (s->fx.aligned)
		LOGI("%.1f MHz: sends the audio of the %.1f MHz station now (aligned: it ran %.0f ms %s, correlation %.2f); %s given back", s->home_freq / 1e6,
				s->lead->home_freq / 1e6, fabs(s->fx.lead_ms), s->fx.lead_ms >= 0 ? "ahead" : "behind", s->fx.score, names[0] ? names : "nothing");
	else LOGI("%.1f MHz: sends the audio of the %.1f MHz station now (could not be aligned); %s given back", s->home_freq / 1e6, s->lead->home_freq / 1e6,
				names[0] ? names : "nothing");
}

/* the lead's output as it comes */
static void follow_pump(struct station *s)
{
	struct station *L = s->lead;
	for (;;)
	{
		uint64_t lp = __atomic_load_n(&L->oproduced, __ATOMIC_ACQUIRE);
		int64_t n = (int64_t) (lp - s->lead_pos);
		int pos;
		if (n <= 0) return;
		if (n > RX_RING_FRAMES - 4096) { s->lead_pos = lp - 4096; continue; }	/* fell behind (cannot happen): never read overwritten audio */
		pos = (int) (s->lead_pos % RX_RING_FRAMES);
		if (n > 1024) n = 1024;
		if (n > RX_RING_FRAMES - pos) n = RX_RING_FRAMES - pos;
		emit(s, L->oring + 2 * pos, (int) n, 1.0f);
		s->lead_pos += (uint64_t) n;
	}
}

/* once a second: the lead's frequency and texts */
static void follow_second(struct station *s)
{
	struct station *L = s->lead;
	char ps[sizeof(s->text_ps)], rt[sizeof(s->text_rt)];
	uint16_t pi;
	s->freq = L->freq;
	pthread_mutex_lock(&L->hm);
	pi = L->text_pi;
	memcpy(ps, L->text_ps, sizeof(ps));
	memcpy(rt, L->text_rt, sizeof(rt));
	pthread_mutex_unlock(&L->hm);
	pthread_mutex_lock(&s->hm);
	s->text_pi = pi;
	memcpy(s->text_ps, ps, sizeof(ps));
	memcpy(s->text_rt, rt, sizeof(rt));
	pthread_mutex_unlock(&s->hm);
}

#define MUTE_STEP	(1.0f / 1024.0f)	/* fade out/in over 21 ms */

static void output_pump(struct station *s)
{
	float buf[2 * 1024];
	if (s->following) { follow_pump(s); return; }
	for (;;)
	{
		if (s->fx.active)
		{
			/* onto the lead's output: frame i of the own chain = frame i + k of the lead's */
			struct rx *a = station_rx(s);
			const float *lr = s->lead->oring;
			uint64_t lp = __atomic_load_n(&s->lead->oproduced, __ATOMIC_ACQUIRE);
			uint64_t i = s->out_pos, end = s->fx.start + (uint64_t) s->fx.len, bi = (uint64_t) ((int64_t) i + s->fx.k);
			int64_t na, nb, n;
			int j;
			if (i >= end) { follow_done(s, bi); follow_pump(s); return; }
			na = (int64_t) (a->produced - i);
			nb = lp > bi ? (int64_t) (lp - bi) : 0;
			n = (int64_t) (end - i);
			if (na < n) n = na;
			if (nb < n) n = nb;
			if (n > 1024) n = 1024;
			if (n <= 0) return;			/* the lead's audio runs late: wait for it */
			for (j = 0; j < n; j++)
			{
				const float *pa = a->ring + 2 * ((i + (uint64_t) j) % RX_RING_FRAMES), *pb = lr + 2 * ((bi + (uint64_t) j) % RX_RING_FRAMES);
				float g = 0.5f - 0.5f * cosf((float) M_PI * (float) (i + (uint64_t) j - s->fx.start) / (float) s->fx.len);
				buf[2 * j] = pa[0] + g * (pb[0] - pa[0]);
				buf[2 * j + 1] = pa[1] + g * (pb[1] - pa[1]);
			}
			s->out_pos += (uint64_t) n;
			emit(s, buf, (int) n, 1.0f);
		}
		else if (s->xf.active)
		{
			struct rx *a = &s->rx[s->xf.from], *b = &s->rx[s->xf.to];
			uint64_t i = s->out_pos, end = s->xf.start + (uint64_t) s->xf.len, bi = (uint64_t) ((int64_t) i + s->xf.k);
			int64_t na, nb, n;
			int j;
			if (i >= end)
			{
				int from = s->xf.from;
				s->act = s->xf.to;
				s->out_pos = bi;
				s->xf.active = 0;
				af_xfade_done(s, from);
				continue;
			}
			na = (int64_t) (a->produced - i);
			nb = b->produced > bi ? (int64_t) (b->produced - bi) : 0;
			n = (int64_t) (end - i);
			if (na < n) n = na;
			if (nb < n) n = nb;
			if (n > 1024) n = 1024;
			if (n <= 0) return;			/* the new frequency's audio runs late: wait for it */
			for (j = 0; j < n; j++)
			{
				const float *pa = a->ring + 2 * ((i + (uint64_t) j) % RX_RING_FRAMES), *pb = b->ring + 2 * ((bi + (uint64_t) j) % RX_RING_FRAMES);
				float g = 0.5f - 0.5f * cosf((float) M_PI * (float) (i + (uint64_t) j - s->xf.start) / (float) s->xf.len);
				buf[2 * j] = pa[0] + g * (pb[0] - pa[0]);
				buf[2 * j + 1] = pa[1] + g * (pb[1] - pa[1]);
			}
			s->out_pos += (uint64_t) n;
			emit(s, buf, (int) n, 1.0f);
		}
		else
		{
			struct rx *a = station_rx(s);
			int64_t n = (int64_t) (a->produced - s->out_pos);
			int j, pos;
			if (n <= 0) return;
			if (n > RX_RING_FRAMES - 4096) { s->out_pos = a->produced - 4096; continue; }	/* cannot happen; never read overwritten audio */
			pos = (int) (s->out_pos % RX_RING_FRAMES);
			if (n > 1024) n = 1024;
			if (n > RX_RING_FRAMES - pos) n = RX_RING_FRAMES - pos;
			if (s->out_gain == s->out_target)
			{
				if (s->out_gain > 0) emit(s, a->ring + 2 * pos, (int) n, s->out_gain);
				else { memset(buf, 0, sizeof(float) * 2 * (size_t) n); emit(s, buf, (int) n, 0); }
			}
			else
			{
				for (j = 0; j < n; j++)
				{
					if (s->out_gain < s->out_target) { s->out_gain += MUTE_STEP; if (s->out_gain > s->out_target) s->out_gain = s->out_target; }
					else if (s->out_gain > s->out_target) { s->out_gain -= MUTE_STEP; if (s->out_gain < s->out_target) s->out_gain = s->out_target; }
					buf[2 * j] = a->ring[2 * (pos + j)] * s->out_gain;
					buf[2 * j + 1] = a->ring[2 * (pos + j) + 1] * s->out_gain;
				}
				emit(s, buf, (int) n, 1.0f);
			}
			s->out_pos += (uint64_t) n;
		}
	}
}

/* --- DSP thread --- */

/* the RDS texts of the programme for the ICY title and the status, kept when the frequency changes */
static void update_texts(struct station *s)
{
	struct rds_info info;
	rds_get(station_rx(s)->rds, &info);
	pthread_mutex_lock(&s->hm);
	if (info.pi && info.pi != s->text_pi)
	{
		s->text_ps[0] = s->text_rt[0] = 0;
		s->text_pi = info.pi;
	}
	if (info.ps[0]) snprintf(s->text_ps, sizeof(s->text_ps), "%s", info.ps);
	if (info.rt[0]) snprintf(s->text_rt, sizeof(s->text_rt), "%s", info.rt);
	pthread_mutex_unlock(&s->hm);
}

/*
 * The second receiver's chunk, processed next to the first one's: a station whose neighbour is taken out needs 70 % of a Pi 3's
 * core, which left the spare receiver of an AF check a third of its samples short (93.8: the check's audio had holes and could not
 * be aligned with 100.8's). Only the chain itself (rx_process, which touches nothing but its struct rx) runs here, while the DSP
 * thread processes the other one and then waits; all decisions stay in the DSP thread. Started when it is first needed.
 */
struct helper
{
	pthread_t thread;
	pthread_mutex_t m;
	pthread_cond_t c;
	int started, quit;
	struct station *s;
	struct rx *r;				/* the work, NULL when done */
	uint8_t *chunk;
	size_t len;
	double cpu;
};

static void *helper_thread(void *arg)
{
	struct helper *h = arg;
	pthread_mutex_lock(&h->m);
	for (;;)
	{
		while (!h->r && !h->quit) pthread_cond_wait(&h->c, &h->m);
		if (h->quit) break;
		pthread_mutex_unlock(&h->m);
		rx_process(h->s, h->r, h->chunk, h->len);
		pthread_mutex_lock(&h->m);
		h->cpu = thread_cpu_s();
		h->r = NULL;
		pthread_cond_signal(&h->c);
	}
	pthread_mutex_unlock(&h->m);
	return NULL;
}

/* 0: h->chunk (h->len bytes) is being processed for r */
static int helper_give(struct helper *h, struct rx *r)
{
	if (!h->started) h->started = pthread_create(&h->thread, NULL, helper_thread, h) == 0 ? 1 : -1;
	if (h->started < 0) return -1;
	pthread_mutex_lock(&h->m);
	h->r = r;
	pthread_cond_signal(&h->c);
	pthread_mutex_unlock(&h->m);
	return 0;
}

static void helper_wait(struct helper *h)
{
	pthread_mutex_lock(&h->m);
	while (h->r) pthread_cond_wait(&h->c, &h->m);
	pthread_mutex_unlock(&h->m);
}

static void helper_stop(struct helper *h)
{
	if (h->started > 0)
	{
		pthread_mutex_lock(&h->m);
		h->quit = 1;
		pthread_cond_signal(&h->c);
		pthread_mutex_unlock(&h->m);
		pthread_join(h->thread, NULL);
	}
	pthread_cond_destroy(&h->c);
	pthread_mutex_destroy(&h->m);
	free(h->chunk);
}

/* under qm: the oldest chunk out of r's queue */
static size_t take_chunk(struct rx *r, uint8_t *chunk)
{
	size_t len = r->chunk_len[r->qr];
	memcpy(chunk, r->chunks + (size_t) r->qr * SOURCE_CHUNK_BYTES, len);
	r->qr = (r->qr + 1) % CHUNK_QUEUE;
	r->qcount--;
	return len;
}

static void *dsp_thread(void *arg)
{
	struct station *s = arg;
	uint8_t *chunk = malloc(SOURCE_CHUNK_BYTES);
	struct helper h = { .s = s, .m = PTHREAD_MUTEX_INITIALIZER, .c = PTHREAD_COND_INITIALIZER, .chunk = malloc(SOURCE_CHUNK_BYTES) };
	double t0 = thread_cpu_s(), w0 = now_s();
	unsigned active_chunks = 0;

	for (;;)		/* (ends below, where s->running is read under qm) */
	{
		size_t len = 0;
		struct rx *r, *r2 = NULL;		/* r2: the other receiver, when both have a chunk waiting */
		struct device *dev2 = NULL;
		int probe_result, give_up, follow;

		pthread_mutex_lock(&s->qm);
		while (s->running && s->rx[0].qcount == 0 && s->rx[1].qcount == 0 && !s->af.probe_result && !s->af.give_up)
		{
			if (s->lead)
			{
				/* sharing: the lead's audio comes without a wake-up; looked for every 20 ms */
				struct timespec ts;
				clock_gettime(CLOCK_REALTIME, &ts);
				ts.tv_nsec += 20000000;
				if (ts.tv_nsec >= 1000000000) { ts.tv_sec++; ts.tv_nsec -= 1000000000; }
				pthread_cond_timedwait(&s->qc, &s->qm, &ts);
				break;
			}
			pthread_cond_wait(&s->qc, &s->qm);
		}
		if (!s->running) { pthread_mutex_unlock(&s->qm); break; }
		probe_result = s->af.probe_result; s->af.probe_result = 0;
		give_up = s->af.give_up; s->af.give_up = 0;
		follow = s->follow_req && !s->following;
		r = s->rx[s->act].qcount ? &s->rx[s->act] : (s->rx[!s->act].qcount ? &s->rx[!s->act] : NULL);
		if (r) len = take_chunk(r, chunk);
		if (r && r == &s->rx[s->act] && s->rx[!s->act].qcount && h.chunk && !probe_result && !give_up && !s->following && !follow)
		{
			r2 = &s->rx[!s->act];
			dev2 = r2->dev;
			h.len = take_chunk(r2, h.chunk);
		}
		pthread_mutex_unlock(&s->qm);
		s->dsp_beat++;
		if (probe_result || give_up) af_events(s, probe_result, give_up);
		if (s->following)
		{
			double w1 = now_s();
			output_pump(s);
			if (w1 >= s->follow_second_at)
			{
				double t1 = thread_cpu_s() + h.cpu;
				s->follow_second_at = w1 + 1.0;
				s->cpu_percent = 100.0 * (t1 - t0) / (w1 - w0 + 1e-9);
				t0 = t1; w0 = w1;
				s->seconds++;
				follow_second(s);
			}
			continue;
		}
		if (follow) follow_start(s);
		if (!r) { if (s->fx.active) output_pump(s); continue; }

		if (r2)
		{
			int given = helper_give(&h, r2) == 0;
			rx_process(s, r, chunk, len);
			if (given) helper_wait(&h);
			else rx_process(s, r2, h.chunk, h.len);
		}
		else rx_process(s, r, chunk, len);
		af_chunk(s, r);				/* (a search under way when sharing begins finishes first; see follow_start) */
		output_pump(s);
		if (r2 && r2->dev == dev2)		/* (not given back just now) */
		{
			af_chunk(s, r2);
			output_pump(s);
		}

		if (r == station_rx(s) && ++active_chunks % 94 == 0)		/* once a second */
		{
			double t1 = thread_cpu_s() + h.cpu, w1 = now_s();
			s->cpu_percent = 100.0 * (t1 - t0) / (w1 - w0 + 1e-9);
			t0 = t1; w0 = w1;
			s->seconds++;
			if (r->st.warm >= 3 && !r->skip && !r->fresh) agc_quality(&r->agc, r->st.n21_db);
			if (!s->lead && s->af.state < AF_HUNT_FADE && s->af.state != AF_XFADE) auto_offset_second(s, r);
			hist_second(s, r, w1);
			update_texts(s);
			log_state(s, w1);
			if (s->af.state != AF_OFF) af_second(s);
		}
	}
	helper_stop(&h);
	free(chunk);
	return NULL;
}

/* --- the readings of the last hour, for the status page's graph --- */

static int16_t tenths(float db) { return db > -3000 && db < 3000 ? (int16_t) lrintf(10 * db) : HIST_NONE; }

/* once a second (DSP thread): what the output's receiver reads now */
static void hist_second(struct station *s, struct rx *r, double now)
{
	struct hist_sample h;
	int g = agc_gain(&r->agc);
	/* the level only once the samples are all at the gain it is corrected by: a change takes effect
	   with the transfers in flight, and the wide view is smoothed over a couple of seconds */
	if (g != s->hist_gain || !s->hist_n) { s->hist_gain = g; s->hist_gain_s = 0; }
	else s->hist_gain_s++;
	memset(&h, 0, sizeof(h));
	h.t = (uint32_t) lrint(now - s->started_at);
	h.level = h.nb_level = h.noise = h.pilot = HIST_NONE;
	h.gain = (int16_t) g;
	h.mhz100 = (uint16_t) (r->freq / 10000);
	if (r->st.warm >= 3 && !r->skip && !r->fresh && s->af.state < AF_HUNT_FADE)		/* (not while the audio is paused for an AF search) */
	{
		h.noise = tenths(r->st.blend_db);			/* with what a neighbour is worth */
		h.pilot = tenths(r->st.p19_db - r->st.n62_db);
		if (r->wide_ok && r->wide_level_db > -99 && s->hist_gain_s >= 3)
		{
			float lv = r->wide_level_db - g / 10.0f;
			h.level = tenths(lv);
			if (r->nb_count) { h.nb_level = tenths(lv + r->nb_list[0].db); h.nb_k = (int8_t) (r->nb_list[0].khz / 100); }
		}
	}
	s->hist[s->hist_n % HIST_N] = h;
	__atomic_store_n(&s->hist_n, s->hist_n + 1, __ATOMIC_RELEASE);
}

static void hist_col(struct jbuf *j, const char *key, const struct station *src, uint32_t from, uint32_t n, size_t off)
{
	uint32_t i;
	jb_key(j, key); jb_arr_begin(j);
	for (i = from; i < n; i++)
	{
		int16_t v = *(const int16_t *) ((const char *) &src->hist[i % HIST_N] + off);
		if (v == HIST_NONE) { if (j->need_comma) jb_raw(j, ","); jb_raw(j, "null"); j->need_comma = 1; }
		else jb_int(j, v);
	}
	jb_arr_end(j);
}

void station_history_json(struct station *s, struct jbuf *j, uint32_t after)
{
	struct station *src = s->following ? s->lead : s;		/* sharing: the reception is the lead's */
	uint32_t n = __atomic_load_n(&src->hist_n, __ATOMIC_ACQUIRE), from = n > HIST_N ? n - HIST_N : 0, i;
	if (after > from && after <= n) from = after;
	jb_obj_begin(j);
	jb_key(j, "of"); jb_int(j, src->home_freq);				/* whose readings */
	jb_key(j, "id"); jb_int(j, src->id);
	jb_key(j, "n"); jb_int(j, n);
	jb_key(j, "from"); jb_int(j, from);
	jb_key(j, "started_ago_s"); jb_num(j, now_s() - src->started_at);
	jb_key(j, "t"); jb_arr_begin(j);
	for (i = from; i < n; i++) jb_int(j, src->hist[i % HIST_N].t);
	jb_arr_end(j);
	hist_col(j, "level", src, from, n, offsetof(struct hist_sample, level));
	hist_col(j, "nb_level", src, from, n, offsetof(struct hist_sample, nb_level));
	hist_col(j, "noise", src, from, n, offsetof(struct hist_sample, noise));
	hist_col(j, "pilot", src, from, n, offsetof(struct hist_sample, pilot));
	hist_col(j, "gain", src, from, n, offsetof(struct hist_sample, gain));
	jb_key(j, "mhz100"); jb_arr_begin(j);
	for (i = from; i < n; i++) jb_int(j, src->hist[i % HIST_N].mhz100);
	jb_arr_end(j);
	jb_key(j, "nb_k"); jb_arr_begin(j);
	for (i = from; i < n; i++) jb_int(j, src->hist[i % HIST_N].nb_k);
	jb_arr_end(j);
	jb_obj_end(j);
}

/* --- log --- */

#define SUMMARY_S		30.0		/* periodic status line */
#define SUMMARY_DEBUG_S	5.0			/* with -v */

/* 2 = full stereo, 1 = blended, 0 = mono; with hysteresis against the class reported last */
/* "stereo 100 %", "stereo lows 75 % highs 0 %", "mono (blended)" */
static const char *stereo_text(const struct stereo *st, char *buf, size_t n)
{
	float lo, hi;
	stereo_now(st, &lo, &hi);
	if (lo < 0.005f) snprintf(buf, n, "mono (blended)");
	else if (hi > 0.995f) snprintf(buf, n, "stereo 100 %%");
	else if (st->hiblend) snprintf(buf, n, "stereo lows %.0f %% highs %.0f %%", 100 * lo, 100 * hi);
	else snprintf(buf, n, "stereo %.0f %%", 100 * lo);
	return buf;
}

/* smart stereo has no one position: what holds it back as a whole */
static float blend_position(const struct stereo *st) { return st->smart && st->blend_enabled ? st->side.cap : st->gain; }

static int blend_class(float gain, int prev)
{
	if (prev == 2) return gain < 0.85f ? 1 : 2;
	if (prev == 0) return gain >= 0.15f ? 1 : 0;
	return gain >= 0.97f ? 2 : (gain < 0.03f ? 0 : 1);
}

/* called once a second from the DSP thread: reports stereo/mono and blend changes, RDS, and a periodic summary */
static void log_state(struct station *s, double now)
{
	struct rx *r = station_rx(s);
	struct stereo *st = &r->st;
	char sttxt[48];
	struct rds_info info;
	double mhz = s->freq / 1e6;

	if (st->warm < 3 || r->skip || r->fresh) return;	/* blend readings not settled yet (three blocks), or retuning */
	if (!s->logged.warm)
	{
		s->logged.warm = 1;
		s->logged.pilot = st->pilot;
		s->logged.gain = blend_position(st);
		s->logged.blend_class = blend_class(blend_position(st), 1);
		s->logged.blend_at = now;
		s->logged.summary_at = now;
		if (st->pilot) LOGI("%.1f MHz: %s (pilot %+.1f dB, noise %.1f dB)", mhz, stereo_text(st, sttxt, sizeof(sttxt)), st->p19_db - st->n62_db, st->n62_db);
		else LOGI("%.1f MHz: mono, no pilot (pilot %+.1f dB, noise %.1f dB)", mhz, st->p19_db - st->n62_db, st->n62_db);
	}
	else if (st->pilot != s->logged.pilot)
	{
		if (st->pilot) LOGI("%.1f MHz: pilot found, stereo (pilot %+.1f dB, noise %.1f dB)", mhz, st->p19_db - st->n62_db, st->n62_db);
		else LOGI("%.1f MHz: pilot lost, mono (pilot %+.1f dB, noise %.1f dB)", mhz, st->p19_db - st->n62_db, st->n62_db);
		s->logged.pilot = st->pilot;
		s->logged.gain = blend_position(st);
		s->logged.blend_class = blend_class(blend_position(st), 1);
		s->logged.blend_at = now;
	}
	else if (st->pilot && now - s->logged.blend_at >= 5.0)
	{
		/* full stereo / blended / mono, with 25 points of change needed inside the blended range */
		int was = s->logged.blend_class, is = blend_class(blend_position(st), was);
		if (was != is || (is == 1 && fabsf(blend_position(st) - s->logged.gain) >= 0.25f))
		{
			if (is == 2) LOGI("%.1f MHz: full stereo (noise %.1f dB)", mhz, st->n62_db);
			else if (is == 0) LOGI("%.1f MHz: blended to mono (noise %.1f dB)", mhz, st->n62_db);
			else LOGI("%.1f MHz: %s (noise %.1f dB)", mhz, stereo_text(st, sttxt, sizeof(sttxt)), st->n62_db);
			s->logged.gain = blend_position(st);
			s->logged.blend_class = is;
			s->logged.blend_at = now;
		}
	}

	rds_get(r->rds, &info);
	if (info.seq != s->logged.rds_seq)
	{
		if (info.ps[0] && strcmp(info.ps, s->logged.ps))
		{
			if (!s->logged.ps[0] || info.pi != s->logged.pi)
				LOGI("%.1f MHz: RDS PI %04X '%s' (%s)", mhz, info.pi, info.ps, rds_pty_name(info.pty));
			else
				LOGD("%.1f MHz: PS '%s'", mhz, info.ps);		/* stations with a dynamic PS change it every few seconds */
			snprintf(s->logged.ps, sizeof(s->logged.ps), "%s", info.ps);
			s->logged.pi = info.pi;
		}
		if (info.rt[0] && strcmp(info.rt, s->logged.rt))
		{
			LOGI("%.1f MHz: RT '%s'", mhz, info.rt);
			snprintf(s->logged.rt, sizeof(s->logged.rt), "%s", info.rt);
		}
		s->logged.rds_seq = info.seq;
	}

	if (now - s->logged.summary_at >= (log_get_level() >= LOG_DEBUG ? SUMMARY_DEBUG_S : SUMMARY_S))
	{
		double dt = now - s->logged.summary_at;
		char mptxt[16], iftxt[40];
		if (r->chan.if_lo_khz != r->chan.if_hi_khz) snprintf(iftxt, sizeof(iftxt), " (%d below, %d above%s)", r->chan.if_lo_khz, r->chan.if_hi_khz, r->if_auto ? ", auto" : "");
		else snprintf(iftxt, sizeof(iftxt), "%s", r->if_auto ? " (auto)" : "");
		if (channel_if_min_half(&r->chan) >= 75) snprintf(mptxt, sizeof(mptxt), "%.0f %%", r->multipath_percent); else snprintf(mptxt, sizeof(mptxt), "n/a");
		LOGI("%.1f MHz: gain %.1f dB, IF %d kHz%s, level %.0f dBFS, multipath %s, pilot %+.1f dB, noise %.1f dB, %s, RDS %s%s%s, %d listener%s, dsp %.0f %%, queue %d, drops %u, %.0f kbit/s",
				mhz, agc_gain(&r->agc) / 10.0, r->chan.if_bw_khz, iftxt, r->if_level_db, mptxt, st->p19_db - st->n62_db, st->n62_db, st->pilot ? stereo_text(st, sttxt, sizeof(sttxt)) : "mono",
				info.ps[0] ? "'" : (info.synced ? "ok" : "-"), info.ps, info.ps[0] ? "'" : "",
				s->nclients, s->nclients == 1 ? "" : "s", s->cpu_percent, r->qcount, s->rx[0].chunk_drops + s->rx[1].chunk_drops,
				dt > 0 ? 8.0 * (s->flac_bytes - s->logged.flac_bytes) / dt / 1000.0 : 0);
		s->logged.summary_at = now;
		s->logged.flac_bytes = s->flac_bytes;
	}
}

/* --- lifecycle --- */

/* station_start went wrong before the DSP thread ran: give back what it had taken, the device untouched */
static int start_failed(struct station *s, struct device *dev)
{
	if (dev->rx == &s->rx[0]) dev->rx = NULL;
	if (s->dump) fclose(s->dump);
	flacenc_destroy(s->enc);
	rx_free(&s->rx[0]);
	rx_free(&s->rx[1]);
	af_free(s);
	free(s->oring);
	free(s->hist);
	if (s->flac_header) sbuf_unref(s->flac_header);
	pthread_mutex_destroy(&s->qm);
	pthread_cond_destroy(&s->qc);
	pthread_mutex_destroy(&s->hm);
	pthread_mutex_destroy(&s->cm);
	memset(s, 0, sizeof(*s));
	return -1;
}

int station_start(struct station *s, struct device *dev, uint32_t freq, const struct station_config *cfg)
{
	static unsigned ids;
	struct rx *r;
	pthread_once(&wide_once, wide_init);
	memset(s, 0, sizeof(*s));
	s->id = __atomic_add_fetch(&ids, 1, __ATOMIC_RELAXED);
	s->freq = s->home_freq = freq;
	s->cfg = *cfg;
	s->smart = cfg->smart;
	pthread_mutex_init(&s->qm, NULL);
	pthread_cond_init(&s->qc, NULL);
	pthread_mutex_init(&s->hm, NULL);
	pthread_mutex_init(&s->cm, NULL);
	s->out_gain = s->out_target = 1.0f;

	if (cfg->dump_mpx) s->dump = fopen(cfg->dump_mpx, "wb");
	s->oring = calloc((size_t) RX_RING_FRAMES * 2, sizeof(float));
	s->hist = calloc(HIST_N, sizeof(*s->hist));
	if (!s->oring || !s->hist || rx_alloc(s, &s->rx[0]) || rx_alloc(s, &s->rx[1])) { LOGE("station %u: out of resources", freq); return start_failed(s, dev); }
	s->enc = flacenc_create(cfg->flac_level, cfg->flac_blocksize, on_flac, s);
	if (!s->enc) { LOGE("station %u: the FLAC encoder did not start", freq); return start_failed(s, dev); }

	r = &s->rx[0];
	r->dev = dev;
	dev->rx = r;
	agc_init(&r->agc, &dev->src, cfg->agc, cfg->gain_tenth_db, cfg->max_gain_tenth_db, 0);
	rx_tune(s, r, freq, 0);
	r->skip = 0;								/* nothing in flight yet */
	rx_reset_chain(s, r);
	r->fresh = 0;
	r->agc.hold = 0;							/* no retune to wait for */
	af_init(s);
	s->running = 1;
	s->started_at = r->last_chunk_at = now_s();
	s->idle_since = s->started_at;
	if (pthread_create(&s->thread, NULL, dsp_thread, s)) { LOGE("station %u: no DSP thread", freq); return start_failed(s, dev); }
	if (dev->src.ops->start(&dev->src, station_on_chunk, dev)) { LOGE("station %u: source failed to start", freq); station_stop(s); return -1; }
	s->was_running = 1;
	LOGI("station %.1f MHz started on %s (IF %d kHz%s, %d us de-emphasis, FLAC level %d%s)", freq / 1e6, dev->name, r->chan.if_bw_khz, r->if_auto ? " auto" : "",
			cfg->deemphasis_us, cfg->flac_level, cfg->af ? ", AF" : "");
	return 0;
}

struct device *station_stop(struct station *s)
{
	struct client *c;
	struct device *close_these[6], *stop_these[6], *active;
	int nclose = 0, nstop = 0, i;

	/* stop every receiver first, so that no callback can come in any more (the list under the lock: the
	   DSP thread still runs and may move one from rx[] to release[]; new ones only this thread attaches) */
	pthread_mutex_lock(&s->qm);
	for (i = 0; i < 2; i++) if (s->rx[i].dev && s->was_running) stop_these[nstop++] = s->rx[i].dev;
	for (i = 0; i < s->nrelease; i++) if (s->release[i]->src.ops) stop_these[nstop++] = s->release[i];
	pthread_mutex_unlock(&s->qm);
	for (i = 0; i < nstop; i++) stop_these[i]->src.ops->stop(&stop_these[i]->src);
	pthread_mutex_lock(&s->qm);
	s->running = 0;
	pthread_cond_broadcast(&s->qc);
	pthread_mutex_unlock(&s->qm);
	if (s->thread) pthread_join(s->thread, NULL);
	/* the active receiver is the caller's; the probe's and the released ones are closed here */
	active = s->rx[s->act].dev;
	for (i = 0; i < 2; i++)
		if (s->rx[i].dev)
		{
			s->rx[i].dev->rx = NULL;
			if (i != s->act) close_these[nclose++] = s->rx[i].dev;
		}
	for (i = 0; i < s->nrelease; i++) close_these[nclose++] = s->release[i];
	for (i = 0; i < nclose; i++) device_release(close_these[i]);
	if (s->dump) fclose(s->dump);
	for (c = s->clients; c; c = c->next) c->station = NULL;
	flacenc_destroy(s->enc);
	rx_free(&s->rx[0]);
	rx_free(&s->rx[1]);
	af_free(s);
	free(s->oring);
	free(s->hist);
	if (s->flac_header) sbuf_unref(s->flac_header);
	pthread_mutex_destroy(&s->qm);
	pthread_cond_destroy(&s->qc);
	pthread_mutex_destroy(&s->hm);
	pthread_mutex_destroy(&s->cm);
	if (s->following) LOGI("station %.1f MHz (sending the %.1f MHz station's audio) stopped (%u s)", s->home_freq / 1e6, s->lead->home_freq / 1e6, s->seconds);
	else if (s->home_freq != s->freq) LOGI("station %.1f MHz (on %.1f MHz) stopped (%u s, %d AF switch%s)", s->home_freq / 1e6, s->freq / 1e6, s->seconds,
			s->af.switches, s->af.switches == 1 ? "" : "es");
	else LOGI("station %.1f MHz stopped (%u s, %u chunks dropped)", s->freq / 1e6, s->seconds, s->rx[0].chunk_drops + s->rx[1].chunk_drops);
	memset(s, 0, sizeof(*s));
	return active;
}

void station_add_client(struct station *s, struct client *c)
{
	char title[400];
	station_icy_title(s, title, sizeof(title));
	/* the stream header counts towards the ICY metadata interval like any other body byte */
	pthread_mutex_lock(&s->hm);
	if (s->flac_header) client_enqueue_stream(c, s->flac_header, title);
	pthread_mutex_unlock(&s->hm);
	c->station = s;
	c->synced = 0;
	pthread_mutex_lock(&s->cm);
	c->next = s->clients;
	s->clients = c;
	s->nclients++;
	if (s->nclients == 1 && s->seconds > 2) s->af.kick = 1;		/* tuned in again: an AF check soon (af_second) */
	pthread_mutex_unlock(&s->cm);
}

void station_remove_client(struct station *s, struct client *c)
{
	struct client **pp;
	pthread_mutex_lock(&s->cm);
	for (pp = &s->clients; *pp; pp = &(*pp)->next)
		if (*pp == c) { *pp = c->next; s->nclients--; break; }
	if (s->nclients == 0) s->idle_since = now_s();
	pthread_mutex_unlock(&s->cm);
	c->station = NULL;
}

void station_icy_title(struct station *s, char *out, size_t size)
{
	char *q;
	pthread_mutex_lock(&s->hm);
	if (s->text_ps[0] && s->text_rt[0]) snprintf(out, size, "%s - %s", s->text_ps, s->text_rt);
	else if (s->text_rt[0]) snprintf(out, size, "%s", s->text_rt);
	else if (s->text_ps[0]) snprintf(out, size, "%s", s->text_ps);
	else snprintf(out, size, "FM %.1f MHz", s->home_freq / 1e6);
	pthread_mutex_unlock(&s->hm);
	for (q = out; *q; q++) if (*q == '\'') *q = '`';
}

double station_latency_ms(struct station *s)
{
	struct device *d = station_device(s);
	double usb_ms = d && strncmp(d->name, "rtlsdr", 6) == 0 ? 2 * 10.67 : 0;	/* transfers in flight */
	return usb_ms + (station_rx(s)->qcount * 512 + SIDE_N + s->cfg.flac_blocksize) / 48.0;
}

void station_json(struct station *s, struct jbuf *j)
{
	struct rds_info info;
	struct station *src = s->following ? s->lead : s;		/* sharing: the reception is the lead's */
	struct rx *r = station_rx(src);
	struct device *d = r->dev;
	char pi[16];
	int i;
	float glo, ghi;
	double up = now_s() - s->started_at;
	struct client *c;

	rds_get(r->rds, &info);
	jb_obj_begin(j);
	jb_key(j, "id"); jb_int(j, s->id);
	jb_key(j, "frequency"); jb_int(j, src->freq);
	jb_key(j, "home_frequency"); jb_int(j, s->home_freq);
	jb_key(j, "device"); jb_str(j, d ? d->name : "");
	jb_key(j, "listeners"); jb_int(j, s->nclients);
	if (s->lead)
	{
		/* sends the output of the station that already received its programme (or is switching over to it) */
		jb_key(j, "shared_from_mhz"); jb_num(j, s->lead->home_freq / 1e6);
		jb_key(j, "sharing"); jb_str(j, s->following ? "on" : "switching");
	}
	if (s->nfollowers)
	{
		jb_key(j, "shared_to_mhz"); jb_arr_begin(j);
		for (i = 0; i < s->nfollowers; i++) jb_num(j, s->followers_home[i] / 1e6);
		jb_arr_end(j);
	}
	jb_key(j, "uptime_s"); jb_num(j, up);
	jb_key(j, "history_n"); jb_int(j, __atomic_load_n(&src->hist_n, __ATOMIC_ACQUIRE));	/* readings for /api/history so far */
	jb_key(j, "history_of"); jb_int(j, src->home_freq);
	jb_key(j, "history_id"); jb_int(j, src->id);				/* (the station's id: two can have the same frequency, one with af=0) */
	jb_key(j, "gain_db"); jb_num(j, agc_gain(&r->agc) / 10.0);
	jb_key(j, "agc"); jb_bool(j, r->agc.enabled);
	jb_key(j, "if_bandwidth_khz"); jb_int(j, r->chan.if_bw_khz);
	jb_key(j, "if_below_khz"); jb_int(j, r->chan.if_lo_khz);		/* the passband around the carrier: equal, or moved away from a neighbour */
	jb_key(j, "if_above_khz"); jb_int(j, r->chan.if_hi_khz);
	jb_key(j, "if_auto"); jb_bool(j, r->if_auto);
	jb_key(j, "tracking"); jb_bool(j, r->tracking);				/* the filter follows the programme (track.h) */
	if (r->chan.cancel_side) { jb_key(j, "taken_out_mhz"); jb_num(j, (r->freq + r->chan.cancel_side * 100000.0) / 1e6); }	/* a stronger neighbour removed from the signal */
	jb_key(j, "centre_tune"); jb_bool(j, d && d->src.tune_offset == 0);
	/* the tuning decision (see auto_offset_second) and the AGC's last decision by the noise */
	if (d && !d->is_file)
	{
		static const char *states[] = { "watching", "trial", "kept", "back", "off" };
		jb_key(j, "tuning"); jb_obj_begin(j);
		jb_key(j, "offset_khz"); jb_int(j, d->src.tune_offset / 1000);
		if (r->ao_tried_off) { jb_key(j, "tried_khz"); jb_int(j, r->ao_tried_off / 1000); }
		jb_key(j, "auto"); jb_str(j, states[r->ao_state < 0 || r->ao_state > 4 ? 4 : r->ao_state]);
		if (r->ao_state == AO_TRIAL || r->ao_state == AO_KEPT || r->ao_state == AO_CENTRE)
		{
			jb_key(j, "left_out_mhz"); jb_num(j, (r->freq + r->ao_nb_khz * 1000.0) / 1e6);
			jb_key(j, "left_out_db"); jb_num(j, r->ao_nb_db);
			jb_key(j, "noise_before_db"); jb_num(j, r->ao_before);
			jb_key(j, "gain_before_db"); jb_num(j, r->ao_gain_before / 10.0);
		}
		if (r->ao_state == AO_TRIAL) { jb_key(j, "trial_s"); jb_int(j, r->ao_secs); }
		if (r->ao_state == AO_KEPT || r->ao_state == AO_CENTRE)
		{
			jb_key(j, "noise_after_db"); jb_num(j, r->ao_after);
			jb_key(j, "gain_after_db"); jb_num(j, r->ao_gain_after / 10.0);
		}
		jb_obj_end(j);
	}
	if (r->agc.note[0] && r->agc.secs - r->agc.note_at < 1800)
	{
		jb_key(j, "agc_note"); jb_str(j, r->agc.note);
		jb_key(j, "agc_note_age_s"); jb_int(j, r->agc.secs - r->agc.note_at);
	}
	jb_key(j, "tuner_bw_khz"); jb_int(j, d ? (int) (d->src.tuner_bw / 1000) : 0);
	jb_key(j, "mono"); jb_bool(j, r->st.force_mono);
	jb_key(j, "if_level_db"); jb_num(j, r->if_level_db);
	jb_key(j, "envelope_ripple_percent"); jb_num(j, r->ripple_percent);
	jb_key(j, "multipath_percent"); jb_num(j, channel_if_min_half(&r->chan) >= 75 ? r->multipath_percent : -1);
	if (r->if_auto) { jb_key(j, "neighbour_khz"); jb_int(j, r->nb_khz); jb_key(j, "neighbour_db"); jb_num(j, r->nb_db); }
	/* neighbours as the whole 1.5 MHz shows them, and a coarse picture of it */
	jb_key(j, "neighbours"); jb_arr_begin(j);
	for (i = 0; i < r->nb_count && i < WIDE_NB; i++)
	{
		jb_obj_begin(j);
		jb_key(j, "mhz"); jb_num(j, (src->freq + r->nb_list[i].khz * 1000.0) / 1e6);
		jb_key(j, "khz"); jb_int(j, r->nb_list[i].khz);
		jb_key(j, "db"); jb_num(j, r->nb_list[i].db);
		jb_obj_end(j);
	}
	jb_arr_end(j);
	if (r->wide_ok)
	{
		jb_key(j, "spectrum"); jb_obj_begin(j);
		jb_key(j, "from_khz"); jb_int(j, r->wide_from_khz);
		jb_key(j, "step_khz"); jb_int(j, 6);
		jb_key(j, "db"); jb_arr_begin(j);
		for (i = 0; i < WIDE_SHOW; i++) jb_int(j, r->wide_db[i]);
		jb_arr_end(j);
		jb_obj_end(j);
	}
	jb_key(j, "pilot_db"); jb_num(j, r->st.p19_db - r->st.n62_db);
	jb_key(j, "noise_db"); jb_num(j, r->st.n62_db);
	jb_key(j, "blend_noise_db"); jb_num(j, r->st.blend_db);
	jb_key(j, "noise_62k_db"); jb_num(j, r->st.n62_raw_db);
	jb_key(j, "noise_21k_db"); jb_num(j, r->st.n21_raw_db);
	stereo_now(&r->st, &glo, &ghi);
	jb_key(j, "smart_stereo"); jb_int(j, src->smart);			/* by frequency and moment (side.h): 0 off, 1 on, 2 more stereo */
	jb_key(j, "stereo_percent"); jb_num(j, 100.0 * (src->smart && r->st.blend_enabled ? (glo + ghi) / 2 : r->st.hiblend ? r->st.gain : glo));	/* blend position; with the flat blend the L-R gain */
	jb_key(j, "hiblend"); jb_bool(j, r->st.hiblend || (src->smart && r->st.blend_enabled));
	jb_key(j, "blend_start_db"); jb_num(j, r->st.stereo_db);
	jb_key(j, "stereo_low_percent"); jb_num(j, 100.0 * glo);
	jb_key(j, "stereo_high_percent"); jb_num(j, 100.0 * ghi);
	jb_key(j, "dsp_cpu_percent"); jb_num(j, s->cpu_percent);
	jb_key(j, "chunk_queue"); jb_int(j, r->qcount);
	jb_key(j, "chunk_drops"); jb_int(j, src->rx[0].chunk_drops + src->rx[1].chunk_drops);
	jb_key(j, "latency_ms_estimate"); jb_num(j, station_latency_ms(src));
	jb_key(j, "flac_kbps"); jb_num(j, up > 0 ? 8.0 * s->flac_bytes / up / 1000.0 : 0);
	jb_key(j, "rds"); jb_obj_begin(j);
	jb_key(j, "synced"); jb_bool(j, info.synced);
	/* after a change of frequency the programme's PI and texts are shown until the new one has sent its own */
	pthread_mutex_lock(&s->hm);
	{
		int same = !info.pi || info.pi == s->text_pi;
		snprintf(pi, sizeof(pi), "%04X", info.pi ? info.pi : s->text_pi);
		jb_key(j, "pi"); jb_str(j, info.pi || s->text_pi ? pi : "");
		jb_key(j, "ps"); jb_str(j, info.ps[0] ? info.ps : (same ? s->text_ps : ""));
		jb_key(j, "radiotext"); jb_str(j, info.rt[0] ? info.rt : (same ? s->text_rt : ""));
	}
	pthread_mutex_unlock(&s->hm);
	jb_key(j, "pty"); jb_int(j, info.pty);
	jb_key(j, "pty_name"); jb_str(j, rds_pty_name(info.pty));
	jb_key(j, "tp"); jb_int(j, info.tp);
	jb_key(j, "ta"); jb_int(j, info.ta);
	jb_key(j, "blocks_ok"); jb_int(j, info.blocks_ok);
	jb_key(j, "blocks_bad"); jb_int(j, info.blocks_bad);
	jb_key(j, "blocks_corrected"); jb_int(j, info.blocks_corrected);
	if (info.ecc >= 0) { snprintf(pi, sizeof(pi), "%02X", info.ecc); jb_key(j, "ecc"); jb_str(j, pi); }
	jb_key(j, "country"); jb_str(j, info.pi ? rds_country(info.pi, info.ecc) : "");
	jb_key(j, "ptyn"); jb_str(j, info.ptyn);
	jb_key(j, "af_mhz"); jb_arr_begin(j);
	for (i = 0; i < info.af_count; i++) jb_num(j, info.af_khz[i] / 1000.0);
	jb_arr_end(j);
	if (info.ct_valid)
	{
		char ct[48];
		struct timespec now;
		clock_gettime(CLOCK_MONOTONIC, &now);
		snprintf(ct, sizeof(ct), "%04d-%02d-%02dT%02d:%02d%c%02d:%02d", info.ct_year, info.ct_month, info.ct_day, info.ct_hour, info.ct_min,
				info.ct_offset_min < 0 ? '-' : '+', abs(info.ct_offset_min) / 60, abs(info.ct_offset_min) % 60);
		jb_key(j, "clock"); jb_str(j, ct);
		jb_key(j, "clock_age_s"); jb_num(j, now.tv_sec + now.tv_nsec * 1e-9 - info.ct_received_at);
	}
	jb_key(j, "groups"); jb_obj_begin(j);
	for (i = 0; i < 16; i++)
	{
		if (info.group_count[i][0]) { snprintf(pi, sizeof(pi), "%dA", i); jb_key(j, pi); jb_int(j, (int) info.group_count[i][0]); }
		if (info.group_count[i][1]) { snprintf(pi, sizeof(pi), "%dB", i); jb_key(j, pi); jb_int(j, (int) info.group_count[i][1]); }
	}
	jb_obj_end(j);
	jb_obj_end(j);
	jb_key(j, "af"); af_json(src, j);
	jb_key(j, "clients"); jb_arr_begin(j);
	pthread_mutex_lock(&s->cm);
	for (c = s->clients; c; c = c->next)
	{
		jb_obj_begin(j);
		jb_key(j, "peer"); jb_str(j, c->peer);
		jb_key(j, "icy"); jb_bool(j, c->wants_icy);
		jb_key(j, "queued_bytes"); jb_int(j, (long long) c->queued);
		jb_key(j, "sent_bytes"); jb_int(j, (long long) c->sent_bytes);
		jb_key(j, "connected_s"); jb_num(j, now_s() - c->connected_at);
		if (c->rec_id[0]) { jb_key(j, "rec"); jb_str(j, c->rec_id); }
		if (c->end_at > 0) { jb_key(j, "ends_in_s"); jb_num(j, c->end_at - now_s()); }
		jb_obj_end(j);
	}
	pthread_mutex_unlock(&s->cm);
	jb_arr_end(j);
	jb_obj_end(j);
}
