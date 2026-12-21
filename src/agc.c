#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "agc.h"
#include "log.h"

#define JUDGE_CHUNKS	8		/* 85 ms of samples per decision */
#define HOLD_CHUNKS		140		/* 1.5 s: USB buffers plus margin */
#define UP_CHUNKS		188		/* 2 s of headroom before a step up */
#define CLIP_DOWN		0.0005	/* fraction of samples at the rails */
#define PEAK_UP			64		/* of 128: ~6 dB headroom */
#define UP_WORSE_DB		1.0f	/* a step up that makes the noise this much worse is taken back */
#define DOWN_BETTER_DB	0.7f	/* a step down that makes it this much better is kept */
#define PROBE_S			120		/* a step down is tried this often (after the first minute) */
#define PROBE_AGAIN_S	15		/* ... and soon again after one that was kept: maybe the next helps too */
#define PROBE_KEPT_S	600		/* no step up for this long after a kept one */

static void apply_log(struct agc *a, int index, const char *why, int debug)
{
	if (index < 0) index = 0;
	if (index >= a->src->gain_count) index = a->src->gain_count - 1;
	while (index > 0 && a->src->gains[index] > a->max_gain) index--;
	if (index == a->index) return;
	if (a->quiet_log || debug) LOGD("%s: gain %.1f -> %.1f dB (%s)", a->src->name, a->src->gains[a->index] / 10.0, a->src->gains[index] / 10.0, why);
	else LOGI("%s: gain %.1f -> %.1f dB (%s)", a->src->name, a->src->gains[a->index] / 10.0, a->src->gains[index] / 10.0, why);
	a->index = index;
	a->src->ops->set_gain(a->src, a->src->gains[index]);
	a->hold = HOLD_CHUNKS;
	a->quiet = 0;
}

static void apply(struct agc *a, int index, const char *why) { apply_log(a, index, why, 0); }
static float noise_mean(const struct agc *a);

void agc_init(struct agc *a, struct source *src, int enabled, int start_tenth_db, int max_tenth_db, int quiet)
{
	int i, best = 0;
	memset(a, 0, sizeof(*a));
	a->src = src;
	a->max_gain = max_tenth_db;
	a->quiet_log = quiet;
	a->probe_in = 60;
	if (src->gain_count < 1) return;
	for (i = 0; i < src->gain_count; i++)
		if (abs(src->gains[i] - start_tenth_db) < abs(src->gains[best] - start_tenth_db)) best = i;
	a->index = best;
	src->ops->set_gain(src, src->gains[best]);
	a->enabled = enabled && src->gain_count >= 2;
	if (quiet) LOGD("%s: gain %.1f dB%s", src->name, src->gains[best] / 10.0, a->enabled ? ", software AGC" : "");
	else LOGI("%s: gain %.1f dB%s", src->name, src->gains[best] / 10.0, a->enabled ? ", software AGC" : "");
}

void agc_step(struct agc *a, int steps, const char *why) { if (a->src->gain_count) apply(a, a->index + steps, why); }
void agc_set(struct agc *a, int index, const char *why) { if (a->src->gain_count) apply(a, index, why); }

/* another frequency (or tuning): the noise readings so far belong to the old one */
void agc_retuned(struct agc *a)
{
	a->hold = HOLD_CHUNKS / 2;
	a->quiet = 0;
	a->nn = 0;
	a->check_in = a->down_check = 0;
	if (a->probe_in < 30) a->probe_in = 30;		/* (also ends a probe that was out) */
}

/* is there a higher gain that may be used? */
static int can_step_up(const struct agc *a) { return a->index + 1 < a->src->gain_count && a->src->gains[a->index + 1] <= a->max_gain; }

void agc_process(struct agc *a, const uint8_t *iq, size_t len)
{
	size_t i;
	uint32_t total, rails;
	int lo, hi, peak;
	double clip;
	char why[64];

	if (!a->enabled) return;
	for (i = 0; i < len; i++) a->hist[iq[i]]++;
	if (++a->chunks < JUDGE_CHUNKS) return;
	a->chunks = 0;

	total = 0;
	for (i = 0; i < 256; i++) total += a->hist[i];
	rails = a->hist[0] + a->hist[255];
	for (lo = 0; lo < 255 && !a->hist[lo]; lo++);
	for (hi = 255; hi > 0 && !a->hist[hi]; hi--);
	memset(a->hist, 0, sizeof(a->hist));
	peak = (hi - 127) > (128 - lo) ? (hi - 127) : (128 - lo);
	clip = total ? (double) rails / total : 0;

	if (a->hold > 0) { a->hold -= JUDGE_CHUNKS; return; }

	if (clip > CLIP_DOWN)
	{
		int step = clip > 0.05 ? 3 : (clip > 0.005 ? 2 : 1);
		snprintf(why, sizeof(why), "%.2f%% clipping", 100 * clip);
		apply(a, a->index - step, why);
		a->clip_quiet = 0;
		a->clips++;
		if (a->probe_in < 0) { a->down_check = 0; a->probe_in = PROBE_S; }	/* a probe in progress is moot */
	}
	else if (peak < PEAK_UP)
	{
		/* one step at a time: the last one must be judged first. At the highest gain there is no step, and so
		   nothing to judge (else a station fading by 1 dB there had a step taken back that was never made) */
		if (a->quiet < UP_CHUNKS) a->quiet += JUDGE_CHUNKS;
		if (a->quiet >= UP_CHUNKS && !a->up_blocked && !a->check_in && !a->down_check && can_step_up(a))
		{
			snprintf(why, sizeof(why), "peak %d/128", peak);
			a->noise_ref = noise_mean(a);
			a->check_in = 4;
			apply(a, a->index + 1, why);
			a->quiet = 0;
		}
	}
	else a->quiet = 0;
}

int agc_gain(const struct agc *a) { return a->src->gain_count ? a->src->gains[a->index] : 0; }

/* the mean of the last three readings (fewer at the start) */
static float noise_mean(const struct agc *a)
{
	int i, n = a->nn < 3 ? a->nn : 3;
	float sum = 0;
	for (i = 0; i < n; i++) sum += a->nh[(a->nn - 1 - i) % 4];
	return n ? sum / (float) n : a->noise_db;
}

void agc_quality(struct agc *a, float noise_db)
{
	char why[96];
	float now;
	a->noise_db = noise_db;
	a->nh[a->nn % 4] = noise_db;
	a->nn++;
	a->secs++;
	a->clip_quiet++;
	if (!a->enabled || a->src->gain_count < 2) return;
	if (a->up_blocked > 0) a->up_blocked--;
	now = noise_mean(a);
	/* the last step up, judged after 4 s (the mean of seconds 2..4 after it) */
	if (a->check_in > 0 && --a->check_in == 0 && now > a->noise_ref + UP_WORSE_DB)
	{
		snprintf(why, sizeof(why), "noise %.1f -> %.1f dB after the step up: overload", a->noise_ref, now);
		apply(a, a->index - 1, why);
		snprintf(a->note, sizeof(a->note), "a step up made the noise worse (%.1f -> %.1f dB): taken back", a->noise_ref, now);
		a->note_at = a->secs;
		a->up_blocked = 120;
	}
	/* the probe step down, judged the same way (nothing else meanwhile) */
	if (a->down_check > 0 && --a->down_check > 0) return;
	if (a->down_check == 0 && a->nn > 0 && a->noise_ref != 0 && a->probe_in < 0)
	{
		if (now < a->noise_ref - DOWN_BETTER_DB)
		{
			snprintf(why, sizeof(why), "noise %.1f -> %.1f dB one step down: overload, kept", a->noise_ref, now);
			LOGI("%s: %s", a->src->name, why);
			snprintf(a->note, sizeof(a->note), "held down against overload (one step down: noise %.1f -> %.1f dB)", a->noise_ref, now);
			a->note_at = a->secs;
			a->up_blocked = PROBE_KEPT_S;
			a->probe_in = PROBE_AGAIN_S;
		}
		else
		{
			snprintf(why, sizeof(why), "probe: noise %.1f -> %.1f dB one step down, back", a->noise_ref, now);
			apply_log(a, a->index + 1, why, 1);
			a->probe_in = PROBE_S;
		}
		return;
	}
	/* now and then one step down, to see whether the tuner or converter is overloaded by something
	   the clipping does not show: not while a step is being judged or something clipped lately */
	if (a->probe_in > 0) a->probe_in--;
	if (!a->probe_in && !a->check_in && a->hold <= 0 && a->clip_quiet >= 10 && a->index > 0 && a->nn >= 3)
	{
		a->noise_ref = now;
		a->down_check = 4;
		a->probe_in = -1;					/* a probe step is out: judged when down_check runs out */
		apply_log(a, a->index - 1, "probe: one step down, overload?", 1);
	}
}
