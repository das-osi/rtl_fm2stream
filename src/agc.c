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

static void apply(struct agc *a, int index, const char *why)
{
	if (index < 0) index = 0;
	if (index >= a->src->gain_count) index = a->src->gain_count - 1;
	while (index > 0 && a->src->gains[index] > a->max_gain) index--;
	if (index == a->index) return;
	if (a->quiet_log) LOGD("%s: gain %.1f -> %.1f dB (%s)", a->src->name, a->src->gains[a->index] / 10.0, a->src->gains[index] / 10.0, why);
	else LOGI("%s: gain %.1f -> %.1f dB (%s)", a->src->name, a->src->gains[a->index] / 10.0, a->src->gains[index] / 10.0, why);
	a->index = index;
	a->src->ops->set_gain(a->src, a->src->gains[index]);
	a->hold = HOLD_CHUNKS;
	a->quiet = 0;
}

void agc_init(struct agc *a, struct source *src, int enabled, int start_tenth_db, int max_tenth_db, int quiet)
{
	int i, best = 0;
	memset(a, 0, sizeof(*a));
	a->src = src;
	a->max_gain = max_tenth_db;
	a->quiet_log = quiet;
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

void agc_retuned(struct agc *a) { a->hold = HOLD_CHUNKS / 2; a->quiet = 0; }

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
	}
	else if (peak < PEAK_UP)
	{
		a->quiet += JUDGE_CHUNKS;
		if (a->quiet >= UP_CHUNKS && !a->up_blocked && !a->check_in)	/* one step at a time: the last one must be judged first */
		{
			snprintf(why, sizeof(why), "peak %d/128", peak);
			a->noise_ref = a->noise_db;
			a->check_in = 4;
			apply(a, a->index + 1, why);
			a->quiet = 0;
		}
	}
	else a->quiet = 0;
}

int agc_gain(const struct agc *a) { return a->src->gain_count ? a->src->gains[a->index] : 0; }

void agc_quality(struct agc *a, float noise_db)
{
	a->noise_db = noise_db;
	if (a->up_blocked > 0) a->up_blocked--;
	if (a->check_in > 0 && --a->check_in == 0 && noise_db > a->noise_ref + 2.0f)
	{
		char why[64];
		snprintf(why, sizeof(why), "noise %.1f -> %.1f dB after the step up, overload", a->noise_ref, noise_db);
		apply(a, a->index - 1, why);
		a->up_blocked = 60;
	}
}
