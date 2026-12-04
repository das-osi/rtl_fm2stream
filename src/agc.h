/*
 * software AGC: steps the tuner gain down on ADC clipping, up on headroom; and since a strong station
 * outside the samples (or outside what the histogram can show) can overload the tuner and converter
 * well before anything clips, it judges by the demodulated noise too: a step up that makes it worse
 * is taken back, and every couple of minutes a step down is tried and kept if the noise improves.
 */
#ifndef AGC_H
#define AGC_H
#include <stdint.h>
#include <stddef.h>
#include "source.h"

struct agc
{
	struct source *src;
	int enabled;
	int index;				/* current entry in src->gains */
	int hold;				/* chunks to wait after a change */
	int quiet;				/* chunks with low peak */
	uint32_t hist[256];
	int chunks;
	int max_gain;			/* tenths of dB */
	/* quality feedback: a step up that makes the demodulated noise worse (front-end overload by other
	 * strong signals, which the ADC histogram cannot see) is taken back */
	float noise_db;			/* latest reading */
	float nh[4];			/* the last readings, once a second (judged on the mean of three) */
	int nn;
	float noise_ref;		/* mean before the last step up / the probe step down */
	int check_in;			/* seconds until that step up is judged, 0 = none pending */
	int up_blocked;			/* seconds during which no further step up is tried */
	int probe_in;			/* seconds until the next step down is tried */
	int down_check;			/* seconds until the probe step down is judged, 0 = none pending */
	int clip_quiet;			/* seconds without clipping */
	unsigned clips;			/* steps down for clipping so far */
	int secs;				/* agc_quality() calls so far: the AGC's clock */
	char note[96];			/* the last decision by the noise (for the status), "" = none */
	int note_at;			/* ... at secs */
	int quiet_log;			/* gain changes at debug level (an AF check's spare stick) */
};

void agc_init(struct agc *a, struct source *src, int enabled, int start_tenth_db, int max_tenth_db, int quiet);
void agc_step(struct agc *a, int steps, const char *why);		/* change the gain by whole steps, e.g. -3 */
void agc_set(struct agc *a, int index, const char *why);		/* to an entry of the gain table */
void agc_retuned(struct agc *a);
void agc_process(struct agc *a, const uint8_t *iq, size_t len);
int agc_gain(const struct agc *a);		/* tenths of dB */
/* once a second: the demodulated noise estimate (dB, as the blend sees it) */
void agc_quality(struct agc *a, float noise_db);
#endif
