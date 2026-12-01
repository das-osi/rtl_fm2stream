/* software AGC: steps the tuner gain down on ADC clipping, up on headroom */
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
};

void agc_init(struct agc *a, struct source *src, int enabled, int start_tenth_db, int max_tenth_db);
void agc_retuned(struct agc *a);
void agc_process(struct agc *a, const uint8_t *iq, size_t len);
int agc_gain(const struct agc *a);		/* tenths of dB */
#endif
