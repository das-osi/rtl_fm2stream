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
	/* quality feedback: a step up that makes the demodulated noise worse (front-end overload by other
	 * strong signals, which the ADC histogram cannot see) is taken back */
	float noise_db;			/* latest reading */
	float noise_ref;		/* reading when the last step up was made */
	int check_in;			/* seconds until that step is judged, 0 = none pending */
	int up_blocked;			/* seconds during which no further step up is tried */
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
