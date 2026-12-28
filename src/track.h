/*
 * A filter that follows the programme, for stations near the FM threshold: the signal is turned back by the
 * modulation as the discriminator sees it (its slow part, some 8 kHz), which leaves it within a few kHz of the carrier's
 * place, goes through +-40 kHz there and is turned forth again. A filter that stands still has to pass +-75 kHz
 * for the same peaks. Less noise in front of the discriminator, that is fewer clicks: with real stations 4..5 dB of
 * programme over noise where the carrier is 3..5 dB above the noise (in 200 kHz), nothing from 8 dB on. It cuts
 * the stereo subcarrier and RDS, so it is for the sum only; both, and the noise probes, go on with the signal as it was.
 */
#ifndef TRACK_H
#define TRACK_H
#include "channel.h"

#define TRACK_HIST	64

struct track
{
	float follow[24], pass[24];		/* half of the two symmetric filters (FIR_SYM), the middle tap last */
	/* history of the previous call in front of the new samples: the signal, its frequency, the signal turned back, the turning */
	float in_re[TRACK_HIST + CHAN_MAX_OUT], in_im[TRACK_HIST + CHAN_MAX_OUT];
	float freq[TRACK_HIST + CHAN_MAX_OUT];
	float back_re[TRACK_HIST + CHAN_MAX_OUT], back_im[TRACK_HIST + CHAN_MAX_OUT];
	float rot_re[TRACK_HIST + CHAN_MAX_OUT], rot_im[TRACK_HIST + CHAN_MAX_OUT];
	double phase;
};

void track_init(struct track *t);
/* n samples at CHAN_RATE from re/im to out_re/out_im, 46 samples (0.12 ms) late */
void track_process(struct track *t, const float *re, const float *im, int n, float *out_re, float *out_im);
#endif
