/*
 * FM discriminator: complex baseband at CHAN_RATE (384 kHz) -> MPX at
 * MPX_RATE (192 kHz).
 *
 * The MPX is expressed in radians per 192 kHz sample, so 75 kHz deviation is
 * 2.454; the stereo decoder, blend and RDS code are calibrated in these units.
 *
 * A phase-difference discriminator averages the frequency over one sample, a
 * sinc(f/384 kHz) roll-off: -0.14 dB at the 38 kHz stereo subcarrier, which
 * alone would cap the stereo separation at 42 dB. The decimation filter
 * therefore includes a 3-tap inverse-sinc equaliser (error < 0.01 dB to
 * 60 kHz); it is flat to 65 kHz (RDS at 57 kHz, noise probe at 62 kHz) and
 * -50 dB above 95 kHz.
 */
#ifndef DEMOD_H
#define DEMOD_H
#include "channel.h"

#define MPX_DECIM		2
#define MPX_RATE		(CHAN_RATE / MPX_DECIM)		/* 192000 */
#define MPX_MAX_OUT		(CHAN_MAX_OUT / MPX_DECIM)
#define MPX_DECIM_TAPS	52						/* 48-tap low-pass * 3-tap equaliser, padded */

struct demod
{
	float prev_re, prev_im;
	float h[MPX_DECIM_TAPS];
	float buf[CHAN_MAX_OUT + MPX_DECIM_TAPS];		/* history + the discriminator output of this call */
};

void demod_init(struct demod *d);
/* returns the number of MPX samples written (n / MPX_DECIM) */
int demod_process(struct demod *d, const float *re, const float *im, int n, float *mpx);
#endif
