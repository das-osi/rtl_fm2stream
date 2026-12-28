/*
 * Taking out a stronger station 100 kHz away. Its sidebands lie across the wanted station's, so no filter
 * separates the two; but an FM transmitter sends a constant envelope, so its signal is known once its phase
 * is: a band-pass around it and a limiter give the phase, five complex taps (least squares, block by block) turn
 * that into what arrives, with its level, the echoes of the way and the receiver's own filters, and the
 * difference is the rest of the band. What is left of the wanted station in the limiter's input spoils the phase, so
 * it is done three times, each time with the station as found so far taken out first (its envelope limited, too).
 */
#ifndef CANCEL_H
#define CANCEL_H
#include "fir.h"

#define CN_MID_HZ	50000		/* the middle between the two is at DC in the input: the station at -+50 kHz, the neighbour at +-50 */
#define CN_STAGES	3
#define CN_DELAY	FIR_SYM_DELAY
#define CN_FIT		5			/* the taps from the limiter's output to what arrives, the middle one at its place */
#define CN_HIST		64
#define CN_MAX		4096		/* samples per call at most (CHAN_MAX_OUT) */
#define CN_ROT		192			/* 50 kHz at 384 kHz repeats after 192 samples */
#define CN_LATENCY	((CN_STAGES - 1) * (2 * CN_DELAY + CN_FIT / 2) + CN_DELAY + CN_FIT / 2)		/* samples, 121 */

struct cancel_stage
{
	float z_re[CN_HIST + CN_MAX], z_im[CN_HIST + CN_MAX];		/* the input, the neighbour at DC */
	float t_re[CN_HIST + CN_MAX], t_im[CN_HIST + CN_MAX];		/* the same without the station as found by the stage before */
	float l_re[CN_HIST + CN_MAX], l_im[CN_HIST + CN_MAX];		/* the limiter's output */
	float e_re[CN_HIST + CN_MAX], e_im[CN_HIST + CN_MAX];		/* the rest, the station at DC */
	double r_re[CN_FIT], r_im[CN_FIT], p_re[CN_FIT], p_im[CN_FIT];		/* the sums for the fit, fading */
	float power;												/* the station's, smoothed: its envelope's limit */
};

struct cancel
{
	int side;								/* the neighbour is above (1) or below (-1) the station */
	int started, phase;
	float h_first[CN_DELAY + 1], h_later[CN_DELAY + 1], h_station[CN_DELAY + 1];
	float rot_re[CN_ROT + CN_MAX + CN_HIST], rot_im[CN_ROT + CN_MAX + CN_HIST];		/* e^(j 2 pi 50 kHz t) */
	float rot2_re[CN_ROT + CN_MAX + CN_HIST], rot2_im[CN_ROT + CN_MAX + CN_HIST];	/* the same for 100 kHz */
	struct cancel_stage s[CN_STAGES];
};

void cancel_init(struct cancel *c, int side);
/* n samples at 384 kHz, the middle between the two at DC; gives the rest with the station at DC, CN_LATENCY samples late */
void cancel_process(struct cancel *c, float *re, float *im, int n);
#endif
