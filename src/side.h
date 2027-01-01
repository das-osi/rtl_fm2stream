/*
 * Stereo by frequency and moment: L-R carries about 20 dB more noise than L+R, so the blend turns all of it down when the
 * reception gets worse, programme and noise alike. Here every 94 Hz of it are looked at 187 times a second: what
 * stands out of the noise stays, what does not goes to mono. The sum is not touched.
 *
 * How much noise there is comes from the same place in the MPX: L-R is modulated on the sine of 38 kHz, so the cosine
 * has no programme, only noise, of the same strength and at the same moment, whatever makes it (the
 * receiver, a neighbour's splatter, echoes).
 *
 * The gain is the decision-directed Wiener rule (Ephraim and Malah), whose slowly moving estimate of the programme
 * keeps single bins from popping up ("musical noise").
 */
#ifndef SIDE_H
#define SIDE_H

#define SIDE_N		512				/* frames per block, 10.7 ms at 48 kHz: also the delay */
#define SIDE_HOP	256
#define SIDE_BINS	(SIDE_N / 2 + 1)

struct side
{
	float win[SIDE_N];
	float over, floor;							/* the noise is taken this much stronger; the lowest gain */
	float sum[SIDE_N], old[SIDE_N];				/* rings: L+R and the blended L-R, for the delay */
	float dif[SIDE_N], quad[SIDE_N];			/* L-R as received, and its quadrature */
	float out[SIDE_N];							/* overlap-add */
	float noise[SIDE_BINS];						/* noise power by bin, smoothed */
	float power[SIDE_BINS];						/* the programme's power in the last block, as estimated */
	int pos;									/* frames so far, mod SIDE_N */
	int blocks;									/* blocks since it is on, up to 1000 */
	float mix;									/* 0: the blended L-R, 1: this one */
	float cap, cap_to;							/* gain for all of it: where there is no pilot, or too bad a reception */
	float kept[2], all[2];						/* programme in L-R below and above 2 kHz: power kept, power there was (and a little of the noise) */
};

void side_init(struct side *s);
void side_strength(struct side *s, int strength);		/* 1, or 2: more stereo, more noise */
/* n frames: sum and old (the blended L-R) in place, SIDE_N frames late; dif and quad: L-R as received and its quadrature */
void side_process(struct side *s, float *sum, float *old, const float *dif, const float *quad, int n, int on);
/* how much of the programme's L-R is kept (amplitude, 0..1) below and above 2 kHz */
void side_kept(const struct side *s, float *lo, float *hi);
#endif
