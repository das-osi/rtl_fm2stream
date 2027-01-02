/*
 * Stereo by frequency and moment: L-R carries about 20 dB more noise than L+R. Turning it down as a whole when the
 * reception gets worse takes programme and noise alike (the blend until 2027-01-02). Here every 47 Hz of it are looked
 * at 94 times a second: what stands out of the noise stays, what does not goes to mono. The sum is not touched.
 *
 * How much noise there is comes from the same place in the MPX: L-R is modulated on the sine of 38 kHz, so the cosine
 * has no programme, only noise, of the same strength and at the same moment, whatever makes it (the
 * receiver, a neighbour's splatter, echoes).
 *
 * The gain is the decision-directed Wiener rule (Ephraim and Malah), whose slowly moving estimate of the programme
 * keeps single bins from popping up ("musical noise"). That makes it late where something starts. L+R is not: it has
 * 20 dB less noise, so its power now, times the ratio of both over the last half second, is what to expect in L-R.
 */
#ifndef SIDE_H
#define SIDE_H

#define SIDE_N		1024			/* frames per block, 21.3 ms at 48 kHz: also the delay */
#define SIDE_HOP	(SIDE_N / 2)
#define SIDE_BINS	(SIDE_N / 2 + 1)

struct side
{
	float win[SIDE_N];
	float sum[SIDE_N];							/* ring: L+R, for the delay */
	float dif[SIDE_N], quad[SIDE_N];			/* L-R as received, and its quadrature */
	float out[SIDE_N];							/* overlap-add */
	float noise[SIDE_BINS];						/* noise power by bin: its shape, learnt slowly (how strong it is comes from each block) */
	float power[SIDE_BINS];						/* the programme's power in the last block, as estimated */
	float side_avg[SIDE_BINS], mid_avg[SIDE_BINS];	/* power of L-R beyond its noise, and of L+R, half a second */
	float side_now[SIDE_BINS], mid_now[SIDE_BINS];	/* the same over 50 ms */
	int pos;									/* frames so far, mod SIDE_N */
	int blocks;									/* blocks so far, up to 1000 */
	float cap, cap_to;							/* gain for all of it: where there is no pilot, or too bad a reception */
	float kept[2], all[2];						/* programme in L-R below and above 2 kHz: power kept, power there was (and a little of the noise) */
};

void side_init(struct side *s);
/* n frames: sum (L+R) and dif (L-R) in place, SIDE_N frames late; quad: the quadrature of L-R. on = 0: all of L-R stays, just as late */
void side_process(struct side *s, float *sum, float *dif, const float *quad, int n, int on);
/* how much of the programme's L-R is kept (amplitude, 0..1) below and above 2 kHz */
void side_kept(const struct side *s, float *lo, float *hi);
#endif
