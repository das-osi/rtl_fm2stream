/*
 * Stereo decoder: MPX (rad/sample at 192 kHz) -> L/R at 48 kHz, de-emphasised,
 * as floats in -1..1. The 38 kHz subcarrier is regenerated from the pilot (narrow
 * resonator, phase doubled); what of L-R does not stand out of its noise goes to mono (side.h).
 */
#ifndef STEREO_H
#define STEREO_H
#include "side.h"

#define ST_IN_RATE		192000		/* = MPX_RATE */
#define ST_OUT_RATE		48000
#define ST_DECIM		4
#define ST_TAPS			192		/* 16.6 kHz low-pass at 192 kHz: flat to 15 kHz, pilot -59 dB */
#define ST_MAX_IN		4096

struct cplx2 { float re, im; };

/* quality by the noise reading: full from ST_GOOD_DB down, none from ST_POOR_DB up (see stereo_init) */
#define ST_GOOD_DB		-45.0f
#define ST_POOR_DB		-33.0f
/* up to this noise reading all of L-R that stands out of the noise stays, here it has gone to mono as a whole: about where the pilot gets lost as well */
#define ST_FULL_DB		-26.0f
#define ST_MONO_DB		-23.0f

struct stereo
{
	float lpf_h[ST_TAPS];
	/* pilot and noise resonators (phasor, local oscillator step, three one-pole stages) */
	struct cplx2 z19, w19, y19[3], z62, w62, y62[3], z21, w21, y21[3];
	float a19, a62, a21;
	double p19_acc, n62_acc, n21_acc;
	float n62_raw_db, n21_raw_db;	/* the two probes of the last block, for the status */
	float n21_db;					/* 21 kHz probe on the 62 kHz scale, smoothed ~0.4 s: steady across IF changes, for the AGC */
	float block_db;					/* noise reading of the last block before the 3 s floor (the lower probe) */
	unsigned blocks;				/* blocks (85 ms) evaluated so far */
	int acc_n;
	float p19_db, n62_db;
	float n62_hist[36];				/* last 36 block readings (3 s): the floor is their minimum */
	int n62_pos;
	int warm, pilot;
	float gain;						/* quality of the reception as stereo goes, 1 at ST_GOOD_DB to 0 at ST_POOR_DB, linear in dB: AF following and the filter near the threshold go by it */
	/* delay lines for the sum and difference low-pass filters */
	float sum_buf[ST_MAX_IN + ST_TAPS];
	float dif_buf[ST_MAX_IN + ST_TAPS];
	float quad_buf[ST_MAX_IN + ST_TAPS];	/* the quadrature of L-R: noise only (side.h) */
	int decim_phase;
	/* the same MPX with less noise, for the sum only (track.h), set by the station before each call: NULL = none; faded in and out over a block */
	const float *sum_mpx;
	float sum_mix, sum_to;
	/* de-emphasis */
	float de_p, de_z, de_g, de_l, de_r, de_xl, de_xr;	/* de-emphasis: pole, zero, gain, outputs, last inputs */
	float out_scale;
	/* settings and readings */
	int blend_enabled;				/* 0: full stereo whatever the noise */
	struct side side;				/* L-R by frequency and moment */
	int force_mono;					/* set while the IF filter cuts the stereo subcarrier (narrow IF) */
	int use_62k;					/* the 62 kHz probe is inside the IF passband (IF >= 150 kHz) */
	float multipath;				/* modulation-correlated envelope ripple in %, set by the station (multipath_feed) */
	float neighbour_db;				/* the noise reading a neighbour 100 kHz away is worth in L-R, set by the station; -99 = none */
	float blend_db;					/* n62_db and that together: what the quality goes by */
};

void stereo_init(struct stereo *s, int deemphasis_us);		/* 50 (Europe) or 75 (Americas, South Korea) */
/* returns the number of stereo frames written to out (interleaved L,R floats) */
int stereo_process(struct stereo *s, const float *mpx, int n, float *out);
/* the gains of L-R at the moment, below and above 2 kHz */
void stereo_now(const struct stereo *s, float *lo, float *hi);
#endif
