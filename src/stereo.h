/*
 * Stereo decoder with blend: MPX (rad/sample at 192 kHz) -> L/R at 48 kHz, de-emphasised,
 * as floats in -1..1. The 38 kHz subcarrier is regenerated from the pilot (narrow
 * resonator, phase doubled); the stereo blend scales L-R by the signal quality.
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

#define ST_SPLIT_TAPS	33		/* odd: 2 kHz low-pass at 48 kHz for the frequency-dependent blend */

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
	float gain, gain_prev, target;
	int hiblend;					/* blend the highs of L-R to mono first */
	float split_h[ST_SPLIT_TAPS], split_d[2 * ST_SPLIT_TAPS], split_l[ST_SPLIT_TAPS];
	int split_pos;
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
	int blend_enabled;
	int smart;						/* stereo by frequency and moment (side.h): 0 off (the blend), 1 on, 2 more stereo */
	int smart_set;					/* what side is set up for */
	struct side side;
	int force_mono;					/* set while the IF filter cuts the stereo subcarrier (narrow IF) */
	int use_62k;					/* the 62 kHz probe is inside the IF passband (IF >= 150 kHz) */
	float multipath;				/* modulation-correlated envelope ripple in %, set by the station (multipath_feed) */
	float neighbour_db;				/* the noise reading a neighbour 100 kHz away is worth in L-R, set by the station; -99 = none */
	float blend_db;					/* n62_db and that together: what the blend goes by */
	/* blend thresholds on the noise reading: full stereo below stereo_db; with the frequency-dependent
	 * blend the highs of L-R are gone at hi_mono_db and the lows at mono_db, with the flat blend all of
	 * it at flat_mono_db. The blend position (gain) runs linearly in dB from 1 at stereo_db to 0 at mono_db. */
	float stereo_db, hi_mono_db, mono_db, flat_mono_db;
};

void stereo_init(struct stereo *s, int deemphasis_us);		/* 50 (Europe) or 75 (Americas, South Korea) */
/* returns the number of stereo frames written to out (interleaved L,R floats) */
int stereo_process(struct stereo *s, const float *mpx, int n, float *out);
/* the gains of L-R at the moment, below and above 2 kHz */
void stereo_now(const struct stereo *s, float *lo, float *hi);
/* moves the blend curve so that full stereo ends at noise reading db (default -45); the rest keeps its spacing */
void stereo_set_blend_start(struct stereo *s, float db);
/* L-R gains of the low and the high band at blend position p */
static inline void stereo_gains(const struct stereo *s, float p, float *lo, float *hi)
{
	float n = s->mono_db - p * (s->mono_db - s->stereo_db);		/* the noise reading this position stands for */
	float l, h;
	if (s->hiblend)
	{
		h = (s->hi_mono_db - n) / (s->hi_mono_db - s->stereo_db);
		l = (s->mono_db - n) / (s->mono_db - s->hi_mono_db);
	}
	else l = h = (s->flat_mono_db - n) / (s->flat_mono_db - s->stereo_db);
	*lo = l < 0 ? 0 : (l > 1 ? 1 : l);
	*hi = h < 0 ? 0 : (h > 1 ? 1 : h);
}
#endif
