/*
 * Stereo decoder with blend: MPX (rad/sample at 192 kHz) -> L/R at 48 kHz, de-emphasised,
 * as floats in -1..1. The 38 kHz subcarrier is regenerated from the pilot (narrow
 * resonator, phase doubled); the stereo blend scales L-R by the signal quality.
 */
#ifndef STEREO_H
#define STEREO_H

#define ST_IN_RATE		192000		/* = MPX_RATE */
#define ST_OUT_RATE		48000
#define ST_DECIM		4
#define ST_TAPS			128
#define ST_MAX_IN		4096

struct cplx2 { float re, im; };

struct stereo
{
	float lpf_h[ST_TAPS];
	/* pilot and noise resonators (phasor, local oscillator step, three one-pole stages) */
	struct cplx2 z19, w19, y19[3], z62, w62, y62[3], z21, w21, y21[3];
	float a19, a62, a21;
	double p19_acc, n62_acc, n21_acc;
	float n62_raw_db, n21_raw_db;	/* the two probes of the last block, for the status */
	float n21_db;					/* 21 kHz probe on the 62 kHz scale, smoothed ~0.4 s: steady across IF changes, for the AGC */
	int acc_n;
	float p19_db, n62_db;
	float n62_hist[36];				/* last 36 block readings (3 s): the floor is their minimum */
	int n62_pos;
	int warm, pilot;
	float gain, gain_prev, target;
	/* delay lines for the sum and difference low-pass filters */
	float sum_buf[ST_MAX_IN + ST_TAPS];
	float dif_buf[ST_MAX_IN + ST_TAPS];
	int decim_phase;
	/* de-emphasis */
	float de_a, de_l, de_r;
	float out_scale;
	/* settings and readings */
	int blend_enabled;
	int force_mono;					/* set while the IF filter cuts the stereo subcarrier (narrow IF) */
	int use_62k;					/* the 62 kHz probe is inside the IF passband (IF >= 150 kHz) */
	float multipath;				/* envelope ripple of the IF signal in %, set by the station: above ~10 % the L-R channel is distorted */
	float stereo_db, mono_db;		/* blend thresholds on the noise reading */
};

void stereo_init(struct stereo *s, int deemphasis_us);		/* 50 (Europe) or 75 (Americas, South Korea) */
/* returns the number of stereo frames written to out (interleaved L,R floats) */
int stereo_process(struct stereo *s, const float *mpx, int n, float *out);
#endif
