/*
 * Channelizer: unsigned 8-bit IQ at 1.536 MS/s (station at -fs/4) -> complex
 * float at 384 kHz, centred on the station and band-limited to the selected
 * IF bandwidth.
 *
 * Two FIR stages: a fixed anti-alias filter for the decimation by 4 (flat to
 * 130 kHz, -58 dB at 250 kHz) and the variable IF filter (80..250 kHz wide).
 * The 384 kHz intermediate rate keeps the full +-125 kHz of a wide-IF FM
 * signal, which a 192 kHz rate cannot (that limits stereo separation to
 * ~40 dB at full deviation).
 */
#ifndef CHANNEL_H
#define CHANNEL_H
#include <stdint.h>
#include <stddef.h>

#define CHAN_DECIM		4
#define CHAN_RATE		(1536000 / CHAN_DECIM)		/* 384000: IF sample rate */
#define CHAN_MAX_IN		16384						/* IQ pairs per call (one source chunk) */
#define CHAN_MAX_OUT	(CHAN_MAX_IN / CHAN_DECIM)
#define CHAN_DECIM_TAPS	64
#define CHAN_IF_TAPS	64

struct cancel;

#define CHAN_IF_CHOICES	7
extern const int chan_if_bandwidths[CHAN_IF_CHOICES];		/* 250, 200, 150, 110, 80, 60, 40 */

struct channel
{
	float decim_h[CHAN_DECIM_TAPS];
	float if_h[CHAN_IF_TAPS], if_h_old[CHAN_IF_TAPS];
	int if_bw_khz;								/* the IF filter's width, lo + hi */
	int if_lo_khz, if_hi_khz;					/* its passband below and above the carrier: equal, or shifted away from a neighbour */
	int if_lo_old, if_hi_old;
	int xfade;									/* > 0: samples left of the cross-fade from if_h_old to if_h */
	/* a shifted passband: the carrier is rotated by -(hi - lo) / 2 before the (real, symmetric) filter and
	   back after it, which is the filter with its response moved up by (hi - lo) / 2; the rotation per sample
	   of the block, history included, for the current and the previous shape (NULL: not shifted) */
	float tab_re[CHAN_MAX_OUT + CHAN_IF_TAPS], tab_im[CHAN_MAX_OUT + CHAN_IF_TAPS];
	float tab_old_re[CHAN_MAX_OUT + CHAN_IF_TAPS], tab_old_im[CHAN_MAX_OUT + CHAN_IF_TAPS];
	float rot_re[CHAN_MAX_OUT + CHAN_IF_TAPS], rot_im[CHAN_MAX_OUT + CHAN_IF_TAPS];
	float old_re[CHAN_MAX_OUT], old_im[CHAN_MAX_OUT];
	/* planar delay lines: history of the previous call in front of the new samples */
	float in_re[CHAN_MAX_IN + CHAN_DECIM_TAPS], in_im[CHAN_MAX_IN + CHAN_DECIM_TAPS];
	float mid_re[CHAN_MAX_OUT + CHAN_IF_TAPS], mid_im[CHAN_MAX_OUT + CHAN_IF_TAPS];
	float out_re[CHAN_MAX_OUT], out_im[CHAN_MAX_OUT];
	int out_len;								/* complex samples in out_re/out_im */
	/* a stronger neighbour 100 kHz away taken out ahead of the IF filter (cancel.h), NULL = none: the first stage then
	   has the middle between the two at DC. After switching, the output is held until all filters are filled; restart
	   says that the last call did so: its first sample does not go on from the previous call's */
	struct cancel *cancel;
	int cancel_side;							/* 1: the neighbour above, -1: below, 0: none */
	int hold, restart;
	/* envelope statistics of the IF output: an FM signal has a constant envelope, multipath and noise
	 * put ripple on it; the envelope is low-passed to 20 kHz so that mostly the audio-rate ripple of
	 * multipath counts, not the broadband ripple of noise */
	float env;									/* low-passed power */
	int shift_hz;								/* the tuner is set this far above the station (it sits at -shift_hz) and is shifted to DC by it;
												   0: at DC already. +-fs/4 by sign flips, anything else by an oscillator: */
	double osc_re, osc_im, w_re, w_im;			/* its phase (continuous over the calls) and its step per sample */
	float dc_re, dc_im;							/* running mean of the input, removed when not rotating (the RTL2832's DC offset) */
	double env_sum, env_sq, env_n;
	float level_db;								/* IF signal level of the last block, dB relative to full scale */
	float am_percent;							/* envelope ripple of the last block, rms in % of the mean */
};

void channel_init(struct channel *c, int if_bw_khz, int shift_hz);		/* the struct zeroed before the first time */
int channel_valid_if_bandwidth(int if_bw_khz);					/* 80, 110, 150, 200 or 250 */
int channel_set_if_bandwidth(struct channel *c, int if_bw_khz);	/* switches with a cross-fade over the next block */
/* the passband lo kHz below and hi kHz above the carrier, each one of the half widths 20, 30, 40, 55, 75,
   100, 125 (lo = hi: the symmetric bandwidths); also with a cross-fade */
int channel_set_if_band(struct channel *c, int lo_khz, int hi_khz);
int channel_valid_if_half(int khz);
/* the narrower side of the passband: how much of the signal gets through intact */
static inline int channel_if_min_half(const struct channel *c) { return c->if_lo_khz < c->if_hi_khz ? c->if_lo_khz : c->if_hi_khz; }
/* takes out the neighbour 100 kHz above (1) or below (-1) from the next call on, or none (0) */
int channel_set_cancel(struct channel *c, int side);
void channel_free(struct channel *c);
void channel_process(struct channel *c, const uint8_t *iq, size_t pairs);
/* the stage-1 output of the last call (input of the IF filter), for the spectrum probe */
void channel_if_input(const struct channel *c, const float **re, const float **im, int *n);
/*
 * Automatic IF bandwidth: given the centred 256-bin power spectrum of the
 * IF input (see spectrum.h), the widest bandwidth whose filter keeps the
 * adjacent-channel energy (everything beyond +-60 kHz above the noise floor)
 * at least margin_db below the wanted signal (+-50 kHz). Fills in the
 * strongest neighbour (kHz offset, dB relative to the wanted signal) when the
 * pointers are given. known: the sides (1 below, 2 above the carrier) whose
 * neighbour the caller has a rule of its own for; they are left out of the test.
 */
int channel_auto_if(const float *power, float margin_db, int known, int *nb_khz, float *nb_db);
/* the same test for a passband lo kHz below and hi kHz above the carrier (half widths as in channel_set_if_band) */
int channel_band_ok(const float *power, float margin_db, int lo_khz, int hi_khz, int known);
#endif
