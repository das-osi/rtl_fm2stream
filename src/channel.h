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

struct channel
{
	float decim_h[CHAN_DECIM_TAPS];				/* taps stored reversed (oldest sample first) */
	float if_h[CHAN_IF_TAPS];
	int if_bw_khz;
	unsigned phase;								/* fs/4 rotation phase */
	/* planar delay lines: history of the previous call in front of the new samples */
	float in_re[CHAN_MAX_IN + CHAN_DECIM_TAPS], in_im[CHAN_MAX_IN + CHAN_DECIM_TAPS];
	float mid_re[CHAN_MAX_OUT + CHAN_IF_TAPS], mid_im[CHAN_MAX_OUT + CHAN_IF_TAPS];
	float out_re[CHAN_MAX_OUT], out_im[CHAN_MAX_OUT];
	int out_len;								/* complex samples in out_re/out_im */
};

void channel_init(struct channel *c, int if_bw_khz);
int channel_valid_if_bandwidth(int if_bw_khz);					/* 80, 110, 150, 200 or 250 */
int channel_set_if_bandwidth(struct channel *c, int if_bw_khz);
void channel_process(struct channel *c, const uint8_t *iq, size_t pairs);
#endif
