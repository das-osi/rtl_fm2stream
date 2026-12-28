/*
 * AF following: the station moves to whichever of its RDS alternative
 * frequencies (same PI) is received clearly better.
 *
 * With a spare receiver (a second stick nobody uses at the moment) it is done
 * in the background: every af_interval_s the spare stick is opened, measures
 * the current frequency and the AFs one after the other (the noise reading of
 * the stereo decoder, same stick for all, so the numbers compare), and is
 * closed again. When an AF beats the current frequency by AF_BETTER_DB twice
 * in a row, or reads not much worse, the spare stick stays on it and both are
 * listened to side by side (compare.h: how much noise and distortion of its
 * own each has in the audio; the noise reading does not know what a neighbour
 * 100 kHz away, or the narrow filter against it, does to the sound). The
 * cleaner one is kept: the two audio streams are aligned by
 * cross-correlation (transmitters of one programme are not in sync, and two
 * sticks deliver with different delays) and cross-faded; the old stick is
 * then closed. Nothing is lost or repeated: when the new frequency's audio
 * runs late the stream pauses for that long (the players' buffers cover it),
 * when it runs early that much more is sent at once.
 *
 * With one receiver only, the AFs can only be checked by retuning it, which
 * interrupts the programme; that is done only when the reception has been
 * poor (cfg.af_poor_db) for AF_BAD_S seconds: the audio is faded out, the AFs are measured, the
 * best one is kept (or the old frequency, if nothing is better) and the audio
 * fades in again.
 */
#ifndef AF_H
#define AF_H
#include <stdint.h>

#define AF_MAX_FREQS		26		/* the programme's frequencies we know (RDS allows 25 AFs) */
#define AF_PER_CYCLE		6		/* AFs measured in one check */
#define AF_GLANCE_MAX		12		/* AFs looked at first in a quick one */

enum af_state
{
	AF_OFF,				/* disabled for this station */
	AF_WAIT,			/* until the next check */
	AF_REQUEST,			/* asked the HTTP thread for a spare receiver */
	AF_MEASURE,			/* the spare receiver measures the current frequency and the AFs */
	AF_CONFIRM,			/* ... and the winner against the current frequency once more */
	AF_ALIGN,			/* the spare receiver runs on the winner; waiting for audio to align */
	AF_LISTEN,			/* ... and both are compared by their sound */
	AF_XFADE,			/* cross-fading to it */
	AF_HUNT_FADE,		/* single receiver: fading out */
	AF_HUNT,			/* single receiver: measuring the AFs */
	AF_HUNT_SETTLE,		/* single receiver: on the chosen frequency, waiting before fading in */
};

struct af_freq
{
	uint32_t freq;
	float q_db;			/* noise reading of the last measurement (lower is better), 0 = not measured */
	uint16_t pi;		/* PI found there at the last measurement, 0 = none */
	double at;			/* when measured */
	int how;			/* 1 = by the spare receiver, 2 = by retuning the only one */
	float level_db;		/* the channel against the band's floor (wide view) at that measurement */
	int fails;			/* checks in a row that found nothing usable there (no PI, or another) */
	double hold_until;	/* not checked again before this (10 min, doubling per failure, up to 2 h) */
	double clip_at;		/* when a check last had to turn the gain down for clipping here, 0 = never */
	/* the last comparison by sound, against heard_ref */
	double heard_at;	/* 0 = never */
	uint32_t heard_ref;
	float heard_db;		/* how much cleaner this one sounded, dB (0 as well when they could not be compared) */
	float heard_q, heard_ref_q;	/* the two noise readings at that time: when they move, it is worth another try */
};

struct af_meas
{
	struct rx *r;
	uint32_t freq;
	int offset_tune;			/* tuned 384 kHz off (spare receiver: its DC estimate has not settled) */
	int min_chunks, max_chunks;	/* after the retune: the readings, the wait for the PI */
	int narrowed;				/* chunk count when the IF was narrowed to the station's own width, 0 = not */
	int screened;				/* the quick look (anything there at all?) is done */
	int phase;					/* 0: PI (at 150 kHz or wider), 1: noise (at the width the station would use)*/
	int gain_downs;				/* gain steps taken back for clipping */
	int gain_ups;				/* steps up for headroom (once) */
	int done;
	float q_db;
	uint16_t pi;
};

struct af
{
	int state;
	uint16_t pi;					/* the programme's PI */
	int pi_other;					/* seconds the current frequency has sent another PI */
	struct af_freq f[AF_MAX_FREQS];	/* frequencies of the programme: home, current and the AF lists heard */
	int nf;
	double next_at;					/* next check (DSP thread clock, now_s()) */
	double first_at;				/* the first check: AF_FIRST_S after the start */
	double state_at;
	/* hand-over with the HTTP thread, under the station's qm */
	int want_probe;					/* DSP -> HTTP: open a free receiver as rx[!act] */
	int probe_result;				/* HTTP -> DSP: 1 = attached, -1 = none free */
	int give_up;					/* HTTP -> DSP: the probe's receiver is wanted for a station */
	int kick;						/* HTTP -> DSP: a listener came to a station that had none: check soon */
	/* the check in progress */
	uint32_t plan[AF_GLANCE_MAX + 1];	/* 0 = the current frequency */
	int nplan, iplan;
	/* poor reception: the quick way (see start_check) */
	int quick;						/* the first AF that is clearly better is taken, the current frequency measured last */
	int glancing;					/* which AFs have a station at all, and how strong */
	int unproven;					/* measured once: the second time is while the audio is lined up */
	double quick_after;				/* not before this: the last one did not prove right */
	float cur_db;					/* the current frequency, measured by the probe in this check */
	uint32_t best;					/* the winner of the first round */
	float best_db;
	struct af_meas m;
	int probe_gain;					/* tenths of dB the probe measures with */
	int listen;						/* seconds to compare the two by their sound before switching, 0 = switch on the readings alone */
	int listened;					/* that is over, the AF won: line up once more and cross-fade */
	int sound_only;					/* the readings alone would not have switched */
	struct compare *cmp;
	uint64_t cmp_pos;				/* the next frame of the active chain's ring to compare; frame i + cmp_k of the probe's is the same */
	int64_t cmp_k;
	unsigned cmp_drops;				/* chunks both chains had lost when it began: one more, and the two are no longer lined up */
	int cmp_tries;
	double align_until;
	double align_try_at;
	/* reception of the active receiver, for the single-receiver search */
	int bad_s;						/* seconds of poor reception in a row */
	int bad_seen;					/* a check has been brought forward for this spell */
	float q_ref;					/* the active chain's noise reading when the last check ended, 0 = none yet */
	int drop_s, drop_seen;			/* seconds it has been AF_DROP_DB worse than that; a check was brought forward */
	int no_spare;					/* the last check found no free stick: shown as such, retried when one is given back */
	unsigned released_seen;			/* devices_released() at that time */
	double hunt_after;				/* no single-receiver search before this time */
	double hunt_gap;				/* ... after the next one that finds nothing better: doubles each time */
	double hunt_started;
	int hunt_agc, hunt_gain;		/* the station's AGC on/off and gain (table index), kept during the search */
	int plan_gain[AF_PER_CYCLE + 1];	/* the gain (index) each frequency of the search was measured at */
	int foreign;					/* moved to an AF, and that frequency now sends another programme's PI */
	int cut;						/* switch without aligning the audio (back from another programme) */
	uint32_t hunt_from;
	float hunt_from_db;
	/* history */
	int switches;
	struct { uint32_t from, to; float from_db, to_db, offset_ms, score, gap_s, sound_db; double at; int how; } last;	/* how: 1 = cross-fade, 2 = retune (gap_s: the audio's pause) */
};

struct station;
struct rx;
struct jbuf;

void af_init(struct station *s);
void af_free(struct station *s);
void af_second(struct station *s);					/* DSP thread, once a second */
void af_chunk(struct station *s, struct rx *r);		/* DSP thread, after each processed chunk of either chain */
void af_events(struct station *s, int probe_result, int give_up);	/* DSP thread: the HTTP thread's answers (see struct af) */
void af_xfade_done(struct station *s, int from);	/* DSP thread: the output has moved from rx[from] to rx[act] */
void af_json(struct station *s, struct jbuf *j);
/* whether an AF check had to turn the gain down for clipping on freq in the last 10 min (the tuning trial
   wants clipping on the frequency; after a switch that came before it, at a gain that no longer clips) */
int af_clipped(struct station *s, uint32_t freq);
const char *af_state_name(int state);
/*
 * Audio alignment of two chains (DSP thread): finds k such that frame i of a's ring holds the same
 * programme as frame i + k of b's ring. Returns 0 and fills k, the normalised correlation and how
 * far b's audio runs ahead of a's (ms, negative = behind); -1 = too quiet, -2 = no match, -3 = not
 * enough audio yet.
 */
int af_align(const struct rx *a, const struct rx *b, int64_t *k, float *score, float *lead_ms);
/* the same against another station's output ring (RX_RING_FRAMES frames, produced so far) */
int af_align_ring(const struct rx *a, const float *ring, uint64_t produced, int64_t *k, float *score, float *lead_ms);
#endif
