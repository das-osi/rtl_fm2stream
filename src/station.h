/*
 * A station: one programme, streamed as FLAC to any number of listeners. It is
 * received by a receiver chain (struct rx: a stick tuned to one frequency, the
 * DSP pipeline down to 48 kHz audio); with AF following (af.h) it may hold a
 * second chain on a spare stick that checks the alternative frequencies and
 * takes over the output, seamlessly, when one of them is clearly better.
 *
 * One DSP thread per station processes the chunks of both chains; the HTTP
 * thread opens and closes the sticks (see the hand-over fields in struct af).
 *
 * Sharing: a station with AF following whose programme (PI) an older one with
 * AF following already receives takes that one's output instead (its "lead"):
 * the two audio streams are aligned and cross-faded like at an AF switch, then
 * its own sticks are given back. It keeps its own encoder, listeners and home
 * frequency; the lead lives on while a follower has listeners, and when the
 * lead fails or stops carrying the programme, the followers end too.
 */
#ifndef STATION_H
#define STATION_H
#include <stdint.h>
#include <pthread.h>
#include "devices.h"
#include <stdio.h>
#include "channel.h"
#include "spectrum.h"
#include "demod.h"
#include "track.h"
#include "stereo.h"
#include "agc.h"
#include "rds.h"
#include "flacenc.h"
#include "broadcast.h"
#include "json.h"
#include "af.h"

#define CHUNK_QUEUE		16			/* source chunks buffered towards the DSP thread (170 ms) */
#define MAX_STATIONS	MAX_DEVICES

#define MP_BINS 16
#define RX_RING_FRAMES	(4 * 48000)	/* audio kept per chain: the AF alignment looks 2.5 s back */
#define RX_QHIST		24			/* per-block noise readings kept (2 s), for the median */
#define WIDE_N			512			/* wide spectrum: 3 kHz bins over the stick's 1.536 MHz */
#define WIDE_SHOW		235			/* shown: 6 kHz bins over +-702 kHz around the tuner (its edges roll off) */
#define WIDE_NB			4			/* neighbours listed */
#define CHUNK_FRAMES	(SOURCE_CHUNK_BYTES / 2 / CHAN_DECIM / MPX_DECIM / ST_DECIM)	/* 512 audio frames per chunk */
#define HIST_N			3600		/* readings kept for the status page's graph: one a second, the last hour */
#define HIST_NONE		INT16_MIN	/* no reading (retuning, the audio paused for an AF search, the gain just changed) */

/* one second of a station's reception, tenths of dB (the level with the tuner's gain taken out, so that
   the AGC's steps do not show: what reaches the stick, against an arbitrary zero) */
struct hist_sample
{
	uint32_t t;						/* seconds since the station started */
	int16_t level, nb_level;		/* the station (+-48 kHz) and its strongest neighbour in the samples */
	int16_t noise, pilot, gain;		/* as in the status: noise_db, pilot_db; the tuner gain */
	uint16_t mhz100;				/* the frequency it was received on, 10 kHz units */
	int8_t nb_k;					/* where that neighbour is: +-100 kHz steps */
};

struct station_config
{
	int agc;						/* 1 = software AGC, 0 = fixed gain */
	int gain_tenth_db;				/* fixed gain, or AGC start */
	int max_gain_tenth_db;
	int if_bw_khz;					/* 0 = automatic */
	int flac_level;
	int flac_blocksize;
	int blend;
	int mono;						/* force mono */
	int cancel;						/* take out a much stronger neighbour 100 kHz away */
	int smart;						/* stereo by frequency and moment (side.h): 0 off (the blend), 1 on, 2 more stereo */
	int flat_blend;					/* blend all of L-R equally instead of the highs first */
	int offset_tune;				/* tune the stick 384 kHz above the station instead of onto it */
	int tuner_bw_khz;				/* the tuner's analog IF filter, 0 = driver default */
	double idle_timeout_s;
	int deemphasis_us;				/* 50 or 75 */
	const char *dump_mpx;			/* debug: write the 192 kHz MPX (float32) to this file, NULL = off */
	int af;							/* follow the RDS alternative frequencies */
	double af_interval_s;			/* how often the AFs are checked on a spare receiver */
	float af_poor_db;				/* noise reading above which reception counts as poor */
	int af_reg;						/* 1 = only the exact PI (a car radio's REG on); 0 = regional variants too */
	float blend_start_db;			/* noise reading up to which the stereo blend keeps full stereo */
};

struct station;

/* a receiver chain: IQ chunks from one receiver -> audio frames in a ring */
struct rx
{
	struct station *owner;
	struct device *dev;				/* the receiver, NULL = none attached; set under the station's qm */
	uint32_t freq;					/* station frequency it is tuned to */
	/* chunks from the source thread (under the station's qm) */
	uint8_t *chunks;
	size_t chunk_len[CHUNK_QUEUE];
	int qr, qw, qcount;
	unsigned chunk_drops;
	double last_chunk_at;			/* written by the source thread: the receiver watchdog looks at it */
	/* retuning (DSP thread): chunks still in flight from the old frequency are replaced by silence,
	 * then the pipeline starts afresh */
	int skip;
	int fresh;
	/* pipeline */
	struct channel chan;
	struct spectrum spec;
	int if_auto;
	int if_floor;					/* AF measurements: no narrower than this (below 150 kHz RDS suffers, on a weak signal badly) */
	/* the tuning: a much stronger station 400..600 kHz to one side that holds the gain down is left out
	   of the samples by tuning 384 kHz away from it, if that proves better (see auto_offset_second) */
	int tune_off;					/* Hz the tuner is set above the station (negative: below), 0 = on it */
	int ao_tried_off;				/* the offset of the last trial (Hz) */
	int ao_state;					/* AO_* in station.c */
	int ao_secs;					/* seconds watching / in the trial */
	unsigned ao_clips0;				/* the AGC's clipping steps when tuned in: more since then = the gain was held down here */
	float ao_noise[10];				/* noise readings, once a second */
	int ao_n;
	float ao_before, ao_after;		/* the means compared */
	int ao_nb_khz;					/* the station left out, against this one */
	float ao_nb_db;
	int ao_gain_before, ao_gain_after, ao_index_before;	/* tenths of dB; gain table entry */
	int ao_best_index, ao_step_at, ao_steps, ao_done_at;	/* the trial's gain search */
	float ao_best_q;
	unsigned ao_rails, ao_bytes;	/* the ADC counts at the start of a step */
	int if_nat_lo, if_nat_hi;			/* the band the rules would choose without the floor, kHz below and above (0 = not decided yet) */
	float wide_station_db;			/* the wide view: the channel itself (+-48 kHz) against the band's floor, dB */
	float wide_level_db;			/* ... and its power, dB against a full-scale tone (-99 = not seen) */
	int if_wider_count;				/* consecutive evaluations that allowed a wider IF */
	int nb_khz;						/* strongest adjacent station: offset and level relative to the wanted signal */
	float nb_db;
	float if_level_db, ripple_percent;	/* smoothed over ~1 s from the channel's per-block readings */
	/* multipath detector: mean envelope power per bin of instantaneous frequency, see multipath_feed() */
	struct { float env, freq; double sum[MP_BINS]; unsigned cnt[MP_BINS]; int chunks; } mp;
	float multipath_percent;
	int weak_count;					/* consecutive seconds the 62 kHz probe called the signal weak */
	float weak_ref_db;				/* 21 kHz probe reading when the IF was narrowed for weakness, 0 = not narrowed */
	int weak150, weak150_count;		/* held at 150 kHz for a weak signal; seconds towards the next change */
	struct demod dem;
	struct stereo st;
	struct agc agc;
	struct rds_state *rds;
	float mpx[MPX_MAX_OUT];
	/* near the FM threshold: the sum through a filter that follows the programme (track.h) */
	struct track track;
	struct demod track_dem;
	float track_re[CHAN_MAX_OUT], track_im[CHAN_MAX_OUT], track_mpx[MPX_MAX_OUT];
	int tracking;					/* 0 off, 1 on, its filters filling, 2 on, 3 the last block, fading out */
	int track_count;				/* chunks towards the next change */
	float audio[2 * (MPX_MAX_OUT / ST_DECIM)];
	/* audio out */
	float *ring;					/* RX_RING_FRAMES frames, interleaved L,R */
	uint64_t produced;				/* frames written so far */
	uint64_t tuned_at;				/* first frame demodulated from the current frequency */
	unsigned chunks_done;			/* chunks since the last tuning */
	/* quality: per-block noise readings since the last tuning (see stereo.h block_db) */
	unsigned blocks_seen;
	float qhist[RX_QHIST];
	int qn, qpos;
	unsigned rails, bytes;			/* ADC samples at the rails / all, since the last tuning */
	int peak;						/* the largest ADC sample (of 128) since the last tuning */
	/* what the stick sees around the station, once a second (for the status page; see wide_update) */
	float wide_pow[WIDE_N];			/* smoothed power per 3 kHz bin, tuner centre at WIDE_N / 2 */
	float wide_acc[WIDE_N];			/* the FFTs since the last update, spread over the time */
	int wide_nfft;
	int8_t wide_db[WIDE_SHOW];		/* 6 kHz bins, dB relative to the station's own peak level */
	int wide_from_khz;				/* offset of the first shown bin from the station */
	int wide_ok;
	struct wide_nb { int khz; float db; } nb_list[WIDE_NB];	/* stations on the 100 kHz raster, strongest first, dB against this one */
	int nb_count;
};

struct station
{
	unsigned id;					/* counts the stations started: tells two on one frequency apart */
	uint32_t freq;					/* the frequency it is received on now */
	uint32_t home_freq;				/* the frequency it was started for */
	struct station_config cfg;
	FILE *dump;
	pthread_t thread;
	volatile int running;
	pthread_mutex_t qm;				/* chunk queues, rx[].dev, the AF hand-over */
	pthread_cond_t qc;
	struct rx rx[2];
	int act;						/* rx[act] feeds the output; rx[!act] is the AF probe when it has a device */
	struct device *release[4];		/* receivers the DSP thread is done with; the HTTP thread closes them */
	int nrelease;
	struct af af;
	/* output: frames of rx[act]'s ring -> FLAC */
	uint64_t out_pos;				/* next frame of rx[act]'s ring to encode */
	float out_gain, out_target;		/* mute ramp (single-receiver AF search) */
	struct { int active, from, to, len; int64_t k; uint64_t start; } xf;	/* cross-fade: frame i of rx[from] = frame i + k of rx[to] */
	struct flacenc *enc;
	int32_t pcm[2 * 1024];
	/* the output as encoded (for stations that share this one's reception) */
	float *oring;					/* RX_RING_FRAMES frames, L,R */
	uint64_t oproduced;				/* frames written to it (atomic: the followers' DSP threads read it) */
	/* sharing, as the follower: lead, follow_req and share_pi are set by the HTTP thread (under qm) */
	int smart;						/* stereo by frequency and moment (side.h): 0, 1 or 2; may be changed while it plays (HTTP thread) */
	struct station *lead;			/* the station whose output this one sends, NULL = its own */
	int follow_req;					/* HTTP -> DSP: switch over to lead's output */
	int following;					/* DSP: switched over, the own sticks given back */
	uint16_t share_pi;				/* the programme it was shared for */
	double share_bad_since;			/* (HTTP) since when the lead has had another PI, 0 = it has this one */
	uint64_t lead_pos;				/* next frame of lead->oring */
	struct { int active, len, aligned; int64_t k; uint64_t start; float score, lead_ms; } fx;	/* own rx[act] frame i = lead frame i + k */
	double follow_second_at;
	double follow_until, follow_try_at;	/* the alignment is tried until then (then: without), next try */
	/* as the lead (HTTP thread) */
	int nfollowers;
	uint32_t followers_home[MAX_STATIONS];
	/* the RDS texts of the programme, kept across a change of frequency until the new one has its own */
	char text_ps[RDS_PS_LEN * 3 + 1], text_rt[RDS_RT_LEN * 3 + 1];
	uint16_t text_pi;
	/* encoder output */
	struct sbuf *flac_header;		/* fLaC marker + metadata, sent to every new client */
	pthread_mutex_t hm;
	uint64_t flac_bytes, flac_frames;
	double started_at;
	/* what the log has reported so far (DSP thread only) */
	struct { int pilot; float gain; int blend_class; unsigned rds_seq; double blend_at, summary_at; uint64_t flac_bytes; int warm;
			 uint16_t pi; char ps[RDS_PS_LEN * 3 + 1], rt[RDS_RT_LEN * 3 + 1]; } logged;
	/* clients */
	struct client *clients;
	int nclients;
	pthread_mutex_t cm;
	double idle_since;				/* (HTTP) when it was last listened to */
	int listened;					/* (HTTP) someone listens to it, or to a station that sends its output */
	/* liveness, for the systemd watchdog: the DSP thread counts, the HTTP thread watches */
	volatile unsigned dsp_beat;
	unsigned beat_seen;
	double beat_at;
	int beat_reported;
	/* the readings of the last hour, once a second (DSP thread; the HTTP thread reads them for /api/history) */
	struct hist_sample *hist;		/* HIST_N, a ring */
	uint32_t hist_n;				/* written so far (atomic: written after the sample) */
	int hist_gain, hist_gain_s;		/* the gain at the last reading, and for how many seconds it has been so */
	/* stats */
	double cpu_s, wall_s;
	double cpu_percent;
	unsigned seconds;
	int was_running;
};

static inline struct rx *station_rx(struct station *s) { return &s->rx[s->act]; }
static inline struct device *station_device(struct station *s) { return s->rx[s->act].dev; }

int station_start(struct station *s, struct device *dev, uint32_t freq, const struct station_config *cfg);
/* stops the DSP thread and every receiver; closes the probe's and the released ones, but not the
 * active receiver: that one is returned (NULL: none left), for the caller to release or reuse. Not
 * station_device() from before the call: an AF switch may finish while the station stops, and then
 * that one has been closed here and the other is the active one */
struct device *station_stop(struct station *s);
void station_add_client(struct station *s, struct client *c);
void station_remove_client(struct station *s, struct client *c);
void station_icy_title(struct station *s, char *out, size_t size);
void station_json(struct station *s, struct jbuf *j);
/* the readings since 'after' (a count of them, as hist_n in the status; older ones than the last HIST_N are gone) */
void station_history_json(struct station *s, struct jbuf *j, uint32_t after);
double station_latency_ms(struct station *s);

/* the sources' sample callback; ctx is the struct device (its rx says which chain gets the chunk) */
void station_on_chunk(const uint8_t *iq, size_t len, void *ctx);

/* for scan.c: the IF (kHz) a station gets with neighbours at these levels against it (dB), 200 and 100 kHz below, 100 and 200 above */
int station_if_width(const float nb_db[4], int cancel);
float station_reception(float noise_db, const float nb_db[4], int cancel);		/* and its noise reading with what the ones 100 kHz away are worth */

/* for af.c (DSP thread) */
void rx_tune(struct station *s, struct rx *r, uint32_t freq, int offset_tune);
float rx_quality(const struct rx *r, int *n);		/* median of the per-block noise readings since tuning, dB */
float rx_reception(const struct rx *r, int *n);		/* the same with what a neighbour 100 kHz away is worth: what one frequency has over another */
int rx_trial_running(const struct rx *r);			/* the tuning trial (auto_offset_second) is on: no AF search meanwhile */
void rx_set_if_now(struct rx *r, int lo, int hi);			/* AF measurement: the IF width at once, readings from scratch */
void station_release_rx(struct station *s, struct rx *r);	/* hand its receiver to the HTTP thread to close */
#endif
