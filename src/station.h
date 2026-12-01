/*
 * A station: one receiver tuned to one frequency, the DSP pipeline running in
 * its own thread, one FLAC encoder, any number of listening clients.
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
#include "stereo.h"
#include "agc.h"
#include "rds.h"
#include "flacenc.h"
#include "broadcast.h"
#include "json.h"

#define CHUNK_QUEUE		16			/* source chunks buffered towards the DSP thread (170 ms) */
#define MAX_STATIONS	MAX_DEVICES

#define MP_BINS 16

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
	int flat_blend;					/* blend all of L-R equally instead of the highs first */
	int centre_tune;				/* tune the stick onto the station instead of 384 kHz above it */
	int tuner_bw_khz;				/* the tuner's analog IF filter, 0 = driver default */
	double idle_timeout_s;
	int deemphasis_us;				/* 50 or 75 */
	const char *dump_mpx;			/* debug: write the 192 kHz MPX (float32) to this file, NULL = off */
};

struct station
{
	uint32_t freq;
	struct device *dev;
	struct station_config cfg;
	FILE *dump;
	pthread_t thread;
	volatile int running;
	/* chunks from the source thread */
	uint8_t *chunks;
	size_t chunk_len[CHUNK_QUEUE];
	int qr, qw, qcount;
	pthread_mutex_t qm;
	pthread_cond_t qc;
	unsigned chunk_drops;
	/* pipeline */
	struct channel chan;
	struct spectrum spec;
	int if_auto;
	int if_wider_count;				/* consecutive evaluations that allowed a wider IF */
	int nb_khz;						/* strongest adjacent station: offset and level relative to the wanted signal */
	float nb_db;
	float if_level_db, ripple_percent;	/* smoothed over ~1 s from the channel's per-block readings */
	/* multipath detector: mean envelope power per bin of instantaneous frequency, see multipath_feed() */
	struct { float env, freq; double sum[MP_BINS]; unsigned cnt[MP_BINS]; int chunks; } mp;
	float multipath_percent;
	int weak_count;					/* consecutive seconds the 62 kHz probe called the signal weak */
	float weak_ref_db;				/* 21 kHz probe reading when the IF was narrowed for weakness, 0 = not narrowed */
	struct demod dem;
	struct stereo st;
	struct agc agc;
	struct rds_state *rds;
	struct flacenc *enc;
	float mpx[MPX_MAX_OUT];
	float audio[2 * (MPX_MAX_OUT / ST_DECIM)];
	int32_t pcm[2 * (MPX_MAX_OUT / ST_DECIM)];
	/* encoder output */
	struct sbuf *flac_header;		/* fLaC marker + metadata, sent to every new client */
	pthread_mutex_t hm;
	uint64_t flac_bytes, flac_frames;
	double started_at;
	double last_chunk_at;			/* written by the source thread: the receiver watchdog looks at it */
	/* what the log has reported so far (DSP thread only) */
	struct { int pilot; float gain; int blend_class; unsigned rds_seq; double blend_at, summary_at; uint64_t flac_bytes; int warm;
			 uint16_t pi; char ps[RDS_PS_LEN * 3 + 1], rt[RDS_RT_LEN * 3 + 1]; } logged;
	/* clients */
	struct client *clients;
	int nclients;
	pthread_mutex_t cm;
	double idle_since;
	/* stats */
	double cpu_s, wall_s;
	double cpu_percent;
	unsigned chunks_done;
	int was_running;
};

int station_start(struct station *s, struct device *dev, uint32_t freq, const struct station_config *cfg);
void station_stop(struct station *s);
void station_add_client(struct station *s, struct client *c);
void station_remove_client(struct station *s, struct client *c);
void station_icy_title(struct station *s, char *out, size_t size);
void station_json(struct station *s, struct jbuf *j);
double station_latency_ms(struct station *s);
#endif
