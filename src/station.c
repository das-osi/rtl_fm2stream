#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <math.h>
#include "station.h"
#include "log.h"

extern void http_wake(void);	/* ask the HTTP thread to flush queues */
static void log_state(struct station *s, double now);

/*
 * Multipath detector. An echo makes the envelope a function of the station's
 * own instantaneous frequency (the echo cancels more or less depending on
 * where the carrier is at the moment); noise and neighbours also put ripple
 * on the envelope, but not in step with the modulation. So: envelope power
 * and discriminator output (both low-passed to 20 kHz), mean envelope per
 * frequency bin over a second, and the spread of those bin means relative to
 * the overall mean is the multipath figure. Without modulation there is
 * nothing to see and it reads 0. Only meaningful with a 150 kHz or wider IF:
 * a narrower filter's own skirts do the same thing.
 */
static void multipath_feed(struct station *s, const float *re, const float *im, const float *f, int n)
{
	const float a = 0.279f;						/* one pole, 20 kHz at 384 kHz */
	const float scale = MP_BINS / 2.6f;			/* bins cover +-1.3 rad/sample = +-79 kHz */
	float env = s->mp.env, freq = s->mp.freq;
	int i;
	for (i = 0; i < n; i++)
	{
		env += a * (re[i] * re[i] + im[i] * im[i] - env);
		freq += a * (f[i] - freq);
		if ((i & 3) == 0)
		{
			int b = (int) ((freq + 1.3f) * scale);
			if (b >= 0 && b < MP_BINS) { s->mp.sum[b] += env; s->mp.cnt[b]++; }
		}
	}
	s->mp.env = env; s->mp.freq = freq;
	if (++s->mp.chunks >= 94)
	{
		double total = 0, mean, var = 0;
		unsigned ntot = 0, used = 0;
		int b;
		for (b = 0; b < MP_BINS; b++) ntot += s->mp.cnt[b];
		for (b = 0; b < MP_BINS; b++) if (s->mp.cnt[b] * 100 >= ntot) { total += s->mp.sum[b]; used += s->mp.cnt[b]; }	/* bins with >= 1 % of the samples */
		mean = used ? total / used : 0;
		for (b = 0; b < MP_BINS; b++)
			if (s->mp.cnt[b] * 100 >= ntot) { double d = s->mp.sum[b] / s->mp.cnt[b] - mean; var += d * d * s->mp.cnt[b]; }
		{
			float v = mean > 0 && used ? (float) (100 * sqrt(var / used) / mean) : 0;
			s->multipath_percent += 0.4f * (v - s->multipath_percent);
		}
		memset(s->mp.sum, 0, sizeof(s->mp.sum)); memset(s->mp.cnt, 0, sizeof(s->mp.cnt));
		s->mp.chunks = 0;
		s->st.multipath = s->chan.if_bw_khz >= 150 ? s->multipath_percent : 0;
	}
}

#define AUTO_IF_MARGIN_DB		12.0f	/* adjacent energy must stay this far below the wanted signal */
#define AUTO_IF_WIDEN_EXTRA_DB	6.0f	/* and this much further, for five evaluations, before widening again */

/*
 * A neighbour that is about as strong as the wanted station or stronger sweeps
 * into the channel with its modulation peaks, which the static spectrum
 * criterion underestimates. Measured with tools/synth_mpx.py (THD+N of the
 * wanted station): at 100 kHz spacing a neighbour from -4 dB up is best
 * received at 60 kHz (mono), at -10 dB 150 kHz still gives 38 dB of
 * separation; at 133..150 kHz spacing 150 kHz is fine up to 0 dB, 110 kHz
 * is better at +10 dB and only mono (60 kHz) works at +20 dB; at 200 kHz
 * spacing 150 kHz works at +30 dB. Returns the widest IF allowed for such a
 * neighbour, 250 when there is none; the thresholds get thresh_db added
 * (0 for narrowing, negative for the hysteresis before widening).
 */
static int if_cap_for_neighbour(int nb_khz, float nb_db, float thresh_db, int slack_khz)
{
	int a = abs(nb_khz) - slack_khz;			/* slack > 0: the neighbour must be further away before widening */
	if (a > 165) return 250;
	if (a <= 125)
	{
		/* 40 kHz beats 60 kHz by about 5 dB of THD+N against a neighbour 100 kHz away at any level, but
		 * costs the wanted station 20 dB on loud passages, so it is kept for the clearly stronger ones */
		if (nb_db >= thresh_db + 5) return 40;
		return nb_db >= thresh_db - 6 ? 60 : 250;
	}
	if (nb_db >= thresh_db + 15) return 60;
	if (nb_db >= thresh_db + 5) return 110;
	return 250;
}

static void set_if(struct station *s, int bw)
{
	channel_set_if_bandwidth(&s->chan, bw);
	s->st.force_mono = s->cfg.mono || bw <= 80;		/* 40..80 kHz cut the subcarrier's sidebands (RF +-23..53 kHz) */
	s->st.use_62k = bw >= 150;			/* below that the 62 kHz noise probe sits in the filter's skirt */
}

#define WEAK_NOISE_DB			-27.0f	/* 62 kHz probe: close to the FM threshold; above it the IF width does not change the noise */
#define WEAK_RECOVER_DB			3.0f	/* widen again when the 21 kHz probe has improved this much */

/* automatic IF bandwidth: narrow at once when the current filter lets a neighbour in, widen slowly */
static void auto_if_update(struct station *s)
{
	float power[SPEC_N];
	int current = s->chan.if_bw_khz, narrow, wide, cap;
	const char *why = "adjacent channels";
	char nbtxt[64];
	if (spectrum_read(&s->spec, power) == 0) return;
	narrow = channel_auto_if(power, AUTO_IF_MARGIN_DB, &s->nb_khz, &s->nb_db);
	wide = channel_auto_if(power, AUTO_IF_MARGIN_DB + AUTO_IF_WIDEN_EXTRA_DB, NULL, NULL);
	snprintf(nbtxt, sizeof(nbtxt), "neighbour at %+d kHz, %+.0f dB", s->nb_khz, s->nb_db);
	cap = if_cap_for_neighbour(s->nb_khz, s->nb_db, 0.0f, 0);
	if (cap < narrow) { narrow = cap; why = nbtxt; }
	cap = if_cap_for_neighbour(s->nb_khz, s->nb_db, -6.0f, 10);		/* 6 dB and 10 kHz of hysteresis before widening */
	if (cap < wide) wide = cap;
	/*
	 * A weak station is mono anyway, and a narrower IF lets less noise through the discriminator.
	 * Judged with the 62 kHz probe, which only works inside a 150 kHz or wider filter, for five
	 * seconds in a row; held at 110 kHz until the 21 kHz probe, which reads the same at any width,
	 * has improved by WEAK_RECOVER_DB over its value at the time of narrowing.
	 */
	if (s->st.warm >= 3)
	{
		if (s->weak_ref_db == 0)
		{
			if (current >= 150 && s->st.n62_raw_db > WEAK_NOISE_DB) s->weak_count++; else s->weak_count = 0;
			if (s->weak_count >= 5 && narrow > 110)
			{
				narrow = 110; why = "weak signal";
				s->weak_ref_db = s->st.n21_db;
			}
		}
		else if (s->st.n21_db < s->weak_ref_db - WEAK_RECOVER_DB) s->weak_ref_db = 0;	/* better now: let the other rules widen it */
		else if (wide > 110) wide = 110;
	}
	/* 60 and 80 kHz cut the 38 kHz subcarrier's sidebands (RF +-23..53 kHz): what is left of L-R is garbage, stay mono */
	if (narrow < current)
	{
		LOGI("%.1f MHz: IF %d -> %d kHz (%s)%s", s->freq / 1e6, current, narrow, why, narrow <= 80 ? ", mono" : "");
		set_if(s, narrow);
		s->if_wider_count = 0;
	}
	else if (wide > current)
	{
		if (++s->if_wider_count >= 5)
		{
			LOGI("%.1f MHz: IF %d -> %d kHz (%s)%s", s->freq / 1e6, current, wide, why, wide <= 80 ? ", mono" : "");
			set_if(s, wide);
			s->if_wider_count = 0;
		}
	}
	else s->if_wider_count = 0;
}

static double thread_cpu_s(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
	return ts.tv_sec + ts.tv_nsec * 1e-9;
}

/* --- source thread: hand chunks to the DSP thread --- */

static void on_chunk(const uint8_t *iq, size_t len, void *ctx)
{
	struct station *s = ctx;
	if (len > SOURCE_CHUNK_BYTES) len = SOURCE_CHUNK_BYTES;
	s->last_chunk_at = now_s();
	pthread_mutex_lock(&s->qm);
	if (s->qcount == CHUNK_QUEUE)
	{
		/* the DSP thread is behind: drop the oldest chunk, latency matters more than continuity */
		s->qr = (s->qr + 1) % CHUNK_QUEUE;
		s->qcount--;
		s->chunk_drops++;
	}
	memcpy(s->chunks + (size_t) s->qw * SOURCE_CHUNK_BYTES, iq, len);
	s->chunk_len[s->qw] = len;
	s->qw = (s->qw + 1) % CHUNK_QUEUE;
	s->qcount++;
	pthread_cond_signal(&s->qc);
	pthread_mutex_unlock(&s->qm);
}

/* --- encoder output: header kept, frames fanned out --- */

static void on_flac(const uint8_t *data, size_t len, int is_header, void *ctx)
{
	struct station *s = ctx;
	struct sbuf *b;
	struct client *c;
	char title[400];
	int frame_start = len >= 2 && data[0] == 0xFF && (data[1] & 0xFC) == 0xF8;

	if (is_header)
	{
		pthread_mutex_lock(&s->hm);
		if (!s->flac_header) s->flac_header = sbuf_new(data, len);
		else
		{
			struct sbuf *n = sbuf_new(NULL, s->flac_header->len + len);
			memcpy(n->data, s->flac_header->data, s->flac_header->len);
			memcpy(n->data + s->flac_header->len, data, len);
			sbuf_unref(s->flac_header);
			s->flac_header = n;
		}
		pthread_mutex_unlock(&s->hm);
		return;
	}

	s->flac_bytes += len;
	if (frame_start) s->flac_frames++;
	b = sbuf_new(data, len);
	if (!b) return;
	station_icy_title(s, title, sizeof(title));

	pthread_mutex_lock(&s->cm);
	for (c = s->clients; c; c = c->next)
	{
		if (!c->synced)
		{
			if (!frame_start) continue;		/* a new listener starts at a frame boundary */
			c->synced = 1;
		}
		client_enqueue_stream(c, b, title);
	}
	pthread_mutex_unlock(&s->cm);
	sbuf_unref(b);
	if (s->nclients) http_wake();
}

/* --- DSP thread --- */

static void *dsp_thread(void *arg)
{
	struct station *s = arg;
	uint8_t *chunk = malloc(SOURCE_CHUNK_BYTES);
	double t0 = thread_cpu_s(), w0 = now_s();

	while (s->running)
	{
		size_t len;
		int n_mpx, n_audio, i;

		pthread_mutex_lock(&s->qm);
		while (s->running && s->qcount == 0) pthread_cond_wait(&s->qc, &s->qm);
		if (!s->running) { pthread_mutex_unlock(&s->qm); break; }
		len = s->chunk_len[s->qr];
		memcpy(chunk, s->chunks + (size_t) s->qr * SOURCE_CHUNK_BYTES, len);
		s->qr = (s->qr + 1) % CHUNK_QUEUE;
		s->qcount--;
		pthread_mutex_unlock(&s->qm);

		agc_process(&s->agc, chunk, len);
		channel_process(&s->chan, chunk, len / 2);
		s->if_level_db += 0.02f * (s->chan.level_db - s->if_level_db);
		s->ripple_percent += 0.02f * (s->chan.am_percent - s->ripple_percent);
		if (s->if_auto)
		{
			const float *re, *im;
			int n;
			channel_if_input(&s->chan, &re, &im, &n);
			spectrum_feed(&s->spec, re, im, n);
			if (s->chunks_done == 14 || (s->chunks_done > 14 && (s->chunks_done - 14) % 94 == 0)) auto_if_update(s);	/* after 0.15 s, then once a second */
		}
		n_mpx = demod_process(&s->dem, s->chan.out_re, s->chan.out_im, s->chan.out_len, s->mpx);
		multipath_feed(s, s->chan.out_re, s->chan.out_im, s->dem.buf + MPX_DECIM_TAPS, s->chan.out_len);
		if (s->dump) fwrite(s->mpx, sizeof(float), (size_t) n_mpx, s->dump);
		rds_process(s->rds, s->mpx, n_mpx);
		n_audio = stereo_process(&s->st, s->mpx, n_mpx, s->audio);
		for (i = 0; i < 2 * n_audio; i++)
		{
			float v = s->audio[i] * 32767.0f;
			s->pcm[i] = v > 32767.0f ? 32767 : (v < -32768.0f ? -32768 : (int32_t) v);
		}
		if (n_audio > 0) flacenc_process(s->enc, s->pcm, n_audio);

		if (++s->chunks_done % 94 == 0)		/* once a second */
		{
			double t1 = thread_cpu_s(), w1 = now_s();
			s->cpu_percent = 100.0 * (t1 - t0) / (w1 - w0 + 1e-9);
			t0 = t1; w0 = w1;
			if (s->st.warm >= 3) agc_quality(&s->agc, s->st.n21_db);
			log_state(s, w1);
		}
	}
	free(chunk);
	return NULL;
}

/* --- log --- */

#define SUMMARY_S		30.0		/* periodic status line */
#define SUMMARY_DEBUG_S	5.0			/* with -v */

/* 2 = full stereo, 1 = blended, 0 = mono; with hysteresis against the class reported last */
/* "stereo 100 %", "stereo lows 75 % highs 0 %", "mono (blended)" */
static const char *stereo_text(const struct stereo *st, char *buf, size_t n)
{
	float lo, hi;
	stereo_gains(st, st->gain, &lo, &hi);
	if (lo < 0.005f) snprintf(buf, n, "mono (blended)");
	else if (hi > 0.995f) snprintf(buf, n, "stereo 100 %%");
	else if (st->hiblend) snprintf(buf, n, "stereo lows %.0f %% highs %.0f %%", 100 * lo, 100 * hi);
	else snprintf(buf, n, "stereo %.0f %%", 100 * lo);
	return buf;
}

static int blend_class(float gain, int prev)
{
	if (prev == 2) return gain < 0.85f ? 1 : 2;
	if (prev == 0) return gain >= 0.15f ? 1 : 0;
	return gain >= 0.97f ? 2 : (gain < 0.03f ? 0 : 1);
}

/* called once a second from the DSP thread: reports stereo/mono and blend changes, RDS, and a periodic summary */
static void log_state(struct station *s, double now)
{
	struct stereo *st = &s->st;
	char sttxt[48];
	struct rds_info info;
	double mhz = s->freq / 1e6;

	if (st->warm < 3) return;					/* blend readings not settled yet (three blocks) */
	if (!s->logged.warm)
	{
		s->logged.warm = 1;
		s->logged.pilot = st->pilot;
		s->logged.gain = st->gain;
		s->logged.blend_class = blend_class(st->gain, 1);
		s->logged.blend_at = now;
		s->logged.summary_at = now;
		if (st->pilot) LOGI("%.1f MHz: %s (pilot %+.1f dB, noise %.1f dB)", mhz, stereo_text(st, sttxt, sizeof(sttxt)), st->p19_db - st->n62_db, st->n62_db);
		else LOGI("%.1f MHz: mono, no pilot (pilot %+.1f dB, noise %.1f dB)", mhz, st->p19_db - st->n62_db, st->n62_db);
	}
	else if (st->pilot != s->logged.pilot)
	{
		if (st->pilot) LOGI("%.1f MHz: pilot found, stereo (pilot %+.1f dB, noise %.1f dB)", mhz, st->p19_db - st->n62_db, st->n62_db);
		else LOGI("%.1f MHz: pilot lost, mono (pilot %+.1f dB, noise %.1f dB)", mhz, st->p19_db - st->n62_db, st->n62_db);
		s->logged.pilot = st->pilot;
		s->logged.gain = st->gain;
		s->logged.blend_class = blend_class(st->gain, 1);
		s->logged.blend_at = now;
	}
	else if (st->pilot && now - s->logged.blend_at >= 5.0)
	{
		/* full stereo / blended / mono, with 25 points of change needed inside the blended range */
		int was = s->logged.blend_class, is = blend_class(st->gain, was);
		if (was != is || (is == 1 && fabsf(st->gain - s->logged.gain) >= 0.25f))
		{
			if (is == 2) LOGI("%.1f MHz: full stereo (noise %.1f dB)", mhz, st->n62_db);
			else if (is == 0) LOGI("%.1f MHz: blended to mono (noise %.1f dB)", mhz, st->n62_db);
			else LOGI("%.1f MHz: %s (noise %.1f dB)", mhz, stereo_text(st, sttxt, sizeof(sttxt)), st->n62_db);
			s->logged.gain = st->gain;
			s->logged.blend_class = is;
			s->logged.blend_at = now;
		}
	}

	rds_get(s->rds, &info);
	if (info.seq != s->logged.rds_seq)
	{
		if (info.ps[0] && strcmp(info.ps, s->logged.ps))
		{
			if (!s->logged.ps[0] || info.pi != s->logged.pi)
				LOGI("%.1f MHz: RDS PI %04X '%s' (%s)", mhz, info.pi, info.ps, rds_pty_name(info.pty));
			else
				LOGD("%.1f MHz: PS '%s'", mhz, info.ps);		/* stations with a dynamic PS change it every few seconds */
			snprintf(s->logged.ps, sizeof(s->logged.ps), "%s", info.ps);
			s->logged.pi = info.pi;
		}
		if (info.rt[0] && strcmp(info.rt, s->logged.rt))
		{
			LOGI("%.1f MHz: RT '%s'", mhz, info.rt);
			snprintf(s->logged.rt, sizeof(s->logged.rt), "%s", info.rt);
		}
		s->logged.rds_seq = info.seq;
	}

	if (now - s->logged.summary_at >= (log_get_level() >= LOG_DEBUG ? SUMMARY_DEBUG_S : SUMMARY_S))
	{
		double dt = now - s->logged.summary_at;
		char mptxt[16];
		if (s->chan.if_bw_khz >= 150) snprintf(mptxt, sizeof(mptxt), "%.0f %%", s->multipath_percent); else snprintf(mptxt, sizeof(mptxt), "n/a");
		LOGI("%.1f MHz: gain %.1f dB, IF %d kHz%s, level %.0f dBFS, multipath %s, pilot %+.1f dB, noise %.1f dB, %s, RDS %s%s%s, %d listener%s, dsp %.0f %%, queue %d, drops %u, %.0f kbit/s",
				mhz, agc_gain(&s->agc) / 10.0, s->chan.if_bw_khz, s->if_auto ? " (auto)" : "", s->if_level_db, mptxt, st->p19_db - st->n62_db, st->n62_db, st->pilot ? stereo_text(st, sttxt, sizeof(sttxt)) : "mono",
				info.ps[0] ? "'" : (info.synced ? "ok" : "-"), info.ps, info.ps[0] ? "'" : "",
				s->nclients, s->nclients == 1 ? "" : "s", s->cpu_percent, s->qcount, s->chunk_drops,
				dt > 0 ? 8.0 * (s->flac_bytes - s->logged.flac_bytes) / dt / 1000.0 : 0);
		s->logged.summary_at = now;
		s->logged.flac_bytes = s->flac_bytes;
	}
}

/* --- lifecycle --- */

int station_start(struct station *s, struct device *dev, uint32_t freq, const struct station_config *cfg)
{
	memset(s, 0, sizeof(*s));
	s->freq = freq;
	s->dev = dev;
	s->cfg = *cfg;
	s->chunks = malloc((size_t) CHUNK_QUEUE * SOURCE_CHUNK_BYTES);
	pthread_mutex_init(&s->qm, NULL);
	pthread_cond_init(&s->qc, NULL);
	pthread_mutex_init(&s->hm, NULL);
	pthread_mutex_init(&s->cm, NULL);

	if (cfg->dump_mpx) s->dump = fopen(cfg->dump_mpx, "wb");
	s->if_auto = cfg->if_bw_khz == 0;
	if (!dev->is_file)
	{
		dev->src.tune_offset = cfg->offset_tune ? SOURCE_RATE / 4 : 0;
		dev->src.tuner_bw = (uint32_t) cfg->tuner_bw_khz * 1000u;
	}
	channel_init(&s->chan, s->if_auto ? chan_if_bandwidths[0] : cfg->if_bw_khz, dev->src.tune_offset != 0);
	spectrum_init(&s->spec);
	demod_init(&s->dem);
	stereo_init(&s->st, cfg->deemphasis_us);
	s->st.hiblend = !cfg->flat_blend;
	s->st.force_mono = cfg->mono || s->chan.if_bw_khz <= 80;
	s->st.use_62k = s->chan.if_bw_khz >= 150;
	s->st.blend_enabled = cfg->blend;
	s->rds = rds_create(MPX_RATE);
	s->enc = flacenc_create(cfg->flac_level, cfg->flac_blocksize, on_flac, s);
	if (!s->chunks || !s->rds || !s->enc) { LOGE("station %u: out of resources", freq); return -1; }

	agc_init(&s->agc, &dev->src, cfg->agc, cfg->gain_tenth_db, cfg->max_gain_tenth_db);
	dev->src.ops->set_freq(&dev->src, freq);
	s->running = 1;
	s->started_at = s->last_chunk_at = now_s();
	s->idle_since = s->started_at;
	if (pthread_create(&s->thread, NULL, dsp_thread, s)) { s->running = 0; return -1; }
	if (dev->src.ops->start(&dev->src, on_chunk, s)) { LOGE("station %u: source failed to start", freq); station_stop(s); return -1; }
	s->was_running = 1;
	LOGI("station %.1f MHz started on %s (IF %d kHz%s, %d us de-emphasis, FLAC level %d)", freq / 1e6, dev->name, s->chan.if_bw_khz, s->if_auto ? " auto" : "", cfg->deemphasis_us, cfg->flac_level);
	return 0;
}

void station_stop(struct station *s)
{
	struct client *c;
	if (s->was_running) s->dev->src.ops->stop(&s->dev->src);
	pthread_mutex_lock(&s->qm);
	s->running = 0;
	pthread_cond_broadcast(&s->qc);
	pthread_mutex_unlock(&s->qm);
	if (s->thread) pthread_join(s->thread, NULL);
	if (s->dump) fclose(s->dump);
	for (c = s->clients; c; c = c->next) c->station = NULL;
	flacenc_destroy(s->enc);
	rds_destroy(s->rds);
	if (s->flac_header) sbuf_unref(s->flac_header);
	free(s->chunks);
	pthread_mutex_destroy(&s->qm);
	pthread_cond_destroy(&s->qc);
	pthread_mutex_destroy(&s->hm);
	pthread_mutex_destroy(&s->cm);
	LOGI("station %.1f MHz stopped (%u chunks, %u dropped)", s->freq / 1e6, s->chunks_done, s->chunk_drops);
	memset(s, 0, sizeof(*s));
}

void station_add_client(struct station *s, struct client *c)
{
	char title[400];
	station_icy_title(s, title, sizeof(title));
	/* the stream header counts towards the ICY metadata interval like any other body byte */
	pthread_mutex_lock(&s->hm);
	if (s->flac_header) client_enqueue_stream(c, s->flac_header, title);
	pthread_mutex_unlock(&s->hm);
	c->station = s;
	c->synced = 0;
	pthread_mutex_lock(&s->cm);
	c->next = s->clients;
	s->clients = c;
	s->nclients++;
	pthread_mutex_unlock(&s->cm);
}

void station_remove_client(struct station *s, struct client *c)
{
	struct client **pp;
	pthread_mutex_lock(&s->cm);
	for (pp = &s->clients; *pp; pp = &(*pp)->next)
		if (*pp == c) { *pp = c->next; s->nclients--; break; }
	if (s->nclients == 0) s->idle_since = now_s();
	pthread_mutex_unlock(&s->cm);
	c->station = NULL;
}

void station_icy_title(struct station *s, char *out, size_t size)
{
	struct rds_info info;
	char *q;
	rds_get(s->rds, &info);
	if (info.ps[0] && info.rt[0]) snprintf(out, size, "%s - %s", info.ps, info.rt);
	else if (info.rt[0]) snprintf(out, size, "%s", info.rt);
	else if (info.ps[0]) snprintf(out, size, "%s", info.ps);
	else snprintf(out, size, "FM %.1f MHz", s->freq / 1e6);
	for (q = out; *q; q++) if (*q == '\'') *q = '`';
}

double station_latency_ms(struct station *s)
{
	double usb_ms = strncmp(s->dev->name, "rtlsdr", 6) == 0 ? 2 * 10.67 : 0;	/* transfers in flight */
	return usb_ms + s->qcount * 10.67 + 1000.0 * s->cfg.flac_blocksize / 48000.0;
}

void station_json(struct station *s, struct jbuf *j)
{
	struct rds_info info;
	char pi[16];
	int i;
	float glo, ghi;
	double up = now_s() - s->started_at;
	struct client *c;

	rds_get(s->rds, &info);
	jb_obj_begin(j);
	jb_key(j, "frequency"); jb_int(j, s->freq);
	jb_key(j, "device"); jb_str(j, s->dev->name);
	jb_key(j, "listeners"); jb_int(j, s->nclients);
	jb_key(j, "uptime_s"); jb_num(j, up);
	jb_key(j, "gain_db"); jb_num(j, agc_gain(&s->agc) / 10.0);
	jb_key(j, "agc"); jb_bool(j, s->agc.enabled);
	jb_key(j, "if_bandwidth_khz"); jb_int(j, s->chan.if_bw_khz);
	jb_key(j, "if_auto"); jb_bool(j, s->if_auto);
	jb_key(j, "centre_tune"); jb_bool(j, s->dev->src.tune_offset == 0);
	jb_key(j, "tuner_bw_khz"); jb_int(j, (int) (s->dev->src.tuner_bw / 1000));
	jb_key(j, "mono"); jb_bool(j, s->st.force_mono);
	jb_key(j, "if_level_db"); jb_num(j, s->if_level_db);
	jb_key(j, "envelope_ripple_percent"); jb_num(j, s->ripple_percent);
	jb_key(j, "multipath_percent"); jb_num(j, s->chan.if_bw_khz >= 150 ? s->multipath_percent : -1);
	if (s->if_auto) { jb_key(j, "neighbour_khz"); jb_int(j, s->nb_khz); jb_key(j, "neighbour_db"); jb_num(j, s->nb_db); }
	jb_key(j, "pilot_db"); jb_num(j, s->st.p19_db - s->st.n62_db);
	jb_key(j, "noise_db"); jb_num(j, s->st.n62_db);
	jb_key(j, "noise_62k_db"); jb_num(j, s->st.n62_raw_db);
	jb_key(j, "noise_21k_db"); jb_num(j, s->st.n21_raw_db);
	stereo_gains(&s->st, s->st.gain, &glo, &ghi);
	jb_key(j, "stereo_percent"); jb_num(j, 100.0 * (s->st.hiblend ? s->st.gain : glo));	/* blend position; with the flat blend the L-R gain */
	jb_key(j, "hiblend"); jb_bool(j, s->st.hiblend);
	jb_key(j, "stereo_low_percent"); jb_num(j, 100.0 * glo);
	jb_key(j, "stereo_high_percent"); jb_num(j, 100.0 * ghi);
	jb_key(j, "dsp_cpu_percent"); jb_num(j, s->cpu_percent);
	jb_key(j, "chunk_queue"); jb_int(j, s->qcount);
	jb_key(j, "chunk_drops"); jb_int(j, s->chunk_drops);
	jb_key(j, "latency_ms_estimate"); jb_num(j, station_latency_ms(s));
	jb_key(j, "flac_kbps"); jb_num(j, up > 0 ? 8.0 * s->flac_bytes / up / 1000.0 : 0);
	jb_key(j, "rds"); jb_obj_begin(j);
	jb_key(j, "synced"); jb_bool(j, info.synced);
	snprintf(pi, sizeof(pi), "%04X", info.pi);
	jb_key(j, "pi"); jb_str(j, info.pi ? pi : "");
	jb_key(j, "ps"); jb_str(j, info.ps);
	jb_key(j, "radiotext"); jb_str(j, info.rt);
	jb_key(j, "pty"); jb_int(j, info.pty);
	jb_key(j, "pty_name"); jb_str(j, rds_pty_name(info.pty));
	jb_key(j, "tp"); jb_int(j, info.tp);
	jb_key(j, "ta"); jb_int(j, info.ta);
	jb_key(j, "blocks_ok"); jb_int(j, info.blocks_ok);
	jb_key(j, "blocks_bad"); jb_int(j, info.blocks_bad);
	jb_key(j, "blocks_corrected"); jb_int(j, info.blocks_corrected);
	if (info.ecc >= 0) { snprintf(pi, sizeof(pi), "%02X", info.ecc); jb_key(j, "ecc"); jb_str(j, pi); }
	jb_key(j, "country"); jb_str(j, info.pi ? rds_country(info.pi, info.ecc) : "");
	jb_key(j, "ptyn"); jb_str(j, info.ptyn);
	jb_key(j, "af_mhz"); jb_arr_begin(j);
	for (i = 0; i < info.af_count; i++) jb_num(j, info.af_khz[i] / 1000.0);
	jb_arr_end(j);
	if (info.ct_valid)
	{
		char ct[48];
		struct timespec now;
		clock_gettime(CLOCK_MONOTONIC, &now);
		snprintf(ct, sizeof(ct), "%04d-%02d-%02dT%02d:%02d%+03d:%02d", info.ct_year, info.ct_month, info.ct_day, info.ct_hour, info.ct_min,
				info.ct_offset_min / 60, abs(info.ct_offset_min) % 60);
		jb_key(j, "clock"); jb_str(j, ct);
		jb_key(j, "clock_age_s"); jb_num(j, now.tv_sec + now.tv_nsec * 1e-9 - info.ct_received_at);
	}
	jb_key(j, "groups"); jb_obj_begin(j);
	for (i = 0; i < 16; i++)
	{
		if (info.group_count[i][0]) { snprintf(pi, sizeof(pi), "%dA", i); jb_key(j, pi); jb_int(j, (int) info.group_count[i][0]); }
		if (info.group_count[i][1]) { snprintf(pi, sizeof(pi), "%dB", i); jb_key(j, pi); jb_int(j, (int) info.group_count[i][1]); }
	}
	jb_obj_end(j);
	jb_obj_end(j);
	jb_key(j, "clients"); jb_arr_begin(j);
	pthread_mutex_lock(&s->cm);
	for (c = s->clients; c; c = c->next)
	{
		jb_obj_begin(j);
		jb_key(j, "peer"); jb_str(j, c->peer);
		jb_key(j, "icy"); jb_bool(j, c->wants_icy);
		jb_key(j, "queued_bytes"); jb_int(j, (long) c->queued);
		jb_key(j, "sent_bytes"); jb_int(j, (long) c->sent_bytes);
		jb_key(j, "connected_s"); jb_num(j, now_s() - c->connected_at);
		if (c->rec_id[0]) { jb_key(j, "rec"); jb_str(j, c->rec_id); }
		if (c->end_at > 0) { jb_key(j, "ends_in_s"); jb_num(j, c->end_at - now_s()); }
		jb_obj_end(j);
	}
	pthread_mutex_unlock(&s->cm);
	jb_arr_end(j);
	jb_obj_end(j);
}
