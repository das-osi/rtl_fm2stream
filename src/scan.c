#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include <time.h>
#include "scan.h"
#include "devices.h"
#include "json.h"
#include "rds.h"
#include "log.h"

#define FFT_N			1024							/* 1.5 kHz bins at 1.536 MS/s */
#define CAPTURE_STEP	1100000						/* centre spacing: +-550 kHz of each capture is used */
#define USABLE_HZ		600000
#define DC_GUARD_HZ		8000							/* the RTL2832's spur at the tuner centre */
#define CHAN_HALF_HZ	40000							/* channel power: +-40 kHz around the raster frequency */
#define SKIP_CHUNKS		4								/* after retuning: PLL settling plus transfers in flight */
#define USE_CHUNKS		6								/* 64 ms of signal per capture */
#define MAX_CHANNELS	512							/* 64..108 MHz is 441 channels */
#define IDENT_MAX_S		3.0
/* a third-order mixing product (2 f1 - f2) of two stations, made in an overdriven amplifier or tuner, looks
   like a station of its own. The one taken twice must be strong, the product much weaker than it and not
   stronger than the other one (it is that one's level times the square of the first's, against the
   amplifier's intercept point): with an 18 dB antenna amplifier in line, 2 x 100.4 - 101.0 = 99.8 came in
   30 dB over the floor (100.4 45 dB over, 101.0 38), 2 x 101.0 - 100.4 = 101.6 23, 2 x 100.4 - 100.8 =
   100.0 19 (100.8 itself 19). With identification, a channel with a programme of its own (a PI neither of
   the two has) is a station whatever its frequency; without, a real station can sit where a product would
   (with the band as it was then, at 2 MHz apart two stations with RDS of their own, at 1 MHz one), so the
   pair is kept close: the products seen came from stations 0.4..0.6 MHz apart. And a pair makes two
   products, 2 f1 - f2 and 2 f2 - f1, the second weaker than the first by as much as f2 is weaker than f1
   (99.8 30 dB over the floor, 101.6 23, with 100.4 and 101.0 7 dB apart): where the other one should
   stand out clearly and is not there, it is not a product (107.2 with RDS of its own, 20 dB over the
   floor, 2 x 106.2 - 105.2 by frequency, when its RDS did not come in during the identification: 104.2
   would have been 16 dB over the floor). */
#define MIX_STRONG_DB	35.0f		/* the one taken twice: this far over the floor */
#define MIX_BELOW_DB	10.0f		/* the product: this much weaker than it */
#define MIX_OVER_DB		3.0f		/* and at most this much stronger than the other one (the readings' spread) */
#define MIX_SPAN		10			/* the two at most 1 MHz apart (channels) */
#define MIX_OTHER_DB	14.0f		/* the pair's other product, where it should be this far over the floor ... */
#define MIX_OTHER_TOL	6.0f		/* ... must be there, at most this much weaker than it should be */

struct ident
{
	float pilot, noise, nb_db;
	int stereo, if_bw, nb_khz;
	struct rds_info info;
};

/* for every station: the two stations (channel indices, -1 = none) it may be a mixing product of */
static void find_mixing(const float *level, float floor_db, const int *is_station, int nchan, const struct ident *id, int *ma, int *mb)
{
	int p, a;
	for (p = 0; p < nchan; p++)
	{
		float best = -1e9f;
		ma[p] = mb[p] = -1;
		if (!is_station[p]) continue;
		for (a = 0; a < nchan; a++)
		{
			int b = 2 * a - p;
			if (a == p || !is_station[a] || level[a] - floor_db < MIX_STRONG_DB) continue;
			if (b < 0 || b >= nchan || b == a || !is_station[b] || abs(a - b) > MIX_SPAN) continue;
			if (level[p] > level[a] - MIX_BELOW_DB || level[p] > level[b] + MIX_OVER_DB) continue;
			{
				int o = 2 * b - a;									/* the pair's other product */
				float lo = level[p] - (level[a] - level[b]);		/* where it should be */
				if (lo - floor_db >= MIX_OTHER_DB && o >= 0 && o < nchan && (!is_station[o] || level[o] < lo - MIX_OTHER_TOL)) continue;
			}
			if (id && id[p].info.pi && id[p].info.pi != id[a].info.pi && id[p].info.pi != id[b].info.pi) continue;
			if (2 * level[a] + level[b] > best) { best = 2 * level[a] + level[b]; ma[p] = a; mb[p] = b; }
		}
	}
}

extern void http_wake(void);

static struct
{
	pthread_t thread;
	pthread_mutex_t m;
	pthread_cond_t cv;
	int running;
	char *result;
	char *last;					/* the last finished scan's JSON, kept for /api/scan/last */
	float last_floor;			/* its noise floor (dBFS per bin at the scan gain), 0 = no scan yet */
	int kind;					/* what runs, or has a result not yet taken: 1 = band scan, 2 = seek */
	struct scan_params p;
	/* progress, for the status */
	int phase;					/* 1 = measuring the band, 2 = identifying the stations */
	int done, total;
	uint32_t cur_hz;
	double started, phase_started;
	/* chunk hand-over from the source thread */
	uint8_t *chunk;
	unsigned seq;				/* chunks received since start */
	unsigned taken;				/* chunk sequence the scan thread processed last */
	/* FFT */
	float win[FFT_N], tw_re[FFT_N / 2], tw_im[FFT_N / 2];
	unsigned short rev[FFT_N];
} S = { .m = PTHREAD_MUTEX_INITIALIZER, .cv = PTHREAD_COND_INITIALIZER };

static double mono_s(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }
static void progress(int phase, int done, int total, uint32_t hz)
{
	pthread_mutex_lock(&S.m);
	if (phase != S.phase) S.phase_started = mono_s();
	S.phase = phase; S.done = done; S.total = total; S.cur_hz = hz;
	pthread_mutex_unlock(&S.m);
}

static void fft_init(void)
{
	int i, j, bit;
	for (i = 0; i < FFT_N; i++) S.win[i] = (float) (0.5 - 0.5 * cos(2 * M_PI * i / FFT_N));
	for (i = 0; i < FFT_N / 2; i++) { S.tw_re[i] = (float) cos(-2 * M_PI * i / FFT_N); S.tw_im[i] = (float) sin(-2 * M_PI * i / FFT_N); }
	for (i = 0; i < FFT_N; i++)
	{
		for (j = 0, bit = 0; bit < 10; bit++) j |= ((i >> bit) & 1) << (9 - bit);
		S.rev[i] = (unsigned short) j;
	}
}

/* power spectrum of FFT_N u8 IQ pairs, added to acc[FFT_N] (centred: index FFT_N/2 = tuner centre) */
static void fft_power(const uint8_t *iq, double *acc)
{
	float xr[FFT_N], xi[FFT_N];
	int i, len, half, start, k;
	for (i = 0; i < FFT_N; i++)
	{
		xr[S.rev[i]] = (iq[2 * i] - 127.5f) / 128.0f * S.win[i];
		xi[S.rev[i]] = (iq[2 * i + 1] - 127.5f) / 128.0f * S.win[i];
	}
	for (len = 2; len <= FFT_N; len *= 2)
	{
		int step = FFT_N / len;
		half = len / 2;
		for (start = 0; start < FFT_N; start += len)
			for (k = 0; k < half; k++)
			{
				float wr = S.tw_re[k * step], wi = S.tw_im[k * step];
				int a = start + k, b = a + half;
				float tr = xr[b] * wr - xi[b] * wi, ti = xr[b] * wi + xi[b] * wr;
				xr[b] = xr[a] - tr; xi[b] = xi[a] - ti;
				xr[a] += tr;        xi[a] += ti;
			}
	}
	for (i = 0; i < FFT_N; i++) acc[(i + FFT_N / 2) % FFT_N] += xr[i] * xr[i] + xi[i] * xi[i];
}

static void on_chunk(const uint8_t *iq, size_t len, void *ctx)
{
	(void) ctx;
	if (len < SOURCE_CHUNK_BYTES) return;
	pthread_mutex_lock(&S.m);
	memcpy(S.chunk, iq, SOURCE_CHUNK_BYTES);
	S.seq++;
	pthread_cond_signal(&S.cv);
	pthread_mutex_unlock(&S.m);
}

/* wait for the next chunk after the one taken last; returns 0 on timeout */
static int next_chunk(uint8_t *out)
{
	struct timespec dl;
	int ok = 0;
	clock_gettime(CLOCK_REALTIME, &dl);
	dl.tv_sec += 1;
	pthread_mutex_lock(&S.m);
	while (S.seq == S.taken && pthread_cond_timedwait(&S.cv, &S.m, &dl) == 0);
	if (S.seq != S.taken) { memcpy(out, S.chunk, SOURCE_CHUNK_BYTES); S.taken = S.seq; ok = 1; }
	pthread_mutex_unlock(&S.m);
	return ok;
}

static int cmp_float(const void *a, const void *b)
{
	float x = *(const float *) a, y = *(const float *) b;
	return x < y ? -1 : x > y;
}

/* one capture at centre fc: the power of every channel in its usable part, unless a capture nearer
   to that channel's centre has measured it already (dist) */
static void capture(struct source *src, uint32_t fc, uint32_t from_hz, uint8_t *chunk, float *level, float *dist, int nchan)
{
	double acc[FFT_N];
	int i, k;
	src->ops->set_freq(src, fc - 384000);
	for (k = 0; k < SKIP_CHUNKS; k++) if (!next_chunk(chunk)) break;
	memset(acc, 0, sizeof(acc));
	for (k = 0; k < USE_CHUNKS; k++)
	{
		int off;
		if (!next_chunk(chunk)) break;
		for (off = 0; off + 2 * FFT_N <= SOURCE_CHUNK_BYTES; off += 2 * FFT_N * 4) fft_power(chunk + off, acc);
	}
	for (i = 0; i < nchan; i++)
	{
		double f = (double) from_hz + i * 100000.0 - fc, sum = 0;
		int n = 0, b;
		if (fabs(f) > USABLE_HZ || fabs(f) >= dist[i]) continue;
		for (b = 0; b < FFT_N; b++)
		{
			double fb = (b - FFT_N / 2) * (1536000.0 / FFT_N);
			if (fabs(fb - f) > CHAN_HALF_HZ || fabs(fb) < DC_GUARD_HZ) continue;
			sum += acc[b]; n++;
		}
		if (n)
		{
			/* per-bin power relative to a full-scale tone (Hann window: coherent gain 0.5, N^2/4) */
			double per_bin = sum / n / (USE_CHUNKS * 4.0) / ((double) FFT_N * FFT_N * 0.25);
			level[i] = (float) (10 * log10(per_bin + 1e-20));
			dist[i] = (float) fabs(f);
		}
	}
}

static void *scan_thread(void *arg)
{
	struct device *dev = arg;
	struct source *src = &dev->src;
	struct scan_params p = S.p;
	uint8_t *chunk = malloc(SOURCE_CHUNK_BYTES);
	int nchan = (int) ((p.to_hz - p.from_hz) / 100000) + 1;
	float *level = calloc((size_t) nchan, sizeof(float));		/* dBFS per channel, 0 = not measured */
	float *dist = calloc((size_t) nchan, sizeof(float));		/* distance of the channel from the capture centre it was taken from */
	int *is_station = calloc((size_t) nchan, sizeof(int));
	int *mix_a = calloc((size_t) nchan, sizeof(int)), *mix_b = calloc((size_t) nchan, sizeof(int));
	struct ident *id = p.identify ? calloc((size_t) nchan, sizeof(*id)) : NULL;
	struct timespec t0, t1;
	uint32_t fc;
	int i, k, captures = 0, nst = 0, nmix = 0;
	struct jbuf j;
	char tmp[64];

	clock_gettime(CLOCK_MONOTONIC, &t0);
	if (nchan > MAX_CHANNELS) nchan = MAX_CHANNELS;
	for (i = 0; i < nchan; i++) dist[i] = 1e9f;
	fft_init();
	src->tune_offset = SOURCE_RATE / 4;
	src->tuner_bw = 0;
	src->ops->set_gain(src, p.gain_tenth_db);
	S.seq = S.taken = 0;
	src->ops->set_freq(src, p.from_hz + USABLE_HZ - 384000);		/* the source adds its +384 kHz offset: centre the tuner itself */
	if (src->ops->start(src, on_chunk, NULL) == 0)
	{
		int ncap = 0;
		for (fc = p.from_hz + 550000; fc - 550000 <= p.to_hz; fc += CAPTURE_STEP) ncap++;
		for (fc = p.from_hz + 550000; fc - 550000 <= p.to_hz; fc += CAPTURE_STEP)
		{
			progress(1, captures, ncap, fc);
			capture(src, fc, p.from_hz, chunk, level, dist, nchan);
			captures++;
		}
		src->ops->stop(src);
	}
	else LOGE("scan: cannot start %s", dev->name);

	/* stations: channels 8 dB above the floor and above both neighbours */
	{
		float sorted[MAX_CHANNELS], floor_db;
		int n = 0;
		for (i = 0; i < nchan; i++) if (dist[i] < 1e8f) sorted[n++] = level[i];
		qsort(sorted, (size_t) n, sizeof(float), cmp_float);
		floor_db = n ? sorted[n / 5] : 0;
		for (i = 0; i < nchan; i++)
		{
			float l = level[i], lo = i > 0 ? level[i - 1] : -200, hi = i + 1 < nchan ? level[i + 1] : -200;
			is_station[i] = dist[i] < 1e8f && l > floor_db + 8 && l > lo && l >= hi;
			nst += is_station[i];
		}
		/* identification: each station tuned like a listener would, long enough for the RDS to come in */
		for (i = 0, k = 0; id && i < nchan; i++)
		{
			struct station *st;
			struct station_config cfg = p.cfg;
			struct timespec ts, te;
			uint32_t freq = p.from_hz + (uint32_t) i * 100000u;
			if (!is_station[i]) continue;
			progress(2, k++, nst, freq);
			st = calloc(1, sizeof(*st));
			cfg.dump_mpx = NULL;
			cfg.af = 0;
			if (st && station_start(st, dev, freq, &cfg) == 0)
			{
				clock_gettime(CLOCK_MONOTONIC, &ts);
				for (;;)
				{
					struct timespec nap = { 0, 100000000 };
					nanosleep(&nap, NULL);
					rds_get(st->rx[0].rds, &id[i].info);
					clock_gettime(CLOCK_MONOTONIC, &te);
					if ((id[i].info.pi && id[i].info.ps[0]) || te.tv_sec - ts.tv_sec + (te.tv_nsec - ts.tv_nsec) * 1e-9 > IDENT_MAX_S) break;
				}
				id[i].pilot = st->rx[0].st.p19_db - st->rx[0].st.n62_db;
				id[i].noise = st->rx[0].st.n62_db;
				id[i].stereo = st->rx[0].st.pilot;
				id[i].if_bw = st->rx[0].chan.if_bw_khz;
				id[i].nb_khz = st->rx[0].nb_khz;
				id[i].nb_db = st->rx[0].nb_db;
				station_stop(st);
			}
			else id[i].if_bw = -1;		/* (could not tune it) */
			free(st);
		}
		find_mixing(level, floor_db, is_station, nchan, id, mix_a, mix_b);
		for (i = 0; i < nchan; i++) nmix += mix_a[i] >= 0;

		jb_init(&j);
		jb_obj_begin(&j);
		jb_key(&j, "from_mhz"); jb_num(&j, p.from_hz / 1e6);
		jb_key(&j, "to_mhz"); jb_num(&j, p.to_hz / 1e6);
		jb_key(&j, "gain_db"); jb_num(&j, p.gain_tenth_db / 10.0);
		jb_key(&j, "receiver"); jb_str(&j, dev->name);
		jb_key(&j, "captures"); jb_int(&j, captures);
		jb_key(&j, "noise_floor_db"); jb_num(&j, floor_db);
		jb_key(&j, "mixing_products"); jb_int(&j, nmix);
		pthread_mutex_lock(&S.m);
		S.last_floor = floor_db;
		pthread_mutex_unlock(&S.m);
		jb_key(&j, "stations"); jb_arr_begin(&j);
		for (i = 0; i < nchan; i++)
		{
			uint32_t freq = p.from_hz + (uint32_t) i * 100000u;
			if (!is_station[i]) continue;
			jb_obj_begin(&j);
			jb_key(&j, "frequency"); jb_int(&j, (int) freq);
			snprintf(tmp, sizeof(tmp), "%.1f", freq / 1e6); jb_key(&j, "mhz"); jb_raw(&j, tmp); j.need_comma = 1;
			jb_key(&j, "level_db"); jb_num(&j, level[i]);
			jb_key(&j, "above_floor_db"); jb_num(&j, level[i] - floor_db);
			if (mix_a[i] >= 0)
			{
				/* probably not a station: 2 x the first - the second */
				snprintf(tmp, sizeof(tmp), "[%.1f,%.1f]", (p.from_hz + mix_a[i] * 100000.0) / 1e6, (p.from_hz + mix_b[i] * 100000.0) / 1e6);
				jb_key(&j, "mixing_of"); jb_raw(&j, tmp); j.need_comma = 1;
			}
			if (id && id[i].if_bw >= 0)
			{
				const struct rds_info *info = &id[i].info;
				jb_key(&j, "pilot_db"); jb_num(&j, id[i].pilot);
				jb_key(&j, "noise_db"); jb_num(&j, id[i].noise);
				jb_key(&j, "stereo"); jb_bool(&j, id[i].stereo);
				jb_key(&j, "if_bandwidth_khz"); jb_int(&j, id[i].if_bw);
				jb_key(&j, "neighbour_khz"); jb_int(&j, id[i].nb_khz);
				jb_key(&j, "neighbour_db"); jb_num(&j, id[i].nb_db);
				snprintf(tmp, sizeof(tmp), "%04X", info->pi);
				jb_key(&j, "pi"); jb_str(&j, info->pi ? tmp : "");
				jb_key(&j, "ps"); jb_str(&j, info->ps);
				jb_key(&j, "country"); jb_str(&j, info->pi ? rds_country(info->pi, info->ecc) : "");
				jb_key(&j, "pty_name"); jb_str(&j, info->pi ? rds_pty_name(info->pty) : "");
				jb_key(&j, "radiotext"); jb_str(&j, info->rt);
			}
			jb_obj_end(&j);
		}
		jb_arr_end(&j);
		clock_gettime(CLOCK_MONOTONIC, &t1);
		jb_key(&j, "duration_s"); jb_num(&j, t1.tv_sec - t0.tv_sec + (t1.tv_nsec - t0.tv_nsec) * 1e-9);
		jb_obj_end(&j);
	}
	device_release(dev);
	snprintf(tmp, sizeof(tmp), " (%d of them probably mixing products)", nmix);
	LOGI("scan %.1f-%.1f MHz done: %d captures, %d stations%s, %.1f s", p.from_hz / 1e6, p.to_hz / 1e6,
			captures, nst, nmix ? tmp : "", t1.tv_sec - t0.tv_sec + (t1.tv_nsec - t0.tv_nsec) * 1e-9);

	pthread_mutex_lock(&S.m);
	S.result = j.p;				/* handed to the HTTP thread, which frees it */
	free(S.last);
	S.last = j.p ? strdup(j.p) : NULL;
	S.running = 0;
	S.phase = 0;
	if (!S.result) S.kind = 0;	/* (else until it has been taken) */
	pthread_mutex_unlock(&S.m);
	free(chunk); free(level); free(dist); free(is_station); free(mix_a); free(mix_b); free(id);
	http_wake();
	return NULL;
}

/*
 * Seek, like a car radio's: from the current station in one direction to the next channel that
 * stands out (the band scan's rule: 8 dB above the floor and above both neighbours), measuring
 * only as far as needed, wrapping at the band edges. The floor is the last band scan's (same
 * gain) or, without one, the lower fifth of what this seek has measured.
 */
static void *seek_thread(void *arg)
{
	struct device *dev = arg;
	struct source *src = &dev->src;
	struct scan_params p = S.p;
	uint8_t *chunk = malloc(SOURCE_CHUNK_BYTES);
	int nchan = (int) ((p.to_hz - p.from_hz) / 100000) + 1, s0, step, i, found = -1, captures = 0, dir = p.seek_dir > 0 ? 1 : -1;
	float *level = calloc((size_t) nchan, sizeof(float)), *dist = calloc((size_t) nchan, sizeof(float)), floor_db;
	double t0 = mono_s();
	struct jbuf j;
	char tmp[32];

	for (i = 0; i < nchan; i++) dist[i] = 1e9f;
	pthread_mutex_lock(&S.m);
	floor_db = S.last_floor;
	pthread_mutex_unlock(&S.m);
	fft_init();
	src->tune_offset = SOURCE_RATE / 4;
	src->tuner_bw = 0;
	src->ops->set_gain(src, p.gain_tenth_db);
	S.seq = S.taken = 0;
	s0 = (int) (((int64_t) p.start_hz - (int64_t) p.from_hz) / 100000);
	if (s0 < 0) s0 = 0;
	if (s0 >= nchan) s0 = nchan - 1;
	src->ops->set_freq(src, p.start_hz + (uint32_t) (dir * 550000) - 384000);
	if (src->ops->start(src, on_chunk, NULL) == 0)
	{
		for (step = 1; step < nchan && found < 0 && captures < 40; step++)
		{
			int c = ((s0 + dir * step) % nchan + nchan) % nchan, nb, m;
			float l, lo, hi;
			progress(3, step, nchan, p.from_hz + (uint32_t) c * 100000u);
			/* the channel and both neighbours measured; a capture reaches ahead in the seek direction */
			for (nb = -1; nb <= 1; nb++)
			{
				int q = c + nb;
				if (q < 0 || q >= nchan || dist[q] < 1e8f) continue;
				capture(src, p.from_hz + (uint32_t) q * 100000u + (uint32_t) (dir * 550000), p.from_hz, chunk, level, dist, nchan);
				captures++;
			}
			if (floor_db == 0)
			{
				float sorted[MAX_CHANNELS];
				int n = 0;
				for (m = 0; m < nchan; m++) if (dist[m] < 1e8f) sorted[n++] = level[m];
				if (n < 8) continue;
				qsort(sorted, (size_t) n, sizeof(float), cmp_float);
				floor_db = sorted[n / 5];
			}
			l = level[c];
			lo = c > 0 ? level[c - 1] : -200;
			hi = c + 1 < nchan ? level[c + 1] : -200;
			if (l > floor_db + 8 && l > lo && l >= hi) found = c;
		}
		src->ops->stop(src);
	}
	else LOGE("seek: cannot start %s", dev->name);
	device_release(dev);

	jb_init(&j);
	jb_obj_begin(&j);
	jb_key(&j, "seek"); jb_bool(&j, 1);
	jb_key(&j, "from_mhz"); jb_num(&j, p.start_hz / 1e6);
	jb_key(&j, "direction"); jb_int(&j, dir);
	jb_key(&j, "mhz");
	if (found >= 0) { snprintf(tmp, sizeof(tmp), "%.1f", (p.from_hz + (uint32_t) found * 100000u) / 1e6); jb_raw(&j, tmp); j.need_comma = 1; }
	else jb_raw(&j, "null"), j.need_comma = 1;
	if (found >= 0) { jb_key(&j, "level_db"); jb_num(&j, level[found]); jb_key(&j, "above_floor_db"); jb_num(&j, level[found] - floor_db); }
	jb_key(&j, "captures"); jb_int(&j, captures);
	jb_key(&j, "duration_s"); jb_num(&j, mono_s() - t0);
	jb_obj_end(&j);
	LOGI("seek %s from %.1f MHz: %s (%d captures, %.2f s)", dir > 0 ? "up" : "down", p.start_hz / 1e6, found >= 0 ? tmp : "nothing", captures, mono_s() - t0);

	pthread_mutex_lock(&S.m);
	S.result = j.p;
	S.running = 0;
	S.phase = 0;
	if (!S.result) S.kind = 0;	/* (else until it has been taken) */
	pthread_mutex_unlock(&S.m);
	free(chunk); free(level); free(dist);
	http_wake();
	return NULL;
}

int scan_start(const struct scan_params *p)
{
	struct device *dev;
	if (scan_running()) return -1;
	dev = device_acquire();
	if (!dev) return -2;
	pthread_mutex_lock(&S.m);
	if (!S.chunk) S.chunk = malloc(SOURCE_CHUNK_BYTES);
	S.p = *p;
	S.running = 1;
	S.kind = p->seek_dir ? 2 : 1;
	S.phase = p->seek_dir ? 3 : 1; S.done = 0; S.total = 0; S.cur_hz = p->seek_dir ? p->start_hz : p->from_hz;
	S.started = S.phase_started = mono_s();
	pthread_mutex_unlock(&S.m);
	if (p->seek_dir) LOGD("seek %s from %.1f MHz on %s", p->seek_dir > 0 ? "up" : "down", p->start_hz / 1e6, dev->name);
	else LOGI("scan %.1f-%.1f MHz on %s%s", p->from_hz / 1e6, p->to_hz / 1e6, dev->name, p->identify ? ", identifying stations" : "");
	if (pthread_create(&S.thread, NULL, p->seek_dir ? seek_thread : scan_thread, dev))
	{
		pthread_mutex_lock(&S.m);
		S.running = S.kind = 0;
		pthread_mutex_unlock(&S.m);
		device_release(dev);
		return -2;
	}
	pthread_detach(S.thread);
	return 0;
}

int scan_running(void)
{
	int r;
	pthread_mutex_lock(&S.m);
	r = S.running || S.result ? S.kind : 0;		/* a result not yet handed out counts: the next one's clients must not get it */
	pthread_mutex_unlock(&S.m);
	return r;
}

char *scan_take_result(void)
{
	char *r;
	pthread_mutex_lock(&S.m);
	r = S.result;
	S.result = NULL;
	if (r && !S.running) S.kind = 0;
	pthread_mutex_unlock(&S.m);
	return r;
}

void scan_progress_json(struct jbuf *j)
{
	double now = mono_s();
	pthread_mutex_lock(&S.m);
	jb_obj_begin(j);
	jb_key(j, "running"); jb_bool(j, S.running);
	if (S.running)
	{
		jb_key(j, "phase"); jb_str(j, S.phase == 3 ? "seeking" : (S.phase == 2 ? "identifying" : "measuring"));
		jb_key(j, "done"); jb_int(j, S.done);
		jb_key(j, "total"); jb_int(j, S.total);
		jb_key(j, "mhz"); jb_num(j, S.cur_hz / 1e6);
		jb_key(j, "identify"); jb_bool(j, S.p.identify);
		jb_key(j, "elapsed_s"); jb_num(j, now - S.started);
		jb_key(j, "phase_elapsed_s"); jb_num(j, now - S.phase_started);
	}
	jb_key(j, "last_available"); jb_bool(j, S.last != NULL);
	jb_obj_end(j);
	pthread_mutex_unlock(&S.m);
}

char *scan_last(void)
{
	char *r;
	pthread_mutex_lock(&S.m);
	r = S.last ? strdup(S.last) : NULL;
	pthread_mutex_unlock(&S.m);
	return r;
}
