#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include <time.h>
#include <unistd.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include "scan.h"
#include "devices.h"
#include "json.h"
#include "rds.h"
#include "channel.h"
#include "demod.h"
#include "stereo.h"
#include "log.h"

#define FFT_N			1024							/* 1.5 kHz bins at 1.536 MS/s */
#define CAPTURE_STEP	1100000						/* centre spacing: +-550 kHz of each capture is used */
#define USABLE_HZ		600000
#define DC_GUARD_HZ		8000							/* the RTL2832's spur at the tuner centre */
#define CHAN_HALF_HZ	40000							/* channel power: +-40 kHz around the raster frequency */
#define SKIP_CHUNKS		4								/* after retuning: PLL settling plus transfers in flight */
#define QUEUE_CHUNKS	32								/* 341 ms: the scan thread may be that late on a busy machine */
#define USE_CHUNKS		6								/* 64 ms of signal per capture: a seek */
#define SCAN_CHUNKS		16								/* 171 ms: a band scan */
#define MAX_CHANNELS	512							/* 64..108 MHz is 441 channels */
#define CLEAR_DB		8.0f							/* a station by its level alone: this far over the floor and above both neighbours */
#define LOOK_DB			2.0f							/* anything else this far over the floor is looked at: is there a pilot? */
#define PILOT_LIST_DB	32.0f							/* a pilot this far over the noise density (dB-Hz) makes it a station ... */
#define PILOT_LONG_DB	30.0f							/* (in a look of seconds; the quick one is an eighth of a second) */
#define PILOT_MIN_KHZ	3.5f							/* ... with the deviation a transmitter gives it (6..7.5 kHz, less in the noise) */
#define PILOT_MAX_KHZ	9.0f
#define CARRIER_KHZ		15.0							/* ... and a carrier this close to the channel's frequency */
#define QUIET_DB		-20.0f							/* a noise reading below this is a carrier, pilot or not */
#define IDENT_MAX_S		6.0								/* the longest a capture's stations are looked at */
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
/* The pilot tells: the product swings twice as far as the station taken twice, pilot included (99.8 and 101.6 above: 11.6
   and 13.4 kHz, with the pilot frequencies of both 100.4 and 101.0 in them), a station's own is 7.5 kHz at most.
   107.2, 105.2, 92.5 and 91.1 are where products would be by frequency and level, and read 4.9..6.4 kHz: stations. The
   two pilots in a product add with their momentary phase, so a glance of 1/8 s reads some products (one in four) as a station;
   the seconds of an identification do not. */
#define MIX_PILOT_KHZ	9.0f
#define MIX_PILOT_DB	30.0f		/* the deviation is only read from a pilot this far over the noise */

struct ident
{
	float pilot, noise, reception, nb_db;
	int stereo, if_bw, nb_khz;
	int looked, real;			/* measured; and found to be a station */
	float dbhz, dev;			/* the pilot over the noise density, and its deviation */
	struct rds_info info;
};

/* for every station: the two stations (channel indices, -1 = none) it may be a mixing product of */
static void find_mixing(const float *level, float floor_db, const int *is_station, int nchan, const struct ident *id, int rds, int *ma, int *mb)
{
	int p, a;
	for (p = 0; p < nchan; p++)
	{
		float best = -1e9f;
		int pilot = id[p].dbhz >= MIX_PILOT_DB && id[p].dev >= PILOT_MIN_KHZ;
		ma[p] = mb[p] = -1;
		if (!is_station[p] || (pilot && id[p].dev <= MIX_PILOT_KHZ)) continue;
		for (a = 0; a < nchan; a++)
		{
			int b = 2 * a - p;
			if (a == p || !is_station[a] || level[a] - floor_db < MIX_STRONG_DB) continue;
			if (b < 0 || b >= nchan || b == a || !is_station[b] || abs(a - b) > MIX_SPAN) continue;
			if (level[p] > level[a] - MIX_BELOW_DB || level[p] > level[b] + MIX_OVER_DB) continue;
			if (!pilot)		/* (a double deviation is proof enough; the other product may be in a capture taken with less gain) */
			{
				int o = 2 * b - a;									/* the pair's other product */
				float lo = level[p] - (level[a] - level[b]);		/* where it should be */
				if (lo - floor_db >= MIX_OTHER_DB && o >= 0 && o < nchan && (!is_station[o] || level[o] < lo - MIX_OTHER_TOL)) continue;
			}
			if (rds && id[p].info.pi && id[p].info.pi != id[a].info.pi && id[p].info.pi != id[b].info.pi) continue;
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
	uint8_t *queue;				/* the last QUEUE_CHUNKS chunks: number n is at n % QUEUE_CHUNKS */
	unsigned seq;				/* chunks received since start */
	unsigned taken;				/* chunks the scan thread has taken, or let go */
	unsigned lost;				/* of them the ones overwritten before it came */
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
	memcpy(S.queue + (size_t) (S.seq % QUEUE_CHUNKS) * SOURCE_CHUNK_BYTES, iq, SOURCE_CHUNK_BYTES);
	S.seq++;
	pthread_cond_signal(&S.cv);
	pthread_mutex_unlock(&S.m);
}

/* the next chunk after the one taken last; returns 0 when none comes for a second */
static int next_chunk(uint8_t *out)
{
	struct timespec dl;
	int ok = 0;
	clock_gettime(CLOCK_REALTIME, &dl);
	dl.tv_sec += 1;
	pthread_mutex_lock(&S.m);
	while (S.seq == S.taken && pthread_cond_timedwait(&S.cv, &S.m, &dl) == 0);
	if (S.seq != S.taken)
	{
		if (S.seq - S.taken > QUEUE_CHUNKS) { S.lost += S.seq - S.taken - QUEUE_CHUNKS; S.taken = S.seq - QUEUE_CHUNKS; }
		memcpy(out, S.queue + (size_t) (S.taken % QUEUE_CHUNKS) * SOURCE_CHUNK_BYTES, SOURCE_CHUNK_BYTES);
		S.taken++;
		ok = 1;
	}
	pthread_mutex_unlock(&S.m);
	return ok;
}

/* tune the stick (at rest or running) with the band's centre at fc, and let go what it sent before */
static void tune(struct source *src, uint32_t fc)
{
	src->ops->set_freq(src, fc - 384000);			/* the source adds its +384 kHz offset */
	pthread_mutex_lock(&S.m);
	S.taken = S.seq;
	pthread_mutex_unlock(&S.m);
}

static int cmp_float(const void *a, const void *b)
{
	float x = *(const float *) a, y = *(const float *) b;
	return x < y ? -1 : x > y;
}

/* the power of the channel f Hz from the centre in a sum of spectra, dB per bin against a full-scale tone (Hann window:
   coherent gain 0.5, N^2/4); 0 if it has no bins */
static int channel_power(const double *acc, double f, int blocks, float *level)
{
	double sum = 0;
	int b, n = 0;
	for (b = 0; b < FFT_N; b++)
	{
		double fb = (b - FFT_N / 2) * (1536000.0 / FFT_N);
		if (fabs(fb - f) > CHAN_HALF_HZ || fabs(fb) < DC_GUARD_HZ) continue;
		sum += acc[b]; n++;
	}
	if (n) *level = (float) (10 * log10(sum / n / blocks / ((double) FFT_N * FFT_N * 0.25) + 1e-20));
	return n;
}

/* one capture at centre fc: the power of every channel in its usable part, unless a capture nearer
   to that channel's centre has measured it already (dist) */
static void capture(struct source *src, uint32_t fc, uint32_t from_hz, uint8_t *chunk, float *level, float *dist, int nchan)
{
	double acc[FFT_N];
	int i, k;
	tune(src, fc);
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
		double f = (double) from_hz + i * 100000.0 - fc;
		if (fabs(f) > USABLE_HZ || fabs(f) >= dist[i]) continue;
		if (channel_power(acc, f, USE_CHUNKS * 4, &level[i])) dist[i] = (float) fabs(f);
	}
}

/*
 * Looks: channels of one capture demodulated side by side by the receiver's own code, from the samples in memory
 * (the stick hears 1.5 MHz at once, so all stations of a capture are looked at in the time of one). A look
 * measures the 19 kHz pilot against the noise beside it, the carrier's offset from the channel, and, when
 * asked, reads the station as a listener's receiver would (noise reading, RDS).
 *
 * The pilot is what tells a weak station, or one 100 kHz beside a stronger one, from noise and from that
 * neighbour's sidebands: a power spectrum shows no peak of its own there (90.8 beside 90.9, 7 dB stronger, read
 * -40 dB with its RDS in the band moved away from 90.9 and never made a scan's list).
 */
#define PP_DECIM	96			/* 192 kHz -> 2 kHz around the pilot */
#define PP_TAPS		(2 * PP_DECIM)
#define PP_N		256			/* one spectrum: 128 ms, 7.8 Hz bins */

struct look
{
	int ch, lo, hi;							/* channel index, IF band (kHz below and above the carrier) */
	int full;								/* RDS and noise reading as well */
	int fed, done;							/* chunks taken; no more needed */
	int busy;
	struct channel chan;
	struct demod dem;
	struct stereo st;
	struct rds_state *rds;
	struct rds_info info;
	double carrier; long carrier_n;
	/* pilot probe */
	float pp_re, pp_im, pp_wr, pp_wi;		/* the 19 kHz oscillator */
	float pp_buf[MPX_MAX_OUT + PP_TAPS]; int pp_have;
	float pp_xr[PP_N], pp_xi[PP_N]; int pp_n;
	double pp_pow[PP_N]; int pp_blocks;
	float pilot;							/* pilot over the noise density beside it, dB-Hz; -99 = not yet */
	float pilot_khz;						/* its deviation: 6..7.5 kHz as transmitted, less below the FM threshold */
};

static float pp_win[PP_TAPS], pp_dwin[PP_N];
static pthread_once_t pp_once = PTHREAD_ONCE_INIT;
static void pp_init(void)
{
	int i; double sum = 0;
	for (i = 0; i < PP_TAPS; i++) sum += pp_win[i] = (float) (0.5 - 0.5 * cos(2 * M_PI * (i + 0.5) / PP_TAPS));
	for (i = 0; i < PP_TAPS; i++) pp_win[i] /= (float) sum;
	for (i = 0; i < PP_N; i++) pp_dwin[i] = (float) (0.5 - 0.5 * cos(2 * M_PI * i / PP_N));
}

static struct look *look_new(int ch, int offset_hz, int lo, int hi, int full)
{
	struct look *l = calloc(1, sizeof(*l));
	if (!l) return NULL;
	pthread_once(&pp_once, pp_init);
	l->ch = ch; l->lo = lo; l->hi = hi; l->full = full;
	l->pilot = -99;
	channel_init(&l->chan, 250, -offset_hz);
	channel_set_if_band(&l->chan, lo, hi);
	l->chan.xfade = 0;
	demod_init(&l->dem);
	l->pp_re = 1; l->pp_im = 0;
	l->pp_wr = (float) cos(2 * M_PI * 19000 / MPX_RATE); l->pp_wi = (float) -sin(2 * M_PI * 19000 / MPX_RATE);
	if (full)
	{
		stereo_init(&l->st, 50);
		l->st.blend_enabled = 0;			/* (only its readings are wanted: no need to sort L-R) */
		l->st.use_62k = lo >= 75 && hi >= 75;
		l->rds = rds_create(MPX_RATE);
		if (!l->rds) { free(l); return NULL; }
	}
	return l;
}
static void look_free(struct look *l) { if (l) { if (l->rds) rds_destroy(l->rds); channel_free(&l->chan); free(l); } }

static void pilot_spectrum(struct look *l)
{
	/* a plain DFT of the bins needed: +-15 Hz for the pilot, 100..600 Hz away for the noise */
	double pil = 0, noise = 0;
	int b, i, nn = 0;
	for (b = -77; b <= 77; b++)
	{
		int a = abs(b);
		double re = 0, im = 0, w = -2 * M_PI * b / PP_N, cr = 1, ci = 0, wr = cos(w), wi = sin(w), p;
		if (a > 2 && (a < 13 || (a & 3))) continue;
		for (i = 0; i < PP_N; i++)
		{
			double xr = l->pp_xr[i] * pp_dwin[i], xi = l->pp_xi[i] * pp_dwin[i], t;
			re += xr * cr - xi * ci; im += xr * ci + xi * cr;
			t = cr * wr - ci * wi; ci = cr * wi + ci * wr; cr = t;
		}
		p = l->pp_pow[b + PP_N / 2] += re * re + im * im;
		if (a <= 2) { if (p > pil) pil = p; }
		else { noise += p; nn++; }
	}
	l->pp_blocks++;
	l->pilot_khz = (float) (2 * sqrt(pil / l->pp_blocks) / (PP_N / 2) * (MPX_RATE / 1000.0) / (2 * M_PI));
	/* coherent gain N/2, noise bandwidth 1.5 bins */
	l->pilot = (float) (10 * log10(pil / (noise / nn + 1e-30) * 1.5 * MPX_RATE / PP_DECIM / PP_N + 1e-9));
}

static void look_feed(struct look *l, const uint8_t *iq)
{
	float mpx[MPX_MAX_OUT], audio[2 * (MPX_MAX_OUT / ST_DECIM)];
	int n, i, k;
	channel_process(&l->chan, iq, SOURCE_CHUNK_BYTES / 2);
	n = demod_process(&l->dem, l->chan.out_re, l->chan.out_im, l->chan.out_len, mpx);
	if (l->full)
	{
		rds_process(l->rds, mpx, n);
		stereo_process(&l->st, mpx, n, audio);
	}
	if (l->fed++ == 0) return;				/* the filters fill */
	for (i = 0; i < l->chan.out_len; i++) l->carrier += l->dem.buf[MPX_DECIM_TAPS + i];
	l->carrier_n += l->chan.out_len;
	memcpy(l->pp_buf + l->pp_have, mpx, sizeof(float) * (size_t) n);
	l->pp_have += n;
	for (k = 0; k + PP_TAPS <= l->pp_have; k += PP_DECIM)
	{
		float re = 0, im = 0, cr = l->pp_re, ci = l->pp_im, t;
		for (i = 0; i < PP_TAPS; i++)
		{
			float v = l->pp_buf[k + i] * pp_win[i];
			re += v * cr; im += v * ci;
			t = cr * l->pp_wr - ci * l->pp_wi; ci = cr * l->pp_wi + ci * l->pp_wr; cr = t;
			if (i == PP_DECIM - 1) { float g = 1.5f - 0.5f * (cr * cr + ci * ci); l->pp_re = cr * g; l->pp_im = ci * g; }
		}
		l->pp_xr[l->pp_n] = re; l->pp_xi[l->pp_n] = im;
		if (++l->pp_n == PP_N) { pilot_spectrum(l); l->pp_n = 0; }
	}
	l->pp_have -= k;
	memmove(l->pp_buf, l->pp_buf + k, sizeof(float) * (size_t) l->pp_have);
}
static float look_carrier_khz(const struct look *l) { return l->carrier_n ? (float) (l->carrier / l->carrier_n * (CHAN_RATE / 1000.0) / (2 * M_PI)) : 0; }

/* what a look is to find out, and what it found; the look itself (some 700 KB) exists only while it runs */
struct job
{
	int ch, lo, hi, full;
	int offset_hz;							/* the channel against the capture's centre */
	const uint8_t *iq;
	struct look *l;
	int busy, done, fed;
	float pilot, pilot_khz, carrier_khz, p19, noise;
	int stereo;
	struct rds_info info;
};

struct crew
{
	pthread_mutex_t m;
	pthread_cond_t cv;
	struct job *job;
	int njob;
	int have, end;							/* chunks in memory, no more to come */
};

/* seconds of signal after which a full look has seen enough */
static int look_enough(const struct look *l)
{
	double t = l->fed * (SOURCE_CHUNK_BYTES / 2) / (double) SOURCE_RATE;
	if (!l->full) return 0;
	if (l->info.pi && l->info.ps[0]) return t >= 1.5;
	return t >= 2.5 && !l->info.blocks_ok;		/* not one good block: its name would not come in either */
}

static void *crew_worker(void *arg)
{
	struct crew *w = arg;
	/* the stations being listened to come first (a thread's own nice value: Linux) */
	setpriority(PRIO_PROCESS, (id_t) syscall(SYS_gettid), 10);
	pthread_mutex_lock(&w->m);
	for (;;)
	{
		struct job *j = NULL;
		int i, k, n, open = 0;
		for (i = 0; i < w->njob; i++)
		{
			struct job *q = &w->job[i];
			if (q->done) continue;
			open++;
			if (!q->busy && (q->fed < w->have || w->end) && (!j || q->fed < j->fed)) j = q;
		}
		if (!open) break;
		if (!j) { pthread_cond_wait(&w->cv, &w->m); continue; }
		j->busy = 1;
		n = w->have - j->fed;
		if (n > 16) n = 16;
		pthread_mutex_unlock(&w->m);
		if (!j->l) j->l = look_new(j->ch, j->offset_hz, j->lo, j->hi, j->full);
		for (k = 0; k < n && j->l; k++) look_feed(j->l, j->iq + (size_t) (j->fed + k) * SOURCE_CHUNK_BYTES);
		if (j->l && j->full) rds_get(j->l->rds, &j->l->info);
		pthread_mutex_lock(&w->m);
		j->fed += n;
		j->busy = 0;
		if (!j->l || look_enough(j->l) || (w->end && j->fed == w->have))
		{
			struct look *l = j->l;
			if (l)
			{
				j->pilot = l->pilot; j->pilot_khz = l->pilot_khz; j->carrier_khz = look_carrier_khz(l);
				if (l->full) { j->p19 = l->st.p19_db; j->noise = l->st.n62_db; j->stereo = l->st.pilot; j->info = l->info; }
			}
			j->l = NULL;
			j->done = 1;
			pthread_cond_broadcast(&w->cv);
			pthread_mutex_unlock(&w->m);
			look_free(l);
			pthread_mutex_lock(&w->m);
		}
	}
	pthread_cond_broadcast(&w->cv);
	pthread_mutex_unlock(&w->m);
	return NULL;
}

/* three threads at most, one core left alone */
static int crew_start(struct crew *w, struct job *job, int njob, int have, int end, pthread_t *th)
{
	long cpus = sysconf(_SC_NPROCESSORS_ONLN);
	int n = cpus > 3 ? 3 : (cpus > 1 ? (int) cpus - 1 : 1), i, started = 0;
	pthread_mutex_init(&w->m, NULL);
	pthread_cond_init(&w->cv, NULL);
	w->job = job; w->njob = njob; w->have = have; w->end = end;
	for (i = 0; i < n && njob > 0; i++) started += pthread_create(&th[started], NULL, crew_worker, w) == 0;
	return started;
}
static void crew_join(struct crew *w, pthread_t *th, int n)
{
	int i;
	for (i = 0; i < n; i++) pthread_join(th[i], NULL);
	pthread_mutex_destroy(&w->m);
	pthread_cond_destroy(&w->cv);
}

/* a station's own pilot, and a carrier where the channel is: not a neighbour's sidebands or a carrier between two channels */
static int job_station(const struct job *j, float limit)
{
	return j->pilot >= limit && j->pilot_khz >= PILOT_MIN_KHZ && j->pilot_khz <= PILOT_MAX_KHZ && fabsf(j->carrier_khz) < CARRIER_KHZ;
}

/*
 * The IF bands to try on a channel, by its neighbours' levels against its own: 150 kHz unless one comes near
 * it, and for each neighbour from -14 dB up the band moved away from it (for the pilot and RDS, which need
 * less of the station than its sound does: see shift_band in station.c); both strong: narrow on both sides.
 */
static int bands_for(float below, float above, int band[4][2])
{
	int n = 0, lo = below >= -3 ? 20 : 30, hi = above >= -3 ? 20 : 30;
	if (below < -6 && above < -6) { band[n][0] = 75; band[n++][1] = 75; }
	if (below >= -14 && above < 3) { band[n][0] = lo; band[n++][1] = 100; }
	if (above >= -14 && below < 3) { band[n][0] = 100; band[n++][1] = hi; }
	if (below >= -14 && above >= -14) { band[n][0] = lo; band[n++][1] = hi; }
	return n;
}

/* one capture into memory at fc: chunks of it, 0 if none came; the gain comes down from *gain (index) while the converter clips */
static int grab(struct source *src, uint32_t fc, int *gain, uint8_t *mem, int chunks)
{
	int k, tries;
	tune(src, fc);
	for (tries = 0;; tries++)
	{
		size_t i;
		unsigned rails = 0;
		for (k = 0; k < SKIP_CHUNKS; k++) if (!next_chunk(mem)) return 0;
		if (!next_chunk(mem)) return 0;
		for (i = 0; i < SOURCE_CHUNK_BYTES; i++) rails += mem[i] == 0 || mem[i] == 255;
		if (rails <= SOURCE_CHUNK_BYTES / 2000 || tries >= 8 || *gain <= 0) break;
		/* 0.05 % on the rails is where the mixing products come up; 3 dB down, 6 when it is much */
		{
			int want = src->gains[*gain] - (rails > SOURCE_CHUNK_BYTES / 10 ? 60 : 30);
			while (*gain > 0 && src->gains[*gain] > want) (*gain)--;
			src->ops->set_gain(src, src->gains[*gain]);
		}
	}
	for (k = 1; k < chunks; k++) if (!next_chunk(mem + (size_t) k * SOURCE_CHUNK_BYTES)) break;
	return k;
}

/* the channels' power in a capture from its first chunks, as if taken at the scan's own gain (the band's levels compare) */
static void channel_levels(const uint8_t *iq, int chunks, uint32_t fc, uint32_t from_hz, float gain_off, float *level, float *dist, int *cap, int k, int nchan)
{
	double acc[FFT_N];
	int i, off, blocks = 0;
	memset(acc, 0, sizeof(acc));
	for (off = 0; off + 2 * FFT_N <= chunks * SOURCE_CHUNK_BYTES; off += 2 * FFT_N * 4) { fft_power(iq + off, acc); blocks++; }
	for (i = 0; i < nchan && blocks; i++)
	{
		double f = (double) from_hz + i * 100000.0 - fc;
		if (fabs(f) > USABLE_HZ || fabs(f) >= dist[i]) continue;
		if (channel_power(acc, f, blocks, &level[i])) { level[i] += gain_off; dist[i] = (float) fabs(f); cap[i] = k; }
	}
}

static void *scan_thread(void *arg)
{
	struct device *dev = arg;
	struct source *src = &dev->src;
	struct scan_params p = S.p;
	int nchan = (int) ((p.to_hz - p.from_hz) / 100000) + 1, ncap = 0;
	float *level = calloc((size_t) nchan, sizeof(float));		/* dBFS per channel at the scan's gain, 0 = not measured */
	float *sig = calloc((size_t) nchan, sizeof(float));			/* the same without the noise floor, to compare neighbours by */
	float *dist = calloc((size_t) nchan, sizeof(float));		/* distance of the channel from the capture centre it was taken from */
	int *cap = calloc((size_t) nchan, sizeof(int));				/* the capture it was taken from */
	int *clear = calloc((size_t) nchan, sizeof(int));			/* stands out by its level */
	int *is_station = calloc((size_t) nchan, sizeof(int));
	int *mix_a = calloc((size_t) nchan, sizeof(int)), *mix_b = calloc((size_t) nchan, sizeof(int));
	struct ident *id = calloc((size_t) nchan, sizeof(*id));
	struct job *jobs = NULL, **best = calloc((size_t) nchan, sizeof(*best));
	uint8_t *mem = NULL;
	int *gain = NULL, *got = NULL;
	struct timespec t0, t1;
	uint32_t fc;
	int i, k, n, captures = 0, nst = 0, nmix = 0, njob = 0, nweak = 0, g0 = -1, started = 0;
	struct crew crew;
	pthread_t th[3];
	struct jbuf j;
	char tmp[64];
	float floor_db = 0;

	clock_gettime(CLOCK_MONOTONIC, &t0);
	if (nchan > MAX_CHANNELS) nchan = MAX_CHANNELS;
	for (i = 0; i < nchan; i++) dist[i] = 1e9f;
	for (fc = p.from_hz + 550000; fc - 550000 <= p.to_hz; fc += CAPTURE_STEP) ncap++;
	mem = malloc((size_t) ncap * SCAN_CHUNKS * SOURCE_CHUNK_BYTES);
	gain = calloc((size_t) ncap, sizeof(int)); got = calloc((size_t) ncap, sizeof(int));
	fft_init();
	src->tune_offset = SOURCE_RATE / 4;
	src->tuner_bw = 0;
	for (i = 0; i < src->gain_count; i++) if (g0 < 0 || abs(src->gains[i] - p.gain_tenth_db) < abs(src->gains[g0] - p.gain_tenth_db)) g0 = i;
	src->ops->set_gain(src, p.gain_tenth_db);
	S.seq = S.taken = S.lost = 0;
	src->ops->set_freq(src, p.from_hz + USABLE_HZ - 384000);		/* the source adds its +384 kHz offset: centre the tuner itself */
	if (mem && gain && got && src->ops->start(src, on_chunk, NULL) == 0)
	{
		started = 1;
		for (k = 0, fc = p.from_hz + 550000; k < ncap; k++, fc += CAPTURE_STEP)
		{
			uint8_t *m = mem + (size_t) k * SCAN_CHUNKS * SOURCE_CHUNK_BYTES;
			progress(1, k, ncap, fc);
			gain[k] = g0;
			got[k] = grab(src, fc, &gain[k], m, SCAN_CHUNKS);
			channel_levels(m, got[k], fc, p.from_hz, g0 >= 0 ? (src->gains[g0] - src->gains[gain[k]]) / 10.0f : 0, level, dist, cap, k, nchan);
			if (gain[k] != g0) src->ops->set_gain(src, src->gains[g0]);
			captures++;
		}
		if (!p.identify) { src->ops->stop(src); started = 0; }
	}
	else LOGE("scan: cannot start %s", dev->name);

	/* stations by their level: 8 dB above the floor and above both neighbours */
	{
		float sorted[MAX_CHANNELS];
		for (n = i = 0; i < nchan; i++) if (dist[i] < 1e8f) sorted[n++] = level[i];
		qsort(sorted, (size_t) n, sizeof(float), cmp_float);
		floor_db = n ? sorted[n / 5] : 0;
	}
	for (i = 0; i < nchan; i++)
	{
		float l = level[i], lo = i > 0 ? level[i - 1] : -200, hi = i + 1 < nchan ? level[i + 1] : -200;
		double over = pow(10, l / 10) - pow(10, floor_db / 10), least = 0.1 * pow(10, floor_db / 10);
		is_station[i] = clear[i] = dist[i] < 1e8f && l > floor_db + CLEAR_DB && l > lo && l >= hi;
		sig[i] = dist[i] < 1e8f ? (float) (10 * log10(over > least ? over : least)) : -200;
	}

	/* and by a look at every channel with something on it: the weak ones and those beside a stronger one are stations if
	   there is a pilot of their own; the clear ones for how well they come in, the IF band that suits them best, and the
	   mixing products among them */
	jobs = calloc((size_t) nchan * 4, sizeof(*jobs));
	for (i = 0; jobs && i < nchan; i++)
	{
		int band[4][2], nb;
		if (dist[i] > 1e8f || got[cap[i]] < SCAN_CHUNKS || level[i] < floor_db + LOOK_DB) continue;
		nb = bands_for(i > 0 ? sig[i - 1] - sig[i] : -99, i + 1 < nchan ? sig[i + 1] - sig[i] : -99, band);
		for (k = 0; k < nb; k++)
		{
			struct job *q = &jobs[njob++];
			q->ch = i; q->lo = band[k][0]; q->hi = band[k][1];
			q->offset_hz = (int) ((int64_t) p.from_hz + i * 100000 - (int64_t) (p.from_hz + 550000 + (uint32_t) cap[i] * CAPTURE_STEP));
			q->iq = mem + (size_t) cap[i] * SCAN_CHUNKS * SOURCE_CHUNK_BYTES;
		}
	}
	n = crew_start(&crew, jobs, njob, SCAN_CHUNKS, 1, th);
	crew_join(&crew, th, n);
	for (k = 0; n && k < njob; k++)
	{
		struct job *q = &jobs[k];
		/* (the wider band when two are close: RDS needs the width) */
		if (fabsf(q->carrier_khz) < CARRIER_KHZ && (!best[q->ch] || q->pilot > best[q->ch]->pilot + (q->lo + q->hi < 100 ? 3 : 0))) best[q->ch] = q;
		LOGD("scan: %.1f MHz %d/%d: pilot %.1f dB-Hz, carrier %+.1f kHz, %.1f dB over the floor, dev %.1f%s", (p.from_hz + q->ch * 100000.0) / 1e6, q->lo, q->hi,
				q->pilot, q->carrier_khz, level[q->ch] - floor_db, q->pilot_khz, clear[q->ch] ? ", clear" : "");
	}
	for (i = 0; i < nchan; i++)
	{
		if (!clear[i] && best[i] && job_station(best[i], p.identify ? PILOT_LONG_DB - 2 : PILOT_LIST_DB)) is_station[i] = 1;
		if (id && best[i]) { id[i].dbhz = best[i]->pilot; id[i].dev = best[i]->pilot_khz; }
		nst += is_station[i];
	}

	/* identification: the stations of a capture side by side, until each has its RDS */
	if (id && p.identify && started)
	{
		const int maxch = (int) (IDENT_MAX_S * SOURCE_RATE / (SOURCE_CHUNK_BYTES / 2));
		uint8_t *live = realloc(mem, (size_t) maxch * SOURCE_CHUNK_BYTES);
		int found = 0;
		if (live) mem = live;
		for (k = 0, fc = p.from_hz + 550000; live && k < ncap; k++, fc += CAPTURE_STEP)
		{
			struct job full[2 * (USABLE_HZ / 100000) + 1];
			int nf = 0, have, open;
			memset(full, 0, sizeof(full));
			for (i = 0; i < nchan; i++) if (is_station[i] && cap[i] == k)
			{
				struct job *q = &full[nf++];
				q->ch = i; q->full = 1; q->iq = live;
				q->lo = best[i] ? best[i]->lo : 75; q->hi = best[i] ? best[i]->hi : 75;
				q->offset_hz = (int) ((int64_t) p.from_hz + i * 100000 - (int64_t) fc);
			}
			if (!nf) continue;
			progress(2, found, nst, p.from_hz + (uint32_t) full[0].ch * 100000u);
			if (g0 >= 0) src->ops->set_gain(src, src->gains[gain[k]]);
			if (!grab(src, fc, &gain[k], live, 1)) continue;
			n = crew_start(&crew, full, nf, 1, 0, th);
			for (have = 1, open = nf; n && open && have < maxch && next_chunk(live + (size_t) have * SOURCE_CHUNK_BYTES);)
			{
				int first = -1;
				pthread_mutex_lock(&crew.m);
				crew.have = ++have;
				for (open = i = 0; i < nf; i++) if (!full[i].done) { open++; if (first < 0) first = i; }
				pthread_cond_broadcast(&crew.cv);
				pthread_mutex_unlock(&crew.m);
				if (open && have % 16 == 0) progress(2, found + nf - open, nst, p.from_hz + (uint32_t) full[first].ch * 100000u);
			}
			pthread_mutex_lock(&crew.m);
			crew.end = 1;
			pthread_cond_broadcast(&crew.cv);
			pthread_mutex_unlock(&crew.m);
			crew_join(&crew, th, n);
			found += nf;
			for (i = 0; i < nf; i++)
			{
				struct job *q = &full[i];
				struct ident *d = &id[q->ch];
				int c = q->ch, b;
				float nb[4] = { -99, -99, -99, -99 };
				d->looked = n > 0;
				d->dbhz = q->pilot; d->dev = q->pilot_khz;
				d->pilot = q->p19 - q->noise; d->noise = q->noise; d->stereo = q->stereo; d->info = q->info;
				/* the strongest neighbour up to 200 kHz away, and the IF the station would get */
				d->nb_db = -99;
				for (b = -2; b <= 2; b++) if (b && c + b >= 0 && c + b < nchan && dist[c + b] < 1e8f)
				{
					float rel = sig[c + b] - sig[c];
					if (rel > d->nb_db) { d->nb_db = rel; d->nb_khz = b * 100; }
					nb[b < 0 ? b + 2 : b + 1] = rel;
				}
				d->if_bw = station_if_width(nb, p.cancel);
				d->reception = station_reception(q->noise, nb, p.cancel);
				if (d->if_bw > 150 && q->noise > -44) d->if_bw = 150;
				/* what a longer look says: a pilot, a programme; or a quiet carrier (mono, without RDS) */
				d->real = job_station(q, PILOT_LONG_DB) || (q->info.pi && fabsf(q->carrier_khz) < CARRIER_KHZ)
					|| (clear[c] && q->noise < QUIET_DB && fabsf(q->carrier_khz) < CARRIER_KHZ);
				LOGD("scan: %.1f MHz %d/%d for %.1f s: pilot %.1f dB-Hz, carrier %+.1f kHz, noise %.1f dB, dev %.1f, PI %04X '%s', blocks %u/%u%s%s", (p.from_hz + c * 100000.0) / 1e6,
						q->lo, q->hi, q->fed * (SOURCE_CHUNK_BYTES / 2) / (double) SOURCE_RATE, q->pilot, q->carrier_khz, q->noise, q->pilot_khz, q->info.pi, q->info.ps,
						q->info.blocks_ok, q->info.blocks_bad, clear[c] ? ", clear" : "", d->real ? "" : ": not a station");
			}
		}
		src->ops->stop(src);
		started = 0;
	}
	if (started) src->ops->stop(src);

	if (id) find_mixing(level, floor_db, is_station, nchan, id, p.identify, mix_a, mix_b);
	for (nst = i = 0; i < nchan; i++)
	{
		if (id && is_station[i] && id[i].looked && !id[i].real && mix_a[i] < 0) is_station[i] = 0;
		nst += is_station[i];
		nmix += mix_a[i] >= 0;
		nweak += is_station[i] && !clear[i];
	}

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
		if (id && best[i]) { jb_key(&j, "pilot_dbhz"); jb_num(&j, id[i].dbhz); }
		jb_key(&j, "clear"); jb_bool(&j, clear[i]);
		if (id && id[i].looked)
		{
			const struct rds_info *info = &id[i].info;
			jb_key(&j, "pilot_db"); jb_num(&j, id[i].pilot);
			jb_key(&j, "noise_db"); jb_num(&j, id[i].noise);
			jb_key(&j, "blend_noise_db"); jb_num(&j, id[i].reception);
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
	device_release(dev);
	snprintf(tmp, sizeof(tmp), " (%d of them probably mixing products)", nmix);
	if (S.lost) LOGW("scan: %u blocks of samples lost, the machine is busy", S.lost);
	LOGI("scan %.1f-%.1f MHz done: %d captures, %d stations%s, %d of them weak or beside a stronger one, %.1f s", p.from_hz / 1e6, p.to_hz / 1e6,
			captures, nst, nmix ? tmp : "", nweak, t1.tv_sec - t0.tv_sec + (t1.tv_nsec - t0.tv_nsec) * 1e-9);

	pthread_mutex_lock(&S.m);
	S.result = j.p;				/* handed to the HTTP thread, which frees it */
	free(S.last);
	S.last = j.p ? strdup(j.p) : NULL;
	S.running = 0;
	S.phase = 0;
	if (!S.result) S.kind = 0;	/* (else until it has been taken) */
	pthread_mutex_unlock(&S.m);
	free(mem); free(gain); free(got); free(jobs); free(best);
	free(level); free(sig); free(dist); free(cap); free(clear); free(is_station); free(mix_a); free(mix_b); free(id);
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
	S.seq = S.taken = S.lost = 0;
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
	if (!S.queue) S.queue = malloc((size_t) QUEUE_CHUNKS * SOURCE_CHUNK_BYTES);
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
