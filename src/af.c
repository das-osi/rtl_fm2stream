/* AF following, see af.h. Everything here runs in the station's DSP thread. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <pthread.h>
#include "station.h"
#include "fft.h"
#include "log.h"

extern void http_wake(void);

#define AF_BETTER_DB		3.0f	/* an AF must be this much better (noise reading) to be taken, twice in a row */
#define AF_BAD_S			10		/* ... for this long, before a check is brought forward or the only receiver searches */
#define AF_FIRST_S			10.0	/* the first check after the start (or after a listener came back) */
#define AF_SWEEP_S			5.0		/* checks this far apart until every AF heard has been measured once */
#define AF_DROP_DB			6.0f	/* reception this much worse than at the last check, */
#define AF_DROP_S			5		/* for this long: check now */
#define AF_HUNT_FIRST_S		30.0	/* no single-receiver search during the first seconds */
#define AF_HUNT_GAP_S		120.0	/* nor more often than this */
#ifndef AF_HOLD_S
#define AF_HOLD_S			600.0	/* an AF where a check found nothing usable is left alone this long, */
#endif
#define AF_HOLD_MAX_S		7200.0	/* doubling with every further such check, up to this */
#define AF_GOOD_DB			-45.0f	/* noise reading of good reception (mostly stereo): checks 4x as far apart */
#define AF_FAIR_DB			-38.0f	/* fair: 2x */
#define AF_PROBE_TIMEOUT_S	2.0
#define AF_REQUEST_TIMEOUT_S 5.0
#define MEAS_MIN_CHUNKS		188		/* spare receiver: 2 s per frequency (about 20 noise readings) */
#define MEAS_MAX_CHUNKS		235		/* ... 2.5 s when the PI has not come in yet */
#define HUNT_MIN_CHUNKS		70		/* single receiver: 0.75 s, the audio is paused meanwhile */
#define HUNT_MAX_CHUNKS		113		/* ... 1.2 s at most */
#define HUNT_SETTLE_CHUNKS	40		/* after the final retune: the stereo decoder's readings settle */
#define HUNT_MAX_FAILS		2		/* an AF that had nothing this often in a row is not searched with the only stick */
#define MEAS_PI_MIN_CHUNKS	20		/* the IF rules have had their first look (chunk 14) */
#define MEAS_NARROW_SKIP	12		/* after narrowing for the noise reading: the filters cross-fade */
#define MEAS_NARROW_MIN		47		/* ... then at least 0.5 s of readings (5 blocks) */
#define CLIP_CHECK_CHUNKS	24		/* the spare receiver checks the ADC for clipping after 0.25 s */
#define CLIP_LIMIT			0.0005
#define MEAS_PEAK_UP		64		/* the spare receiver: below this peak (of 128), more gain for a weak AF, */
#define MEAS_UP_MAX_DB		12.0	/* up to this much more than the station runs at, in one go */
#define ALIGN_TIMEOUT_S		12.0
#define XF_FRAMES			4096	/* cross-fade, 85 ms */

static struct rx *probe(struct station *s) { return &s->rx[!s->act]; }
static double mhz(uint32_t f) { return f / 1e6; }

const char *af_state_name(int state)
{
	static const char *names[] = { "off", "waiting", "requesting", "measuring", "confirming", "aligning", "cross-fading",
								   "fading out", "searching", "settling" };
	return state >= 0 && state < (int) (sizeof(names) / sizeof(names[0])) ? names[state] : "?";
}

static struct af_freq *find_freq(struct af *a, uint32_t freq, int add)
{
	int i;
	for (i = 0; i < a->nf; i++) if (a->f[i].freq == freq) return &a->f[i];
	if (!add || a->nf >= AF_MAX_FREQS || freq < 87500000 || freq > 108000000) return NULL;
	memset(&a->f[a->nf], 0, sizeof(a->f[0]));
	a->f[a->nf].freq = freq;
	return &a->f[a->nf++];
}

/* --- the AF memory --- */

#define MEM_PROGRAMMES		64
#define MEM_SAVE_S			60.0		/* the file at most this often while running */
static struct mem_entry { uint16_t pi; int nf; double used; struct af_freq f[AF_MAX_FREQS]; } mem[MEM_PROGRAMMES];
static int nmem, mem_changed;
static double mem_saved_at;
static pthread_mutex_t mem_m = PTHREAD_MUTEX_INITIALIZER;

static int mem_path(char *buf, size_t len)
{
	const char *d = getenv("STATE_DIRECTORY");
	size_t n;
	if (!d || !*d) return -1;
	n = strcspn(d, ":");				/* systemd lists several, separated by colons */
	if (n + 8 > len) return -1;
	memcpy(buf, d, n);
	strcpy(buf + n, "/af.txt");
	return 0;
}

static void mem_write_locked(void)
{
	char path[512], tmp[520];
	FILE *fp;
	double now = now_s();
	time_t wall = time(NULL);
	int i, k;
	if (mem_path(path, sizeof(path))) return;
	snprintf(tmp, sizeof(tmp), "%s.new", path);
	if (!(fp = fopen(tmp, "w"))) { LOGE("AF memory: cannot write %s", tmp); return; }
	fprintf(fp, "# rtl_fm2stream AF memory: programme PI, frequency, last noise reading (0 = none), PI found there,\n"
				"# when measured, by (1 spare stick, 2 retune), checks in a row with nothing usable, held until (unix time, 0 = no)\n");
	for (i = 0; i < nmem; i++)
		for (k = 0; k < mem[i].nf; k++)
		{
			const struct af_freq *f = &mem[i].f[k];
			fprintf(fp, "%04X %u %.1f %04X %lld %d %d %lld\n", mem[i].pi, f->freq / 1000, f->q_db, f->pi,
					f->at > 0 ? (long long) (wall - (now - f->at)) : 0LL, f->how, f->fails,
					f->hold_until > now ? (long long) (wall + (f->hold_until - now)) : 0LL);
		}
	if (fclose(fp) || rename(tmp, path)) { LOGE("AF memory: cannot write %s", path); return; }
	mem_changed = 0;
	mem_saved_at = now;
}

void af_mem_save(void)
{
	pthread_mutex_lock(&mem_m);
	if (mem_changed) mem_write_locked();
	pthread_mutex_unlock(&mem_m);
}

static struct mem_entry *mem_find(uint16_t pi, int add)
{
	int i, old = 0;
	for (i = 0; i < nmem; i++) if (mem[i].pi == pi) return &mem[i];
	if (!add) return NULL;
	if (nmem < MEM_PROGRAMMES) i = nmem++;
	else { for (i = 1; i < nmem; i++) if (mem[i].used < mem[old].used) old = i; i = old; }	/* the longest unused goes */
	memset(&mem[i], 0, sizeof(mem[i]));
	mem[i].pi = pi;
	return &mem[i];
}

void af_mem_load(void)
{
	char path[512], line[160];
	FILE *fp;
	double now = now_s();
	time_t wall = time(NULL);
	int n = 0;
	if (mem_path(path, sizeof(path))) { LOGI("AF memory: kept while running only (no STATE_DIRECTORY)"); return; }
	if (!(fp = fopen(path, "r"))) { LOGI("AF memory: %s (new)", path); return; }
	pthread_mutex_lock(&mem_m);
	while (fgets(line, sizeof(line), fp))
	{
		unsigned pi, khz, fpi;
		float q;
		long long at, hold;
		int how, fails;
		struct mem_entry *e;
		struct af_freq *f;
		if (line[0] == '#' || sscanf(line, "%x %u %f %x %lld %d %d %lld", &pi, &khz, &q, &fpi, &at, &how, &fails, &hold) != 8) continue;
		if (!pi || pi > 0xFFFF || khz < 87500 || khz > 108000 || !(e = mem_find((uint16_t) pi, 1)) || e->nf >= AF_MAX_FREQS) continue;
		f = &e->f[e->nf++];
		memset(f, 0, sizeof(*f));
		f->freq = khz * 1000u;
		if (at > 0 && at <= wall)
		{
			f->q_db = q;
			f->pi = (uint16_t) fpi;
			f->at = now - (double) (wall - at);
			if (f->at <= 0) f->at = 1e-3;		/* longer ago than this machine has been up: still "measured" */
			f->how = how;
		}
		f->fails = fails;
		if (hold > wall) f->hold_until = now + (double) (hold - wall);
		e->used = now;
		n++;
	}
	fclose(fp);
	LOGI("AF memory: %s, %d frequencies of %d programmes", path, n, nmem);
	pthread_mutex_unlock(&mem_m);
}

/* the station's list into the memory (DSP thread, now and then, and at the stop) */
static void remember(struct station *s)
{
	struct af *a = &s->af;
	struct mem_entry *e;
	double now = now_s();
	if (!a->pi) return;
	pthread_mutex_lock(&mem_m);
	if ((e = mem_find(a->pi, 1)) != NULL)
	{
		if (e->nf != a->nf || memcmp(e->f, a->f, sizeof(a->f[0]) * (size_t) a->nf)) mem_changed = 1;
		e->nf = a->nf;
		memcpy(e->f, a->f, sizeof(a->f[0]) * (size_t) a->nf);
		e->used = now;
	}
	if (mem_changed && now - mem_saved_at >= MEM_SAVE_S) mem_write_locked();
	pthread_mutex_unlock(&mem_m);
	a->remembered_at = now;
}

/* what is known of the programme, once its PI is: the frequencies and, where the station has not
   measured them itself yet, the last measurements and holds */
static void recall(struct station *s)
{
	struct af *a = &s->af;
	struct mem_entry *e;
	int i, n = 0;
	pthread_mutex_lock(&mem_m);
	if ((e = mem_find(a->pi, 0)) != NULL)
		for (i = 0; i < e->nf; i++)
		{
			const struct af_freq *m = &e->f[i];
			struct af_freq *f = find_freq(a, m->freq, 1);
			if (!f) continue;
			n++;
			if (f->at == 0 && m->at > 0) { f->q_db = m->q_db; f->pi = m->pi; f->at = m->at; f->how = m->how; }
			if (f->at == m->at || f->at == 0) { f->fails = m->fails; if (m->hold_until > f->hold_until) f->hold_until = m->hold_until; }
		}
	pthread_mutex_unlock(&mem_m);
	if (n) LOGI("%.1f MHz: %d frequencies of PI %04X from the AF memory", mhz(s->freq), n, a->pi);
}

void af_stop(struct station *s)
{
	if (s->af.state != AF_OFF) remember(s);
}

void af_init(struct station *s)
{
	struct af *a = &s->af;
	double now = now_s();
	memset(a, 0, sizeof(*a));
	a->state = s->cfg.af ? AF_WAIT : AF_OFF;
	find_freq(a, s->home_freq, 1);
	a->next_at = a->first_at = now + AF_FIRST_S;
	a->started = a->remembered_at = now;
	a->state_at = now;
	a->hunt_after = now + AF_HUNT_FIRST_S;
}

/*
 * The frequencies to check: the programme's others, least recently measured first. For the
 * single-receiver search (hunt), which pauses the audio, only those that are worth the pause:
 * one that had nothing twice in a row (10 min apart, see the holds) is left to the background
 * check on a spare stick.
 */
static int pick(struct station *s, uint32_t *out, int max, int hunt)
{
	struct af *a = &s->af;
	double now = now_s();
	int idx[AF_MAX_FREQS], n = 0, i, j;
	for (i = 0; i < a->nf; i++)
	{
		const struct af_freq *f = &a->f[i];
		if (f->freq == s->freq) continue;
		if (now < f->hold_until) continue;			/* nothing usable there lately */
		if (hunt && f->fails >= HUNT_MAX_FAILS) continue;
		for (j = n; j > 0 && a->f[idx[j - 1]].at > f->at; j--) idx[j] = idx[j - 1];
		idx[j] = i;
		n++;
	}
	if (n > max) n = max;
	for (i = 0; i < n; i++) out[i] = a->f[idx[i]].freq;
	return n;
}

/* an AF heard but never measured, and not on hold (the first sweep after tuning in) */
static int unmeasured(struct station *s)
{
	struct af *a = &s->af;
	double now = now_s();
	int i;
	for (i = 0; i < a->nf; i++)
		if (a->f[i].freq != s->freq && a->f[i].at < a->started && now >= a->f[i].hold_until) return 1;
	return 0;
}

/*
 * How long until the next check: --af-interval while the reception is poor, twice that when it
 * is fair, four times when it is good (a better AF matters less, and every check costs a second
 * chain's CPU and holds a stick). Poor reception for AF_BAD_S brings a check forward anyway.
 */
static double af_interval(struct station *s)
{
	int n;
	float q = rx_quality(station_rx(s), &n);
	double base = s->cfg.af_interval_s;
	if (n < 8) return base;
	if (q <= AF_GOOD_DB) return 4 * base;
	if (q <= AF_FAIR_DB) return 2 * base;
	return base;
}

/* --- measuring one frequency on a chain --- */

static void meas_start(struct station *s, struct rx *r, uint32_t freq, int offset_tune, int min_chunks, int max_chunks)
{
	struct af_meas *m = &s->af.m;
	m->r = r;
	m->freq = freq;
	m->offset_tune = offset_tune;
	m->min_chunks = min_chunks;
	m->max_chunks = max_chunks;
	m->done = 0;
	m->gain_downs = m->gain_ups = 0;
	/* every frequency starts at the station's gain (the last one may have stepped it) */
	if (r != station_rx(s) && r->dev && r->dev->src.gain_count) agc_init(&r->agc, &r->dev->src, 0, s->af.probe_gain, s->cfg.max_gain_tenth_db, 1);
	m->q_db = 0;
	m->pi = 0;
	m->narrowed = m->phase = 0;
	r->if_floor = 150;			/* the PI is wanted: no RDS at 80 kHz and below (a neighbour 100 kHz away would get 60) */
	rx_tune(s, r, freq, offset_tune);
}

static void meas_step(struct station *s, struct rx *r)
{
	struct af *a = &s->af;
	struct af_meas *m = &a->m;
	struct rds_info info;
	struct af_freq *f;
	float q;
	int n;
	if (m->r != r || m->done || r->skip || r->fresh) return;
	/* a strong AF overloads the spare receiver at the gain that suits a weak current frequency */
	if (r != station_rx(s) && r->chunks_done == CLIP_CHECK_CHUNKS && r->bytes && (double) r->rails / r->bytes > CLIP_LIMIT
			&& m->gain_downs < 4 && r->agc.src && r->agc.src->gain_count > 1 && r->agc.index > 0)
	{
		char why[80];
		snprintf(why, sizeof(why), "AF check, %.2f%% clipping on %.1f MHz", 100.0 * r->rails / r->bytes, mhz(m->freq));
		agc_step(&r->agc, -3, why);
		m->gain_downs++;
		m->narrowed = m->phase = 0;
		r->if_floor = 150;
		rx_tune(s, r, m->freq, m->offset_tune);		/* and measure again */
		return;
	}
	/* and a weak one gets more gain than the station runs at, as it would once it plays there (that gain is
	   often held down by strong neighbours of the current frequency, and at low gain the tuner's own
	   noise hides a weak AF): up to MEAS_UP_MAX_DB, keeping 6 dB of headroom like the AGC */
	if (r != station_rx(s) && r->chunks_done == CLIP_CHECK_CHUNKS && !m->gain_ups && !m->gain_downs && r->peak > 0 && r->peak < MEAS_PEAK_UP
			&& r->agc.src && r->agc.src->gain_count > 1)
	{
		double room = 20.0 * log10((double) MEAS_PEAK_UP / r->peak);
		int target = agc_gain(&r->agc) + (int) lrint(10.0 * (room < MEAS_UP_MAX_DB ? room : MEAS_UP_MAX_DB)), j, steps = 0;
		for (j = r->agc.index + 1; j < r->agc.src->gain_count && r->agc.src->gains[j] <= target; j++) steps++;
		if (steps)
		{
			char why[80];
			snprintf(why, sizeof(why), "AF check, peak %d/128 on %.1f MHz", r->peak, mhz(m->freq));
			agc_step(&r->agc, steps, why);
			m->gain_ups++;
			m->narrowed = m->phase = 0;
			r->if_floor = 150;
			rx_tune(s, r, m->freq, m->offset_tune);
			return;
		}
	}
	/*
	 * Two things are read: the PI, which needs RDS and so an IF of 150 kHz or more (if_floor), and the
	 * noise, at the width the station itself would get there: a neighbour 100 kHz away gets 60 kHz,
	 * and through 150 kHz it would make the frequency read as bad as -32 dB where it plays at -45.
	 * So once the PI is in (or not coming), the IF goes to that width and the noise is read afresh.
	 */
	rds_get(r->rds, &info);
	if (info.pi) m->pi = info.pi;
	if (m->phase == 0)
	{
		if ((int) r->chunks_done < MEAS_PI_MIN_CHUNKS || (!m->pi && (int) r->chunks_done < m->max_chunks)) return;
		m->phase = 1;
		if (r->if_natural && r->if_natural < r->chan.if_bw_khz)
		{
			r->if_floor = 0;
			rx_set_if_now(r, r->if_natural);
			m->narrowed = (int) r->chunks_done;
			return;
		}
	}
	if (m->narrowed)
	{
		int noise = m->min_chunks / 2 > MEAS_NARROW_MIN ? m->min_chunks / 2 : MEAS_NARROW_MIN;
		if ((int) r->chunks_done == m->narrowed + MEAS_NARROW_SKIP) r->qn = r->qpos = 0;	/* the filters' cross-fade is over */
		if ((int) r->chunks_done < m->narrowed + MEAS_NARROW_SKIP + noise) return;
	}
	else if ((int) r->chunks_done < m->min_chunks) return;
	q = rx_quality(r, &n);
	m->q_db = n >= 3 ? q : 0;
	m->done = 1;
	if ((f = find_freq(a, m->freq, 0)) != NULL)
	{
		f->q_db = m->q_db;
		f->pi = m->pi;
		f->at = now_s();
		f->how = r == station_rx(s) ? 2 : 1;
		if (m->freq != s->freq)
		{
			if (a->pi && m->pi == a->pi) { f->fails = 0; f->hold_until = 0; }
			else
			{
				/* not receivable, or another programme: try again later, later each time */
				double hold = AF_HOLD_S * (double) (1 << (f->fails < 4 ? f->fails : 4));
				f->fails++;
				f->hold_until = f->at + (hold < AF_HOLD_MAX_S ? hold : AF_HOLD_MAX_S);
			}
		}
	}
	LOGD("%.1f MHz: AF %.1f MHz: noise %.1f dB at %d kHz IF, PI %04X (%d readings, gain %.1f dB, %.2f%% clipping)", mhz(s->home_freq), mhz(m->freq), m->q_db,
			r->chan.if_bw_khz, m->pi, n, agc_gain(&r->agc) / 10.0, r->bytes ? 100.0 * r->rails / r->bytes : 0.0);
}

/* --- the check on a spare receiver --- */

static void end_check(struct station *s)
{
	struct af *a = &s->af;
	if (probe(s)->dev) station_release_rx(s, probe(s));
	a->m.r = NULL;
	a->q_ref = 0;					/* taken afresh from the next readings (af_second) */
	a->drop_s = a->drop_seen = 0;
	a->state = AF_WAIT;
	a->state_at = now_s();
	a->next_at = a->state_at + af_interval(s);
}

static void start_check(struct station *s)
{
	struct af *a = &s->af;
	struct rx *p = probe(s), *r = station_rx(s);
	char list[160] = "";
	int i;
	if (!p->dev) { a->state = AF_WAIT; a->next_at = now_s() + af_interval(s); return; }
	a->plan[0] = s->freq;
	a->nplan = 1 + pick(s, a->plan + 1, AF_PER_CYCLE, 0);
	if (a->nplan < 2) { end_check(s); return; }
	/* the probe measures at the gain the station runs at (stepped down if that clips) */
	a->probe_gain = r->agc.src && r->agc.src->gain_count ? agc_gain(&r->agc) : s->cfg.gain_tenth_db;
	agc_init(&p->agc, &p->dev->src, 0, a->probe_gain, s->cfg.max_gain_tenth_db, 1);
	p->chan.dc_re = p->chan.dc_im = 0;		/* another stick, another DC offset */
	for (i = 1; i < a->nplan; i++) snprintf(list + strlen(list), sizeof(list) - strlen(list), " %.1f", mhz(a->plan[i]));
	LOGD("%.1f MHz: AF check on %s:%s", mhz(s->freq), p->dev->name, list);
	a->iplan = 0;
	a->state = AF_MEASURE;
	a->state_at = now_s();
	meas_start(s, p, a->plan[0], 1, MEAS_MIN_CHUNKS, MEAS_MAX_CHUNKS);
}

static void begin_align(struct station *s, float q)
{
	struct af *a = &s->af;
	struct rx *p = probe(s);
	double now = now_s();
	a->best_db = q;
	LOGI("%.1f MHz: AF %.1f MHz is better (noise %.1f dB against %.1f dB, measured twice), switching over",
			mhz(s->freq), mhz(a->best), q, a->cur_db);
	p->if_floor = 0;
	rx_tune(s, p, a->best, 0);				/* as the station is configured: it is going to carry the programme */
	p->agc.enabled = s->cfg.agc && p->agc.src && p->agc.src->gain_count >= 2;
	a->m.r = NULL;
	a->state = AF_ALIGN;
	a->state_at = now;
	a->align_until = now + ALIGN_TIMEOUT_S;
	a->align_try_at = 0;
}

static void probe_next(struct station *s)
{
	struct af *a = &s->af;
	struct rx *p = probe(s);
	if (a->iplan == 0) a->cur_db = a->m.q_db;		/* 0 = no reading at all: anything measurable beats it */
	if (++a->iplan < a->nplan)
	{
		meas_start(s, p, a->plan[a->iplan], 1, MEAS_MIN_CHUNKS, MEAS_MAX_CHUNKS);
		return;
	}
	if (a->state == AF_MEASURE)
	{
		uint32_t best = 0;
		float bq = 0;
		char txt[256];
		int i;
		snprintf(txt, sizeof(txt), "%.1f: %.1f", mhz(a->plan[0]), a->cur_db);
		for (i = 1; i < a->nplan; i++)
		{
			const struct af_freq *f = find_freq(a, a->plan[i], 0);
			if (!f) continue;
			snprintf(txt + strlen(txt), sizeof(txt) - strlen(txt), ", %.1f: %.1f%s", mhz(f->freq), f->q_db, f->pi == a->pi ? "" : (f->pi ? " (other PI)" : " (no PI)"));
			if (f->pi == a->pi && f->q_db != 0 && (!best || f->q_db < bq)) { best = f->freq; bq = f->q_db; }
		}
		LOGD("%.1f MHz: AF check, noise in dB: %s", mhz(s->freq), txt);
		if (best && bq <= a->cur_db - AF_BETTER_DB)
		{
			/* once more, both, before anything is done */
			a->best = best;
			a->best_db = bq;
			a->plan[1] = best;
			a->nplan = 2;
			a->iplan = 0;
			a->state = AF_CONFIRM;
			meas_start(s, p, a->plan[0], 1, MEAS_MIN_CHUNKS, MEAS_MAX_CHUNKS);
		}
		else end_check(s);
		return;
	}
	/* AF_CONFIRM: the winner measured last, so the probe is on it already */
	if (a->m.pi == a->pi && a->m.q_db != 0 && a->m.q_db <= a->cur_db - AF_BETTER_DB) begin_align(s, a->m.q_db);
	else
	{
		LOGD("%.1f MHz: AF %.1f MHz not confirmed (noise %.1f dB against %.1f dB)", mhz(s->freq), mhz(a->best), a->m.q_db, a->cur_db);
		end_check(s);
	}
}

static void try_align(struct station *s)
{
	struct af *a = &s->af;
	struct rx *p = probe(s);
	double now = now_s();
	int64_t k;
	float score, lead;
	int rc;
	if (p->skip || p->fresh || now < a->align_try_at) return;
	rc = af_align(station_rx(s), p, &k, &score, &lead);
	if (rc == 0)
	{
		s->xf.from = s->act;
		s->xf.to = !s->act;
		s->xf.len = XF_FRAMES;
		s->xf.k = k;
		s->xf.start = s->out_pos;
		s->xf.active = 1;
		a->last.offset_ms = lead;
		a->last.score = score;
		a->state = AF_XFADE;
		a->state_at = now;
		LOGI("%.1f MHz: audio of %.1f MHz aligned, it runs %.0f ms %s (correlation %.2f); cross-fading", mhz(s->freq), mhz(p->freq),
				fabs(lead), lead >= 0 ? "ahead" : "behind", score);
		return;
	}
	a->align_try_at = now + (rc == -3 ? 0.1 : 0.5);
	if (now > a->align_until)
	{
		LOGI("%.1f MHz: the audio of AF %.1f MHz could not be aligned (%s), staying", mhz(s->freq), mhz(p->freq),
				rc == -1 ? "too quiet" : (rc == -2 ? "no match, another programme?" : "no audio"));
		end_check(s);
	}
}

void af_xfade_done(struct station *s, int from)
{
	struct af *a = &s->af;
	struct rx *r = station_rx(s), *old = &s->rx[from];
	double now = now_s();
	a->last.from = old->freq;
	a->last.to = r->freq;
	a->last.from_db = a->cur_db;
	a->last.to_db = a->best_db;
	a->last.at = now;
	a->last.how = 1;
	a->switches++;
	s->freq = r->freq;
	s->logged.warm = 0;
	LOGI("%.1f MHz: now on %.1f MHz (AF switch %d, %s)", mhz(s->home_freq), mhz(s->freq), a->switches, r->dev ? r->dev->name : "");
	station_release_rx(s, old);
	a->m.r = NULL;
	a->q_ref = 0;
	a->drop_s = a->drop_seen = 0;
	a->state = AF_WAIT;
	a->state_at = now;
	a->next_at = now + af_interval(s);
}

/* --- the single receiver: pause the audio, look, come back --- */

static void start_hunt(struct station *s)
{
	struct af *a = &s->af;
	int n = pick(s, a->plan, AF_PER_CYCLE, 1);
	if (!n) return;
	a->nplan = n;
	a->iplan = 0;
	a->hunt_from = s->freq;
	a->hunt_from_db = rx_quality(station_rx(s), NULL);
	a->state = AF_HUNT_FADE;
	a->state_at = a->hunt_started = now_s();
	s->out_target = 0;
	LOGI("%.1f MHz: reception poor (noise %.1f dB) and no spare receiver: pausing the audio to check %d AF%s", mhz(s->freq), a->hunt_from_db, n, n == 1 ? "" : "s");
}

static void hunt_next(struct station *s)
{
	struct af *a = &s->af;
	struct rx *r = station_rx(s);
	uint32_t best = 0;
	float bq = 0;
	int i;
	double now = now_s();
	if (++a->iplan < a->nplan)
	{
		meas_start(s, r, a->plan[a->iplan], 0, HUNT_MIN_CHUNKS, HUNT_MAX_CHUNKS);
		return;
	}
	for (i = 0; i < a->nplan; i++)
	{
		const struct af_freq *f = find_freq(a, a->plan[i], 0);
		if (f && f->pi == a->pi && f->q_db != 0 && (!best || f->q_db < bq)) { best = f->freq; bq = f->q_db; }
	}
	r->if_floor = 0;							/* the programme again */
	if (best && bq <= a->hunt_from_db - AF_BETTER_DB)
	{
		rx_tune(s, r, best, 0);
		a->last.from = a->hunt_from;
		a->last.to = best;
		a->last.from_db = a->hunt_from_db;
		a->last.to_db = bq;
		a->last.offset_ms = 0;
		a->last.score = 0;
		a->last.at = now;
		a->last.how = 2;
		a->last.gap_s = 0;
		a->switches++;
		s->freq = best;
		s->logged.warm = 0;
		LOGI("%.1f MHz: now on %.1f MHz (noise %.1f dB against %.1f dB; AF switch %d)", mhz(s->home_freq), mhz(best), bq, a->hunt_from_db, a->switches);
	}
	else
	{
		rx_tune(s, r, a->hunt_from, 0);
		LOGI("%.1f MHz: no AF is better, back", mhz(a->hunt_from));
	}
	a->m.r = NULL;
	a->state = AF_HUNT_SETTLE;
	a->state_at = now;
	a->hunt_after = now + AF_HUNT_GAP_S;
	a->bad_s = 0;
}

/* --- driving it --- */

void af_chunk(struct station *s, struct rx *r)
{
	struct af *a = &s->af;
	if (a->state == AF_OFF) return;
	meas_step(s, r);
	switch (a->state)
	{
	case AF_MEASURE:
	case AF_CONFIRM:
		if (r == probe(s) && a->m.r == r && a->m.done) probe_next(s);
		break;
	case AF_ALIGN:
		if (r == probe(s)) try_align(s);
		break;
	case AF_HUNT_FADE:
		if (r == station_rx(s) && s->out_gain <= 0)
		{
			a->state = AF_HUNT;
			meas_start(s, r, a->plan[0], 0, HUNT_MIN_CHUNKS, HUNT_MAX_CHUNKS);
		}
		break;
	case AF_HUNT:
		if (r == station_rx(s) && a->m.r == r && a->m.done) hunt_next(s);
		break;
	case AF_HUNT_SETTLE:
		if (r == station_rx(s) && !r->skip && !r->fresh && r->chunks_done >= HUNT_SETTLE_CHUNKS)
		{
			s->out_target = 1;
			a->q_ref = 0;
			a->drop_s = a->drop_seen = 0;
			a->state = AF_WAIT;
			a->state_at = now_s();
			a->next_at = a->state_at + af_interval(s);
			if (a->last.how == 2 && a->last.at >= a->hunt_started) a->last.gap_s = (float) (a->state_at - a->hunt_started);
		}
		break;
	}
}

void af_events(struct station *s, int probe_result, int give_up)
{
	struct af *a = &s->af;
	double now = now_s();
	if (probe_result > 0) a->no_spare = 0;
	if (probe_result > 0)
	{
		if (a->state == AF_REQUEST) start_check(s);
		else if (probe(s)->dev && a->state != AF_MEASURE && a->state != AF_CONFIRM && a->state != AF_ALIGN && a->state != AF_XFADE)
			station_release_rx(s, probe(s));		/* came too late */
	}
	else if (probe_result < 0 && a->state == AF_REQUEST)
	{
		a->state = AF_WAIT;
		a->next_at = now + af_interval(s);
		if (!a->no_spare) LOGI("%.1f MHz: no free stick for AF checks, trying again when one is given back", mhz(s->freq));
		a->no_spare = 1;
		a->released_seen = devices_released();
		if (a->bad_s >= AF_BAD_S && now >= a->hunt_after) start_hunt(s);
	}
	if (give_up && probe(s)->dev)
	{
		if (a->state == AF_XFADE) LOGD("%.1f MHz: AF receiver wanted, but the cross-fade is running", mhz(s->freq));
		else
		{
			LOGI("%.1f MHz: AF check stopped, its receiver is wanted for another station", mhz(s->freq));
			end_check(s);
		}
	}
}

void af_second(struct station *s)
{
	struct af *a = &s->af;
	struct rx *r = station_rx(s), *p = probe(s);
	struct rds_info info;
	double now = now_s();
	float q;
	int i, n;

	if (a->state == AF_OFF || a->state >= AF_HUNT_FADE) return;		/* the single receiver is searching */
	/* the programme's frequencies: everything the AF lists of this PI have named */
	rds_get(r->rds, &info);
	if (info.pi && !r->skip && !r->fresh && a->state != AF_XFADE)
	{
		if (!a->pi) { a->pi = info.pi; recall(s); }
		if (info.pi == a->pi)
		{
			for (i = 0; i < info.af_count; i++)
				if (info.af_seen[i] >= 2) find_freq(a, (uint32_t) info.af_khz[i] * 1000u, 1);		/* heard once may be a bit error */
			a->pi_other = 0;
		}
		else if (++a->pi_other >= 10)
		{
			LOGI("%.1f MHz: PI is %04X now instead of %04X, AF list cleared", mhz(s->freq), info.pi, a->pi);
			remember(s);
			a->pi = info.pi;
			a->nf = 0;
			a->pi_other = 0;
			find_freq(a, s->home_freq, 1);
			recall(s);
		}
	}
	find_freq(a, s->freq, 1);
	if (a->pi && now - a->remembered_at >= 10) remember(s);

	q = rx_quality(r, &n);
	if (n >= 8 && q > s->cfg.af_poor_db) a->bad_s++;
	else { a->bad_s = 0; a->bad_seen = 0; }

	switch (a->state)
	{
	case AF_WAIT:
		if (!a->pi) break;
		if (!s->nclients) break;		/* kept warm for a reconnect only: no check (its stick may go any moment) */
		if (a->kick)
		{
			/* a listener tuned in to a station kept warm: like a start */
			a->kick = 0;
			a->first_at = now + AF_FIRST_S;
			if (a->next_at > a->first_at) a->next_at = a->first_at;
		}
		if (n >= 8)
		{
			/* the wait follows the reception as it is now, not as it was at the last check */
			double by_now = a->state_at + af_interval(s);
			if (by_now < a->first_at) by_now = a->first_at;
			if (a->next_at > by_now) a->next_at = by_now;
			/* a sudden drop: AF_DROP_DB worse than at the last check, for AF_DROP_S: check now */
			if (a->q_ref == 0) a->q_ref = q;
			if (q >= a->q_ref + AF_DROP_DB) a->drop_s++;
			else { a->drop_s = 0; if (q < a->q_ref + AF_DROP_DB / 2) a->drop_seen = 0; }
			if (a->drop_s >= AF_DROP_S && !a->drop_seen)
			{
				a->drop_seen = 1;
				if (a->next_at > now)
				{
					LOGI("%.1f MHz: reception dropped (noise %.1f dB, was %.1f dB): checking the AFs now", mhz(s->freq), q, a->q_ref);
					a->next_at = now;
				}
			}
		}
		/* no free stick last time: try again as soon as one is given back (also every af_interval, for one
		   another program had) */
		if (a->no_spare && devices_released() != a->released_seen) a->next_at = now;
		/* after tuning in: one check after another until every AF has been measured once */
		if (unmeasured(s) && !a->no_spare)
		{
			double sweep = a->state_at + AF_SWEEP_S;
			if (sweep < a->first_at) sweep = a->first_at;
			if (a->next_at > sweep) a->next_at = sweep;
		}
		if (a->bad_s >= AF_BAD_S && !a->bad_seen)
		{
			/* poor for a while: check now rather than at the next turn */
			a->bad_seen = 1;
			if (a->next_at > now) a->next_at = now;
		}
		if (now < a->next_at) break;
		{
			uint32_t tmp[AF_PER_CYCLE];
			/* nothing to check (no AF known, or all on hold): look again in a while; state_at moves too, or
			   the pull above would bring the next look back to now every second */
			if (!pick(s, tmp, AF_PER_CYCLE, 0)) { a->state_at = now; a->next_at = now + af_interval(s); break; }
		}
		a->state = AF_REQUEST;
		a->state_at = now;
		pthread_mutex_lock(&s->qm);
		a->want_probe = 1;
		pthread_mutex_unlock(&s->qm);
		http_wake();
		break;
	case AF_REQUEST:
		if (now - a->state_at > AF_REQUEST_TIMEOUT_S)
		{
			pthread_mutex_lock(&s->qm);
			a->want_probe = 0;
			pthread_mutex_unlock(&s->qm);
			a->state = AF_WAIT;
			a->next_at = now + af_interval(s);
		}
		break;
	case AF_MEASURE:
	case AF_CONFIRM:
	case AF_ALIGN:
		if (!p->dev || now - p->last_chunk_at > AF_PROBE_TIMEOUT_S)
		{
			LOGE("%.1f MHz: the AF receiver %s delivers no samples, check abandoned", mhz(s->freq), p->dev ? p->dev->name : "");
			end_check(s);
		}
		break;
	}
}

/* --- status --- */

void af_json(struct station *s, struct jbuf *j)
{
	struct af *a = &s->af;
	struct device *pd = s->rx[!s->act].dev;
	double now = now_s();
	char pi[8];
	int i;
	jb_obj_begin(j);
	jb_key(j, "enabled"); jb_bool(j, a->state != AF_OFF);
	jb_key(j, "state"); jb_str(j, af_state_name(a->state));
	snprintf(pi, sizeof(pi), "%04X", a->pi);
	jb_key(j, "pi"); jb_str(j, a->pi ? pi : "");
	jb_key(j, "probe"); jb_str(j, pd ? pd->name : "");
	if (a->state == AF_WAIT) { jb_key(j, "next_check_s"); jb_num(j, a->next_at > now ? a->next_at - now : 0); }
	jb_key(j, "spare"); jb_bool(j, !a->no_spare);
	{
		uint32_t tmp[AF_MAX_FREQS];
		jb_key(j, "candidates"); jb_int(j, pick(s, tmp, AF_MAX_FREQS, 0));		/* AFs a check would look at now */
	}
	jb_key(j, "poor_db"); jb_num(j, s->cfg.af_poor_db);
	if (a->state != AF_OFF) { jb_key(j, "interval_s"); jb_num(j, af_interval(s)); }
	if (a->m.r && !a->m.done) { jb_key(j, "checking_mhz"); jb_num(j, a->m.freq / 1e6); }
	jb_key(j, "switches"); jb_int(j, a->switches);
	jb_key(j, "frequencies"); jb_arr_begin(j);
	for (i = 0; i < a->nf; i++)
	{
		const struct af_freq *f = &a->f[i];
		jb_obj_begin(j);
		jb_key(j, "mhz"); jb_num(j, f->freq / 1e6);
		if (f->freq == s->freq) { jb_key(j, "current"); jb_bool(j, 1); }
		if (f->at > 0)
		{
			if (f->q_db != 0) { jb_key(j, "noise_db"); jb_num(j, f->q_db); }
			snprintf(pi, sizeof(pi), "%04X", f->pi);
			jb_key(j, "pi"); jb_str(j, f->pi ? pi : "");
			jb_key(j, "age_s"); jb_num(j, now - f->at);
			jb_key(j, "by"); jb_str(j, f->how == 2 ? "retune" : "spare receiver");
			if (f->hold_until > now) { jb_key(j, "hold_s"); jb_num(j, f->hold_until - now); }
		}
		jb_obj_end(j);
	}
	jb_arr_end(j);
	if (a->switches)
	{
		jb_key(j, "last_switch"); jb_obj_begin(j);
		jb_key(j, "from_mhz"); jb_num(j, a->last.from / 1e6);
		jb_key(j, "to_mhz"); jb_num(j, a->last.to / 1e6);
		jb_key(j, "from_noise_db"); jb_num(j, a->last.from_db);
		jb_key(j, "to_noise_db"); jb_num(j, a->last.to_db);
		jb_key(j, "how"); jb_str(j, a->last.how == 1 ? "cross-fade" : "retune");
		if (a->last.how == 1) { jb_key(j, "offset_ms"); jb_num(j, a->last.offset_ms); jb_key(j, "correlation"); jb_num(j, a->last.score); }
		if (a->last.how == 2 && a->last.gap_s > 0) { jb_key(j, "gap_s"); jb_num(j, a->last.gap_s); }
		jb_key(j, "ago_s"); jb_num(j, now - a->last.at);
		jb_obj_end(j);
	}
	jb_obj_end(j);
}

/* --- audio alignment --- */

#define AL_DEC			6			/* 48 kHz -> 8 kHz for the coarse search */
#define AL_W			8000		/* reference: 1 s */
#define AL_L			6000		/* searched: +-0.75 s */
#define AL_N			32768		/* >= AL_W + 2 AL_L */
#define AL_FINE			12000		/* fine search at 48 kHz: 0.25 s of audio */
#define AL_FINE_RANGE	9			/* frames either side of the coarse result */
#define AL_MIN_SCORE	0.5f
#define AL_MIN_RMS		0.003f		/* -50 dBFS (L+R): quieter than that, there is nothing to correlate */

static inline float mono(const struct rx *r, uint64_t i) { const float *p = r->ring + 2 * (i % RX_RING_FRAMES); return p[0] + p[1]; }

static float mono8(const struct rx *r, uint64_t i0)
{
	float v = 0;
	int q;
	for (q = 0; q < AL_DEC; q++) v += mono(r, i0 + (uint64_t) q);
	return v * (1.0f / AL_DEC);
}

int af_align(const struct rx *a, const struct rx *b, int64_t *k_out, float *score_out, float *lead_ms)
{
	uint64_t aend = a->produced, bend = b->produced, a0, b0, i0;
	const int ny = AL_W + 2 * AL_L;
	float *xr, *xi, *yr, *yi;
	double *ey, ex = 0, best = -2, fbest = -2;
	int64_t k0, kbest = 0, dk;
	int n, m, bm = 0, rc = 0;

	if (aend - a->tuned_at < (uint64_t) AL_DEC * (AL_L + AL_W) + 64 || bend - b->tuned_at < (uint64_t) AL_DEC * (2 * AL_L + AL_W) + 64) return -3;
	xr = calloc((size_t) AL_N * 4, sizeof(float));
	ey = calloc((size_t) ny + 1, sizeof(double));
	if (!xr || !ey) { free(xr); free(ey); return -3; }
	xi = xr + AL_N; yr = xi + AL_N; yi = yr + AL_N;

	/* reference: 1 s of a, ending 0.75 s ago; searched: the last 2.5 s of b */
	a0 = aend - (uint64_t) AL_DEC * (AL_L + AL_W);
	b0 = bend - (uint64_t) AL_DEC * ny;
	for (n = 0; n < AL_W; n++) { xr[n] = mono8(a, a0 + (uint64_t) (AL_DEC * n)); ex += (double) xr[n] * xr[n]; }
	if (sqrt(ex / AL_W) < AL_MIN_RMS) { rc = -1; goto out; }
	for (n = 0; n < ny; n++) { yr[n] = mono8(b, b0 + (uint64_t) (AL_DEC * n)); ey[n + 1] = ey[n] + (double) yr[n] * yr[n]; }
	fft(xr, xi, AL_N, 0);
	fft(yr, yi, AL_N, 0);
	for (n = 0; n < AL_N; n++)
	{
		float re = xr[n] * yr[n] + xi[n] * yi[n], im = xr[n] * yi[n] - xi[n] * yr[n];		/* conj(X) Y */
		yr[n] = re; yi[n] = im;
	}
	fft(yr, yi, AL_N, 1);
	/* yr[m] / N = sum x[n] y[n + m]: frame i of a matches frame i + k of b with k = b0 + 6m - a0 */
	for (m = 0; m <= 2 * AL_L; m++)
	{
		double e = ey[m + AL_W] - ey[m], c = yr[m] / (double) AL_N, sc = e > 0 ? c / sqrt(ex * e) : 0;
		if (sc > best) { best = sc; bm = m; }
	}
	*score_out = (float) best;
	if (best < AL_MIN_SCORE) { rc = -2; goto out; }
	k0 = (int64_t) bend - (int64_t) aend - (int64_t) AL_DEC * AL_L + (int64_t) AL_DEC * bm;

	/* refine at 48 kHz on 0.25 s that both rings hold for every k tried */
	i0 = aend - (uint64_t) AL_DEC * AL_L - 16 - AL_FINE;
	for (dk = -AL_FINE_RANGE; dk <= AL_FINE_RANGE; dk++)
	{
		double c = 0, e1 = 0, e2 = 0, sc;
		int64_t k = k0 + dk;
		for (n = 0; n < AL_FINE; n++)
		{
			float u = mono(a, i0 + (uint64_t) n), v = mono(b, (uint64_t) ((int64_t) (i0 + (uint64_t) n) + k));
			c += (double) u * v; e1 += (double) u * u; e2 += (double) v * v;
		}
		sc = e1 > 0 && e2 > 0 ? c / sqrt(e1 * e2) : 0;
		if (sc > fbest) { fbest = sc; kbest = k; }
	}
	*k_out = kbest;
	*score_out = (float) fbest;
	*lead_ms = (float) ((double) ((int64_t) bend - (int64_t) aend - kbest) / 48.0);
out:
	free(xr);
	free(ey);
	return rc;
}
