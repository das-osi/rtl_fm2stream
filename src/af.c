/* AF following, see af.h. Everything here runs in the station's DSP thread. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "station.h"
#include "fft.h"
#include "compare.h"
#include "log.h"

extern void http_wake(void);

#define AF_BETTER_DB		3.0f	/* an AF must be this much better (noise reading) to be taken, twice in a row */
#define AF_CLEAR_DB			8.0f	/* this much better: taken without listening (every pair measured that far apart sounded that way round too) */
/* the comparison by sound: over 7 s it repeats within about 1 dB (17 programmes on two frequencies each); but the
   transmitters of one programme do not all send the same (each has its limiter): what 103.0 and 106.7 do not have in
   common is some 20 dB down on both, at any filter width, and 2..3 dB either way say nothing then */
#define AF_MAYBE_DB			8.0f	/* an AF that reads up to this much worse is listened to */
#define AF_GOOD_ENOUGH_DB	-50.0f	/* ... unless the current frequency reads better than this */
#define AF_CLEANER_DB		4.0f	/* it must sound this much cleaner to be taken against the readings, */
#define AF_DIRTIER_DB		3.0f	/* and one the readings prefer is left when it sounds this much worse */
#define AF_STEREO_DB		2.0f	/* full stereo against mono counts as this much, by the quality (stereo.h) in between */
#define AF_LISTEN_S			10		/* listening time against the readings, */
#define AF_LISTEN_SHORT_S	6		/* and to confirm them */
#define AF_LISTEN_SETTLE	560		/* chunks (6 s) after the retune: the IF rules have settled */
#define AF_LISTEN_TRIES		3		/* a receiver that lost samples meanwhile: line up and start over, this often */
#define AF_LISTEN_AGAIN_S	3.0		/* ... once the gap has left the 2.5 s the alignment looks at */
#define AF_HEARD_S			600.0	/* the verdict stands this long, */
#define AF_HEARD_MOVED_DB	4.0f	/* unless a reading has moved by this much */
#define AF_BAD_S			10		/* ... for this long, before a check is brought forward or the only receiver searches */
#define AF_FIRST_S			10.0	/* the first check after the start (or after a listener came back) */
#define AF_FIRST_POOR_S		5.0		/* ... with poor reception */
#define AF_SWEEP_S			5.0		/* checks this far apart until every AF heard has been measured once */
#define AF_DROP_DB			6.0f	/* reception this much worse than at the last check, */
#define AF_DROP_S			5		/* for this long: check now */
#define AF_HUNT_FIRST_S		30.0	/* no single-receiver search during the first seconds */
#define AF_HUNT_GAP_S		120.0	/* nor more often than this, */
#define AF_HUNT_GAP_MAX_S	1800.0	/* doubling after each search that found nothing better, up to this */
#define AF_FOREIGN_S		3		/* moved to an AF that sends another programme's PI this long: look for the programme */
#define AF_SCREEN_CHUNKS	14		/* the quick look: the wide view has seen the channel once (chunk 13) */
#define AF_SCREEN_DB		6.0f	/* below this over the band's floor there is no station worth waiting for a PI */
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
#define MEAS_QUICK_CHUNKS	113		/* the quick check: 1.2 s */
#define AF_PROVEN_DB		6.0f	/* its winner must still be this much better when the audio is lined up */
#define AF_QUICK_AGAIN_S	300.0	/* if not: checks the thorough way for this long */
#define HUNT_MIN_CHUNKS		70		/* single receiver: 0.75 s, the audio is paused meanwhile */
#define HUNT_MAX_CHUNKS		113		/* ... 1.2 s at most */
#define HUNT_SETTLE_CHUNKS	40		/* after the final retune: the stereo decoder's readings settle */
#define HUNT_MAX_FAILS		2		/* an AF that had nothing this often in a row is not searched with the only stick */
#define MEAS_PI_MIN_CHUNKS	20		/* the IF rules have had their first look (chunk 14) */
#define MEAS_NARROW_SKIP	12		/* after narrowing for the noise reading: the filters cross-fade */
#define MEAS_NARROW_MIN		47		/* ... then at least 0.5 s of readings (5 blocks) */
#define CLIP_CHECK_CHUNKS	12		/* the ADC is checked for clipping after 0.13 s (before the quick look: clipping spreads over the band and hides a station) */
#define CLIP_LIMIT			0.0005
#define MEAS_PEAK_UP		64		/* the spare receiver: below this peak (of 128), more gain for a weak AF, */
#define MEAS_UP_MAX_DB		12.0	/* up to this much more than the station runs at, in one go */
#define ALIGN_TIMEOUT_S		12.0
#define XF_FRAMES			4096	/* cross-fade, 85 ms */

static struct rx *probe(struct station *s) { return &s->rx[!s->act]; }
static double mhz(uint32_t f) { return f / 1e6; }

/*
 * The programme's PI, or with REG off (the default) a regional variant of it: same country and
 * programme number, both with a regional area code (R1..R12, the second hex digit 4..F), as the
 * MDR Sachsen windows D4C1 (Dresden) and D7C1 (Bautzen).
 */
static int same_programme(const struct station *s, uint16_t x, uint16_t y)
{
	if (!x || !y) return 0;
	if (x == y) return 1;
	return !s->cfg.af_reg && (x & 0xF0FF) == (y & 0xF0FF) && ((x >> 8) & 0xF) >= 4 && ((y >> 8) & 0xF) >= 4;
}

const char *af_state_name(int state)
{
	static const char *names[] = { "off", "waiting", "requesting", "measuring", "confirming", "aligning", "comparing", "cross-fading",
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

void af_init(struct station *s)
{
	struct af *a = &s->af;
	double now = now_s();
	memset(a, 0, sizeof(*a));
	a->state = s->cfg.af ? AF_WAIT : AF_OFF;
	find_freq(a, s->home_freq, 1);
	a->next_at = a->first_at = now + AF_FIRST_S;
	a->state_at = now;
	a->hunt_after = now + AF_HUNT_FIRST_S;
	a->hunt_gap = AF_HUNT_GAP_S;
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
		if (a->f[i].freq != s->freq && a->f[i].at == 0 && now >= a->f[i].hold_until) return 1;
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
	float q = rx_reception(station_rx(s), &n);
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
	m->screened = 0;
	/* every frequency starts at the station's gain (the last one may have stepped it) */
	if (r != station_rx(s) && r->dev && r->dev->src.gain_count) agc_init(&r->agc, &r->dev->src, 0, s->af.probe_gain, s->cfg.max_gain_tenth_db, 1);
	else if (r == station_rx(s) && r->agc.src && r->agc.index != s->af.hunt_gain) agc_set(&r->agc, s->af.hunt_gain, "AF search, the station's gain");
	m->q_db = 0;
	m->pi = 0;
	m->narrowed = m->phase = 0;
	r->if_floor = 150;			/* the PI is wanted: narrower filters cut into RDS (a weak AF: none at 80 kHz); beside a neighbour 100 kHz away: rds_band in station.c */
	rx_tune(s, r, freq, offset_tune);
}

static void meas_done(struct station *s, struct rx *r, int n);

static void meas_step(struct station *s, struct rx *r)
{
	struct af *a = &s->af;
	struct af_meas *m = &a->m;
	struct rds_info info;
	float q;
	int n;
	if (m->r != r || m->done || r->skip || r->fresh) return;
	if (a->glancing)
	{
		if ((int) r->chunks_done < AF_SCREEN_CHUNKS || !r->wide_ok) return;
		if (r->wide_station_db < AF_SCREEN_DB && !(r->bytes && (double) r->rails / r->bytes > CLIP_LIMIT)) meas_done(s, r, 0);		/* nothing there */
		else
		{
			struct af_freq *f = find_freq(a, m->freq, 0);
			if (f) f->level_db = r->wide_station_db;
			m->done = 1;
		}
		return;
	}
	/* a strong AF overloads the spare receiver at the gain that suits a weak current frequency */
	/* (also in the single-stick search, where a strong AF is the one that matters; the station's gain comes back after it) */
	if (r->chunks_done == CLIP_CHECK_CHUNKS && r->bytes && (double) r->rails / r->bytes > CLIP_LIMIT
			&& m->gain_downs < 4 && r->agc.src && r->agc.src->gain_count > 1 && r->agc.index > 0)
	{
		char why[80];
		struct af_freq *f;
		snprintf(why, sizeof(why), "AF check, %.2f%% clipping on %.1f MHz", 100.0 * r->rails / r->bytes, mhz(m->freq));
		agc_step(&r->agc, -3, why);
		if ((f = find_freq(a, m->freq, 0)) != NULL) f->clip_at = now_s();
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
	 * Two things are read: the PI, which needs RDS and so an IF of 150 kHz or more (if_floor; beside a
	 * neighbour 100 kHz away one that is moved away from it), and the noise, at the width the station itself
	 * would get there: through 150 kHz such a neighbour would make the frequency read as bad as -32 dB
	 * where it plays at -45.
	 * So once the PI is in (or not coming), the IF goes to that width and the noise is read afresh.
	 */
	/*
	 * First a quick look whether there is a station at all (the wide view, 0.15 s after the retune): an
	 * empty channel is not worth 2.5 s of waiting for a PI that cannot come (in the single-stick search
	 * that is 2.5 s more of silence). Not for the current frequency: that one is measured whatever it is.
	 */
	if (!m->screened && (int) r->chunks_done >= AF_SCREEN_CHUNKS && r->wide_ok)
	{
		m->screened = 1;
		/* (not while the ADC still clips, at the lowest gain or after four steps down: the splatter of
		   clipping fills the band, and a strong station there would look like nothing) */
		if (m->freq != s->freq && r->wide_station_db < AF_SCREEN_DB && !(r->bytes && (double) r->rails / r->bytes > CLIP_LIMIT))
		{
			m->q_db = 0;
			m->pi = 0;
			meas_done(s, r, 0);
			return;
		}
	}
	rds_get(r->rds, &info);
	if (info.pi) m->pi = info.pi;
	if (m->phase == 0)
	{
		if ((int) r->chunks_done < MEAS_PI_MIN_CHUNKS || (!m->pi && (int) r->chunks_done < m->max_chunks)) return;
		m->phase = 1;
		if (!m->pi && m->freq != s->freq)
		{
			/* no PI: not the programme, whatever the noise; that reading would only cost time */
			m->q_db = 0;
			meas_done(s, r, 0);
			return;
		}
		if (r->if_nat_lo && (r->if_nat_lo != r->chan.if_lo_khz || r->if_nat_hi != r->chan.if_hi_khz))
		{
			r->if_floor = 0;
			rx_set_if_now(r, r->if_nat_lo, r->if_nat_hi);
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
	q = rx_reception(r, &n);
	m->q_db = n >= 3 ? q : 0;
	meas_done(s, r, n);
}

int af_clipped(struct station *s, uint32_t freq)
{
	struct af_freq *f = find_freq(&s->af, freq, 0);
	return f && f->clip_at > 0 && now_s() - f->clip_at < 600;
}

/* the measurement is over: into the frequency's record, with a hold where there was nothing usable */
static void meas_done(struct station *s, struct rx *r, int n)
{
	struct af *a = &s->af;
	struct af_meas *m = &a->m;
	struct af_freq *f;
	m->done = 1;
	if ((f = find_freq(a, m->freq, 0)) != NULL)
	{
		f->q_db = m->q_db;
		f->pi = m->pi;
		f->at = now_s();
		f->how = r == station_rx(s) ? 2 : 1;
		if (m->freq != s->freq)
		{
			if (same_programme(s, m->pi, a->pi)) { f->fails = 0; f->hold_until = 0; }
			else
			{
				/* not receivable, or another programme: try again later, later each time */
				double hold = AF_HOLD_S * (double) (1 << (f->fails < 4 ? f->fails : 4));
				f->fails++;
				f->hold_until = f->at + (hold < AF_HOLD_MAX_S ? hold : AF_HOLD_MAX_S);
			}
		}
	}
	if (f) f->level_db = r->wide_station_db;
	LOGD("%.1f MHz: AF %.1f MHz: noise %.1f dB at %d kHz IF, PI %04X (%d readings, gain %.1f dB, %.2f%% clipping, %.0f dB over the floor)", mhz(s->home_freq),
			mhz(m->freq), m->q_db, r->chan.if_bw_khz, m->pi, n, agc_gain(&r->agc) / 10.0, r->bytes ? 100.0 * r->rails / r->bytes : 0.0, r->wide_station_db);
}

/* --- the check on a spare receiver --- */

static void end_listen(struct af *a)
{
	compare_free(a->cmp);
	a->cmp = NULL;
	a->listen = a->listened = a->sound_only = a->cmp_tries = 0;
}
void af_free(struct station *s) { end_listen(&s->af); }

/* how freq compared with the station's frequency by sound, if that still stands: 1 = heard (heard_db), 0 = not known */
static int heard(struct station *s, const struct af_freq *f, float q, float cur_q)
{
	return f->heard_at > 0 && f->heard_ref == s->freq && now_s() - f->heard_at < AF_HEARD_S
		&& fabsf(q - f->heard_q) < AF_HEARD_MOVED_DB && fabsf(cur_q - f->heard_ref_q) < AF_HEARD_MOVED_DB;
}

static void end_check(struct station *s)
{
	struct af *a = &s->af;
	end_listen(a);
	if (probe(s)->dev) station_release_rx(s, probe(s));
	a->m.r = NULL;
	a->cut = 0;
	a->quick = a->glancing = a->unproven = 0;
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
	float q;
	int i, n;
	if (!p->dev) { a->state = AF_WAIT; a->next_at = now_s() + af_interval(s); return; }
	/*
	 * Poor reception: the quick way. A glance at the AFs first (0.25 s each), then the strongest are measured first,
	 * and one that is clearly better (AF_CLEAR_DB, against what the station's own receiver reads) is taken at once;
	 * the second measurement is the 3 s that lining up the audio takes (try_align). If none is, the current frequency
	 * is measured last and everything goes on as in the thorough check.
	 */
	q = rx_reception(r, &n);
	a->quick = !a->foreign && n >= 8 && q > s->cfg.af_poor_db && now_s() >= a->quick_after;
	a->glancing = a->quick;
	a->unproven = 0;
	a->plan[0] = s->freq;
	a->nplan = 1 + pick(s, a->plan + 1, a->quick ? AF_GLANCE_MAX : AF_PER_CYCLE, 0);
	if (a->nplan < 2 && a->foreign && s->freq != s->home_freq) a->plan[a->nplan++] = s->home_freq;	/* at least the way back */
	if (a->nplan < 2) { end_check(s); return; }
	/* the probe measures at the gain the station runs at (stepped down if that clips) */
	a->probe_gain = r->agc.src && r->agc.src->gain_count ? agc_gain(&r->agc) : s->cfg.gain_tenth_db;
	agc_init(&p->agc, &p->dev->src, 0, a->probe_gain, s->cfg.max_gain_tenth_db, 1);
	p->chan.dc_re = p->chan.dc_im = 0;		/* another stick, another DC offset */
	for (i = 1; i < a->nplan; i++) snprintf(list + strlen(list), sizeof(list) - strlen(list), " %.1f", mhz(a->plan[i]));
	LOGD("%.1f MHz: %sAF check on %s:%s", mhz(s->freq), a->quick ? "quick " : "", p->dev->name, list);
	a->iplan = a->quick;
	a->state = AF_MEASURE;
	a->state_at = now_s();
	if (a->quick) a->cur_db = q;
	meas_start(s, p, a->plan[a->iplan], 1, MEAS_MIN_CHUNKS, MEAS_MAX_CHUNKS);
}

/* the probe onto a->best as the station would have it; listen > 0: that many seconds of comparison come first */
static void begin_align(struct station *s, float q, int listen)
{
	struct af *a = &s->af;
	struct rx *p = probe(s);
	double now = now_s();
	a->best_db = q;
	if (a->foreign && q != 0)
		LOGI("%.1f MHz: the programme is on %.1f MHz (noise %.1f dB), switching over", mhz(s->freq), mhz(a->best), q);
	else if (!a->foreign && !a->sound_only)
		LOGI("%.1f MHz: AF %.1f MHz is better (noise %.1f dB against %.1f dB%s), %s",
				mhz(s->freq), mhz(a->best), q, a->cur_db, a->unproven ? "" : ", measured twice", listen ? "listening to both" : "switching over");
	else if (a->sound_only)
		LOGD("%.1f MHz: AF %.1f MHz reads %.1f dB against %.1f dB, listening to both", mhz(s->freq), mhz(a->best), q, a->cur_db);
	a->listen = a->foreign ? 0 : listen;
	a->listened = 0;
	p->if_floor = 0;
	rx_tune(s, p, a->best, 0);				/* as the station is configured: it is going to carry the programme */
	p->agc.enabled = s->cfg.agc && p->agc.src && p->agc.src->gain_count >= 2;
	p->agc.quiet_log = 0;					/* it plays now: its gain steps are worth the log again */
	a->m.r = NULL;
	a->state = AF_ALIGN;
	a->state_at = now;
	a->align_until = now + ALIGN_TIMEOUT_S;
	a->align_try_at = 0;
}

/* the glances are over: the AFs with a station, strongest first */
static void quick_plan(struct station *s)
{
	struct af *a = &s->af;
	struct af_freq *v[AF_GLANCE_MAX];
	char list[160] = "";
	double now = now_s();
	int i, j, n = 0;
	for (i = 1; i < a->nplan; i++)
	{
		struct af_freq *f = find_freq(a, a->plan[i], 0);
		if (!f || now < f->hold_until) continue;
		for (j = n; j > 0 && v[j - 1]->level_db < f->level_db; j--) v[j] = v[j - 1];
		v[j] = f;
		n++;
	}
	if (n > AF_PER_CYCLE) n = AF_PER_CYCLE;
	for (i = 0; i < n; i++)
	{
		a->plan[1 + i] = v[i]->freq;
		snprintf(list + strlen(list), sizeof(list) - strlen(list), " %.1f (%.0f dB)", mhz(v[i]->freq), v[i]->level_db);
	}
	a->nplan = 1 + n;
	a->glancing = 0;
	LOGD("%.1f MHz: AFs with a station:%s", mhz(s->freq), n ? list : " none");
}

static void probe_next(struct station *s)
{
	struct af *a = &s->af;
	struct rx *p = probe(s);
	if (a->quick && a->state == AF_MEASURE)
	{
		if (a->glancing)
		{
			if (++a->iplan < a->nplan) { meas_start(s, p, a->plan[a->iplan], 1, MEAS_QUICK_CHUNKS, MEAS_MAX_CHUNKS); return; }
			quick_plan(s);
			if (a->nplan < 2) { end_check(s); return; }
			a->iplan = 1;
			meas_start(s, p, a->plan[1], 1, MEAS_QUICK_CHUNKS, MEAS_MAX_CHUNKS);
			return;
		}
		if (a->iplan > 0)
		{
			const struct af_freq *f = find_freq(a, a->m.freq, 0);
			if (same_programme(s, a->m.pi, a->pi) && a->m.q_db != 0 && a->m.q_db <= a->cur_db - AF_CLEAR_DB && !(f && heard(s, f, a->m.q_db, a->cur_db)))
			{
				a->best = a->m.freq;
				a->unproven = 1;
				begin_align(s, a->m.q_db, 0);
				return;
			}
			if (++a->iplan >= a->nplan) a->iplan = 0;				/* no clear winner: the current frequency, and on to the comparison below */
			meas_start(s, p, a->plan[a->iplan], 1, a->iplan ? MEAS_QUICK_CHUNKS : MEAS_MIN_CHUNKS, MEAS_MAX_CHUNKS);
			return;
		}
		a->cur_db = a->m.q_db;
		a->quick = 0;
		a->iplan = a->nplan - 1;		/* all measured */
	}
	else
	/* 0 = no reading at all: anything measurable beats it; so does anything of the programme when the
	   current frequency carries another one now */
	if (a->iplan == 0) a->cur_db = a->foreign ? 0 : a->m.q_db;
	if (++a->iplan < a->nplan)
	{
		meas_start(s, p, a->plan[a->iplan], 1, MEAS_MIN_CHUNKS, MEAS_MAX_CHUNKS);
		return;
	}
	if (a->state == AF_MEASURE)
	{
		uint32_t best = 0, maybe = 0;
		float bq = 0, mq = 0;
		char txt[256];
		int i;
		snprintf(txt, sizeof(txt), "%.1f: %.1f", mhz(a->plan[0]), a->cur_db);
		for (i = 1; i < a->nplan; i++)
		{
			const struct af_freq *f = find_freq(a, a->plan[i], 0);
			if (!f) continue;
			snprintf(txt + strlen(txt), sizeof(txt) - strlen(txt), ", %.1f: %.1f%s", mhz(f->freq), f->q_db,
					same_programme(s, f->pi, a->pi) ? "" : (f->pi ? " (other PI)" : " (no PI)"));
			if (!same_programme(s, f->pi, a->pi) || f->q_db == 0) continue;
			if (heard(s, f, f->q_db, a->cur_db) && !a->foreign) continue;		/* compared by sound lately, and it was not cleaner */
			if (!best || f->q_db < bq) { best = f->freq; bq = f->q_db; }
		}
		/* the readings do not settle it: the sound does (see AF_MAYBE_DB) */
		if (best && !a->foreign && a->cur_db != 0 && bq > a->cur_db - AF_BETTER_DB && bq <= a->cur_db + AF_MAYBE_DB
				&& a->cur_db > AF_GOOD_ENOUGH_DB) { maybe = best; mq = bq; }
		LOGD("%.1f MHz: AF check, noise in dB: %s", mhz(s->freq), txt);
		if (!best && a->foreign && s->freq != s->home_freq)
		{
			/* the programme is nowhere to be found: back to the frequency the listener chose */
			LOGI("%.1f MHz: no AF carries the programme, back to %.1f MHz", mhz(s->freq), mhz(s->home_freq));
			a->best = s->home_freq;
			a->cut = 1;
			begin_align(s, 0, 0);
		}
		else if (best && bq <= a->cur_db - AF_BETTER_DB)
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
		else if (maybe)
		{
			a->best = maybe;
			a->sound_only = 1;
			begin_align(s, mq, AF_LISTEN_S);
		}
		else end_check(s);
		return;
	}
	/* AF_CONFIRM: the winner measured last, so the probe is on it already */
	if (same_programme(s, a->m.pi, a->pi) && a->m.q_db != 0 && a->m.q_db <= a->cur_db - AF_BETTER_DB)
	{
		a->cut = a->foreign;
		begin_align(s, a->m.q_db, a->cur_db == 0 || a->m.q_db <= a->cur_db - AF_CLEAR_DB ? 0 : AF_LISTEN_SHORT_S);
	}
	else
	{
		LOGD("%.1f MHz: AF %.1f MHz not confirmed (noise %.1f dB against %.1f dB)", mhz(s->freq), mhz(a->best), a->m.q_db, a->cur_db);
		end_check(s);
	}
}

/* the verdict on freq against the station's frequency, and with it the other way round */
static void note_heard(struct station *s, uint32_t freq, float db)
{
	struct af *a = &s->af;
	struct af_freq *f = find_freq(a, freq, 0);
	if (!f) return;
	f->heard_at = now_s();
	f->heard_ref = s->freq;
	f->heard_db = db;
	f->heard_q = a->best_db;
	f->heard_ref_q = a->cur_db;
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
	if (a->listen && !a->listened && p->chunks_done < AF_LISTEN_SETTLE) return;		/* its filter first, as it would play */
	if (a->cut)
	{
		/* another programme plays now, nothing to line up: the new one from as far back as the old one
		   is buffered, once that much of it is there */
		struct rx *r = station_rx(s);
		int64_t backlog = (int64_t) (r->produced - s->out_pos);
		if ((int64_t) (p->produced - p->tuned_at) < backlog + 9600) return;
		k = (int64_t) p->produced - (int64_t) r->produced;
		score = 0;
		lead = 0;
		rc = 0;
	}
	else rc = af_align(station_rx(s), p, &k, &score, &lead);
	if (rc == 0 && a->listen && !a->listened)
	{
		struct rx *r = station_rx(s);
		compare_free(a->cmp);
		a->cmp = compare_new();
		a->cmp_k = k;
		a->cmp_pos = (int64_t) p->produced - k > (int64_t) r->produced ? (uint64_t) ((int64_t) p->produced - k) : r->produced;		/* what comes from now on, in both */
		a->cmp_drops = r->chunk_drops + p->chunk_drops;
		a->state = AF_LISTEN;
		a->state_at = now;
		if (!a->cmp) end_check(s);
		return;
	}
	if (rc == 0 && a->unproven)
	{
		/* measured once before: the second time is now, both as they would play */
		int n1, n2;
		float q = rx_reception(p, &n1), c = rx_reception(station_rx(s), &n2);
		if (n1 < 8 || n2 < 8) { a->align_try_at = now + 0.1; return; }
		if (q > c - AF_PROVEN_DB)
		{
			LOGI("%.1f MHz: AF %.1f MHz is not that much better after all (noise %.1f dB against %.1f dB), staying", mhz(s->freq), mhz(p->freq), q, c);
			a->quick_after = now + AF_QUICK_AGAIN_S;
			end_check(s);
			return;
		}
		a->best_db = q;
		a->cur_db = c;
	}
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
		if (!a->listened) a->last.sound_db = 0;
		if (a->cut) LOGI("%.1f MHz: cross-fading to %.1f MHz", mhz(s->freq), mhz(p->freq));
		else LOGI("%.1f MHz: audio of %.1f MHz aligned, it runs %.0f ms %s (correlation %.2f); cross-fading", mhz(s->freq), mhz(p->freq),
					fabs(lead), lead >= 0 ? "ahead" : "behind", score);
		return;
	}
	a->align_try_at = now + (rc == -3 ? 0.1 : 0.5);
	if (now > a->align_until)
	{
		LOGI("%.1f MHz: the audio of AF %.1f MHz could not be aligned (%s), staying", mhz(s->freq), mhz(p->freq),
				rc == -1 ? "too quiet" : (rc == -2 ? "no match, another programme?" : "no audio"));
		if (rc == -2) note_heard(s, p->freq, 0);
		end_check(s);
	}
}

/* both streams side by side, after each chunk of either; then the decision */
static void listen_step(struct station *s)
{
	struct af *a = &s->af;
	struct rx *r = station_rx(s), *p = probe(s);
	float now_snr, af_snr, diff, need;
	int rc;
	if (!a->cmp) return;
	if (r->chunk_drops + p->chunk_drops != a->cmp_drops)
	{
		LOGD("%.1f MHz: samples lost while comparing with AF %.1f MHz, %s", mhz(s->freq), mhz(p->freq), a->cmp_tries + 1 < AF_LISTEN_TRIES ? "starting over" : "giving up");
		compare_free(a->cmp);
		a->cmp = NULL;
		if (++a->cmp_tries >= AF_LISTEN_TRIES) { end_check(s); return; }
		a->state = AF_ALIGN;
		a->state_at = now_s();
		a->align_try_at = a->state_at + AF_LISTEN_AGAIN_S;
		a->align_until = a->align_try_at + ALIGN_TIMEOUT_S;
		return;
	}
	while (compare_seconds(a->cmp) < (float) a->listen)
	{
		uint64_t ib = (uint64_t) ((int64_t) a->cmp_pos + a->cmp_k);
		if (r->produced < a->cmp_pos + CMP_N || p->produced < ib + CMP_N)
		{
			if (now_s() - a->state_at > a->listen + 10) { end_check(s); return; }		/* (one of them does not come) */
			return;
		}
		if (r->produced - a->cmp_pos > RX_RING_FRAMES - 4096 || p->produced - ib > RX_RING_FRAMES - 4096) { end_check(s); return; }	/* fell behind (cannot happen) */
		compare_feed(a->cmp, r->ring, a->cmp_pos, p->ring, ib, RX_RING_FRAMES);
		a->cmp_pos += CMP_HOP;
	}
	rc = compare_result(a->cmp, &now_snr, &af_snr);
	diff = (rc ? 0 : af_snr - now_snr) + AF_STEREO_DB * (p->st.gain - r->st.gain);
	need = a->sound_only ? AF_CLEANER_DB : -AF_DIRTIER_DB;
	compare_free(a->cmp);
	a->cmp = NULL;
	LOGI("%.1f MHz: listened to AF %.1f MHz beside it for %d s: programme over noise and distortion %.1f dB against %.1f dB%s, stereo %.0f %% against %.0f %%, noise readings %.1f dB against %.1f dB: %s",
			mhz(s->freq), mhz(p->freq), a->listen, af_snr, now_snr, rc ? " (not to be told)" : "", 100 * p->st.gain, 100 * r->st.gain,
			a->best_db, a->cur_db, diff >= need ? "switching over" : "staying");
	if (diff < need) { note_heard(s, p->freq, diff); end_check(s); return; }
	/* line up once more (nothing may have been lost since, but a chunk could), and over */
	a->last.sound_db = diff;
	a->listened = 1;
	a->state = AF_ALIGN;
	a->state_at = now_s();
	a->align_until = a->state_at + ALIGN_TIMEOUT_S;
	a->align_try_at = 0;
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
	a->last.how = a->cut ? 3 : 1;
	a->switches++;
	a->foreign = a->cut = 0;
	a->pi_other = 0;
	s->freq = r->freq;
	if (a->listened)
	{
		/* the frequency just left, against this one: not back on the readings alone */
		struct af_freq *f = find_freq(a, old->freq, 0);
		if (f) { f->heard_at = now; f->heard_ref = s->freq; f->heard_db = -a->last.sound_db; f->heard_q = a->cur_db; f->heard_ref_q = a->best_db; }
	}
	end_listen(a);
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
	int n = rx_trial_running(station_rx(s)) ? 0 : pick(s, a->plan, AF_PER_CYCLE, 1);	/* not during the tuning trial */
	if (!n && a->foreign && s->freq != s->home_freq && !rx_trial_running(station_rx(s))) a->plan[n++] = s->home_freq;	/* at least the way back */
	if (!n) return;
	struct rx *r = station_rx(s);
	a->nplan = n;
	a->iplan = 0;
	a->hunt_from = s->freq;
	a->hunt_from_db = a->foreign ? 0 : rx_reception(r, NULL);		/* another programme there: anything of ours beats it */
	/* the station's gain stays as it is: the AGC is off during the search, every AF starts at that gain
	   (a clipping one is stepped down), and it comes back afterwards */
	a->hunt_agc = r->agc.enabled;
	a->hunt_gain = r->agc.index;
	r->agc.enabled = 0;
	a->state = AF_HUNT_FADE;
	a->state_at = a->hunt_started = now_s();
	s->out_target = 0;
	if (a->foreign) LOGI("%.1f MHz: another programme there and no spare receiver: pausing the audio to look for ours on %d AF%s", mhz(s->freq), n, n == 1 ? "" : "s");
	else LOGI("%.1f MHz: reception poor (noise %.1f dB) and no spare receiver: pausing the audio to check %d AF%s", mhz(s->freq), a->hunt_from_db, n, n == 1 ? "" : "s");
}

static void hunt_next(struct station *s)
{
	struct af *a = &s->af;
	struct rx *r = station_rx(s);
	uint32_t best = 0;
	float bq = 0;
	int i, bi = -1, moved = 0;
	double now = now_s();
	a->plan_gain[a->iplan] = r->agc.index;
	if (++a->iplan < a->nplan)
	{
		meas_start(s, r, a->plan[a->iplan], 0, HUNT_MIN_CHUNKS, HUNT_MAX_CHUNKS);
		return;
	}
	for (i = 0; i < a->nplan; i++)
	{
		const struct af_freq *f = find_freq(a, a->plan[i], 0);
		if (f && same_programme(s, f->pi, a->pi) && f->q_db != 0 && (!best || f->q_db < bq)) { best = f->freq; bq = f->q_db; bi = i; }
	}
	r->if_floor = 0;							/* the programme again */
	if (best && bq <= a->hunt_from_db - AF_BETTER_DB)
	{
		if (r->agc.src && r->agc.index != a->plan_gain[bi]) agc_set(&r->agc, a->plan_gain[bi], "AF search: the gain it was measured at");
		r->agc.enabled = a->hunt_agc;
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
		moved = 1;
		if (a->foreign) LOGI("%.1f MHz: now on %.1f MHz (the programme, noise %.1f dB; AF switch %d)", mhz(s->home_freq), mhz(best), bq, a->switches);
		else LOGI("%.1f MHz: now on %.1f MHz (noise %.1f dB against %.1f dB; AF switch %d)", mhz(s->home_freq), mhz(best), bq, a->hunt_from_db, a->switches);
		a->foreign = 0;
		a->pi_other = 0;
	}
	else
	{
		uint32_t to = a->hunt_from;
		if (r->agc.src && r->agc.index != a->hunt_gain) agc_set(&r->agc, a->hunt_gain, "AF search over, the station's gain again");
		r->agc.enabled = a->hunt_agc;
		if (a->foreign && s->freq != s->home_freq)
		{
			/* another programme here and ours on no AF: back to the frequency the listener chose */
			to = s->home_freq;
			a->last.from = s->freq;
			a->last.to = to;
			a->last.from_db = a->last.to_db = 0;
			a->last.offset_ms = a->last.score = 0;
			a->last.at = now;
			a->last.how = 3;
			a->last.gap_s = 0;
			a->switches++;
			a->foreign = 0;
			a->pi_other = 0;
			s->freq = to;
			s->logged.warm = 0;
			moved = 1;
			LOGI("%.1f MHz: no AF carries the programme, back to %.1f MHz", mhz(a->hunt_from), mhz(to));
		}
		else
		{
			LOGI("%.1f MHz: no AF is better, back (next search in %.0f min at the earliest)", mhz(a->hunt_from), a->hunt_gap / 60);
		}
		rx_tune(s, r, to, 0);
	}
	a->m.r = NULL;
	a->state = AF_HUNT_SETTLE;
	a->state_at = now;
	if (moved) a->hunt_gap = AF_HUNT_GAP_S;
	a->hunt_after = now + a->hunt_gap;
	if (!moved) a->hunt_gap = a->hunt_gap * 2 < AF_HUNT_GAP_MAX_S ? a->hunt_gap * 2 : AF_HUNT_GAP_MAX_S;	/* found nothing better: wait longer next time */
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
	case AF_LISTEN:
		listen_step(s);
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
		else if (probe(s)->dev && a->state != AF_MEASURE && a->state != AF_CONFIRM && a->state != AF_ALIGN && a->state != AF_LISTEN && a->state != AF_XFADE)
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
		if (!a->pi) a->pi = info.pi;
		if (same_programme(s, info.pi, a->pi))
		{
			for (i = 0; i < info.af_count; i++)
				if (info.af_seen[i] >= 2) find_freq(a, (uint32_t) info.af_khz[i] * 1000u, 1);		/* heard once may be a bit error */
			a->pi_other = 0;
			if (a->foreign) LOGI("%.1f MHz: the programme is back here", mhz(s->freq));
			a->foreign = 0;
		}
		else if (s->freq != s->home_freq && a->state < AF_HUNT_FADE)
		{
			/*
			 * Moved to an AF, and it sends another programme now (another transmitter coming in, a split):
			 * that is not ours to adopt. Look for the programme at once, the frequency the listener chose
			 * included, and go back there if no AF has it.
			 */
			if (++a->pi_other >= AF_FOREIGN_S && !a->foreign)
			{
				struct af_freq *f = find_freq(a, s->freq, 0);
				LOGI("%.1f MHz: PI %04X here now instead of %04X: looking for the programme", mhz(s->freq), info.pi, a->pi);
				a->foreign = 1;
				if (f) f->pi = info.pi;
				if (a->state == AF_WAIT) a->next_at = now;
				a->bad_s = AF_BAD_S;
				a->hunt_after = now;
				a->hunt_gap = AF_HUNT_GAP_S;
			}
		}
		else if (s->freq == s->home_freq && ++a->pi_other >= 10)
		{
			LOGI("%.1f MHz: PI is %04X now instead of %04X, AF list cleared", mhz(s->freq), info.pi, a->pi);
			a->pi = info.pi;
			a->nf = 0;
			a->pi_other = 0;
			find_freq(a, s->home_freq, 1);
		}
	}
	find_freq(a, s->freq, 1);

	q = rx_reception(r, &n);
	if (a->foreign || (n >= 8 && q > s->cfg.af_poor_db)) a->bad_s++;
	else { a->bad_s = 0; a->bad_seen = 0; }

	switch (a->state)
	{
	case AF_WAIT:
		if (!a->pi) break;
		if (!s->listened) break;		/* kept warm for a reconnect only: no check (its stick may go any moment) */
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
					a->hunt_gap = AF_HUNT_GAP_S;		/* the single-stick search too, its wait starts over */
					a->hunt_after = now;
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
			double first = a->first_at - (n >= 8 && q > s->cfg.af_poor_db && now >= a->quick_after ? AF_FIRST_S - AF_FIRST_POOR_S : 0);
			if (sweep < first) sweep = first;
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
			if (!pick(s, tmp, AF_PER_CYCLE, 0) && !(a->foreign && s->freq != s->home_freq)) { a->state_at = now; a->next_at = now + af_interval(s); break; }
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
	case AF_LISTEN:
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
	jb_key(j, "reg"); jb_bool(j, s->cfg.af_reg);
	if (a->foreign) { jb_key(j, "foreign"); jb_bool(j, 1); }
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
			if (f->pi && !same_programme(s, f->pi, a->pi)) { jb_key(j, "other"); jb_bool(j, 1); }
			if (f->level_db > -99) { jb_key(j, "level_db"); jb_num(j, f->level_db); }
			jb_key(j, "age_s"); jb_num(j, now - f->at);
			jb_key(j, "by"); jb_str(j, f->how == 2 ? "retune" : "spare receiver");
			if (f->hold_until > now) { jb_key(j, "hold_s"); jb_num(j, f->hold_until - now); }
			if (f->heard_at > 0 && f->heard_ref == s->freq) { jb_key(j, "sound_db"); jb_num(j, f->heard_db); jb_key(j, "sound_age_s"); jb_num(j, now - f->heard_at); }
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
		jb_key(j, "how"); jb_str(j, a->last.how == 1 ? "cross-fade" : (a->last.how == 3 ? "cut" : "retune"));
		if (a->last.how == 1 && a->last.sound_db != 0) { jb_key(j, "sound_db"); jb_num(j, a->last.sound_db); }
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

/* an audio ring as the alignment sees it: a receiver chain's, or a station's output (sharing) */
struct aring { const float *ring; uint64_t produced, tuned_at; };

static inline float mono(const struct aring *r, uint64_t i) { const float *p = r->ring + 2 * (i % RX_RING_FRAMES); return p[0] + p[1]; }

static float mono8(const struct aring *r, uint64_t i0)
{
	float v = 0;
	int q;
	for (q = 0; q < AL_DEC; q++) v += mono(r, i0 + (uint64_t) q);
	return v * (1.0f / AL_DEC);
}

static int align_rings(const struct aring *a, const struct aring *b, int64_t *k_out, float *score_out, float *lead_ms)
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

int af_align(const struct rx *a, const struct rx *b, int64_t *k_out, float *score_out, float *lead_ms)
{
	struct aring x = { a->ring, a->produced, a->tuned_at }, y = { b->ring, b->produced, b->tuned_at };
	return align_rings(&x, &y, k_out, score_out, lead_ms);
}

int af_align_ring(const struct rx *a, const float *ring, uint64_t produced, int64_t *k_out, float *score_out, float *lead_ms)
{
	struct aring x = { a->ring, a->produced, a->tuned_at }, y = { ring, produced, 0 };
	return align_rings(&x, &y, k_out, score_out, lead_ms);
}
