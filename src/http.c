#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <ctype.h>
#include <time.h>
#include <errno.h>
#include <unistd.h>
#include <fcntl.h>
#include <math.h>
#include <pthread.h>
#include <sys/epoll.h>
#include <sys/eventfd.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <arpa/inet.h>
#include "http.h"
#include "scan.h"
#include "watchdog.h"
#include "log.h"
#include "page.h"

#define MAX_EVENTS 64

static struct
{
	int listen_fd, epoll_fd, wake_fd;
	pthread_t thread;
	volatile int running;
	struct station_config cfg;
	struct station stations[MAX_STATIONS];
	int active[MAX_STATIONS];
	struct client *clients;
	struct client *dead;			/* closed during this batch of events, freed after it */
	int port;
	unsigned closes;				/* connections closed so far */
	int rx_waiting;					/* a stream request waits for a receiver (CL_WAIT_RX) */
	double rx_tried_at;				/* when the waiting ones last tried */
	unsigned rx_closes_seen, rx_released_seen;	/* closes and devices_released() then */
	double accept_again_at;			/* out of file descriptors: no new connections until then, 0 = accepting */
} H;

void http_wake(void)
{
	uint64_t one = 1;
	if (write(H.wake_fd, &one, sizeof(one)) < 0) { /* nothing to do */ }
}

static void set_nonblock(int fd) { fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK); }

static void epoll_set(struct client *c, int out)
{
	struct epoll_event ev;
	ev.events = EPOLLIN | EPOLLRDHUP | (out ? EPOLLOUT : 0);
	ev.data.ptr = c;
	epoll_ctl(H.epoll_fd, EPOLL_CTL_MOD, c->fd, &ev);
	c->want_out = out;
}

/*
 * A client is closed at once (out of its station, out of epoll, the connection shut) but freed only
 * after the batch of events being worked through: closing one can happen while handling another's
 * event (an audio push that finds the connection gone, a recording stopped, a shared station's
 * listeners dropped), and the closed one's own events may still be further down the same batch.
 * Its gnext stays as it was, so a walk along the global list that is standing on it goes on.
 */
static void client_close(struct client *c, const char *why)
{
	struct client **pp;
	if (c->closed) return;
	LOGI("%s: %s", c->peer, why);
	if (c->station) station_remove_client(c->station, c);
	epoll_ctl(H.epoll_fd, EPOLL_CTL_DEL, c->fd, NULL);
	for (pp = &H.clients; *pp; pp = &(*pp)->gnext)
		if (*pp == c) { *pp = c->gnext; break; }
	close(c->fd);
	c->fd = -1;
	c->closed = 1;
	c->dead_next = H.dead;
	H.dead = c;
	H.closes++;
}

static void free_closed_clients(void)
{
	while (H.dead)
	{
		struct client *c = H.dead;
		H.dead = c->dead_next;
		client_free(c);
	}
}

/* push queued data; manage EPOLLOUT; close on error or overflow */
static int service_client(struct client *c)
{
	int r;
	if (c->closed) return -1;
	if (c->overflow) { client_close(c, "client too slow, dropped"); return -1; }
	r = client_flush(c);
	if (r < 0) { client_close(c, "connection lost"); return -1; }
	if (r == 0 && c->close_after_flush) { client_close(c, "done"); return -1; }
	if (r == 1 && !c->want_out) epoll_set(c, 1);
	else if (r == 0 && c->want_out) epoll_set(c, 0);
	return 0;
}

static void send_simple(struct client *c, int code, const char *status, const char *ctype, const char *body)
{
	char hdr[512];
	int n = snprintf(hdr, sizeof(hdr), "HTTP/1.0 %d %s\r\nContent-Type: %s\r\nContent-Length: %zu\r\n"
			"Access-Control-Allow-Origin: *\r\nCache-Control: no-cache\r\nConnection: close\r\n\r\n",
			code, status, ctype, strlen(body));
	client_enqueue_bytes(c, hdr, (size_t) n);
	client_enqueue_bytes(c, body, strlen(body));
	c->state = CL_RESPONSE;
	c->close_after_flush = 1;
	c->active_at = now_s();
}

/* end a stream cleanly: nothing more is queued for it, what is queued (whole FLAC frames) is sent,
 * then the connection is closed - which completes the file when the stream is a browser download */
static void client_finish(struct client *c, const char *why)
{
	LOGI("%s: %s after %.0f s, %.1f MB", c->peer, why, now_s() - c->connected_at, (double) (c->sent_bytes + c->queued) / 1048576.0);
	if (c->station) station_remove_client(c->station, c);
	c->state = CL_RESPONSE;
	c->close_after_flush = 1;
	c->active_at = now_s();
	service_client(c);
}

static void end_timed_streams(void)
{
	struct client *c, *next;
	double now = now_s();
	for (c = H.clients; c; c = next)
	{
		next = c->gnext;
		if (!c->closed && c->state == CL_STREAM && c->end_at > 0 && now >= c->end_at) client_finish(c, "time is up, stream ended");
	}
}

#define REQUEST_TIMEOUT_S	15.0	/* a connection must have sent its request within this time */
#define RESPONSE_TIMEOUT_S	60.0	/* an answer of which nothing has been taken for this long is given up */

/*
 * Connections that hold a descriptor for nothing: opened without ever sending a request (browsers open
 * spare ones; a device that has left the network never closes them), or not taking their answer. They
 * stayed for good before, and with every descriptor taken nobody could connect any more. (A stream that
 * is not taken overflows its queue; one waiting for a scan or a receiver gets its answer.)
 */
static void close_stale_clients(void)
{
	struct client *c, *next;
	double now = now_s();
	for (c = H.clients; c; c = next)
	{
		next = c->gnext;
		if (c->closed) continue;
		if (c->state == CL_REQUEST && now - c->connected_at > REQUEST_TIMEOUT_S) client_close(c, "no request, closed");
		else if (c->state == CL_RESPONSE && now - c->active_at > RESPONSE_TIMEOUT_S) client_close(c, "does not take its answer, closed");
	}
}

/* the listening socket in the event loop, or not (out of descriptors: it would report the waiting
   connection over and over, and the loop would spin) */
static void listen_events(int on)
{
	struct epoll_event ev;
	ev.events = on ? EPOLLIN : 0;
	ev.data.ptr = NULL;
	epoll_ctl(H.epoll_fd, EPOLL_CTL_MOD, H.listen_fd, &ev);
}

/* --- stations --- */

/*
 * The station for a request: the one on that frequency, or one that was started there and has
 * moved to an AF since (it carries the same programme). With af=0 in the request only a station
 * without AF following on exactly that frequency will do.
 */
static struct station *station_find(uint32_t freq, int no_af)
{
	int i, pass;
	for (pass = 0; pass < 2; pass++)		/* a station with its own reception first, then one sharing another's */
		for (i = 0; i < MAX_STATIONS; i++)
		{
			struct station *s = &H.stations[i];
			if (!H.active[i] || (pass == 0) != (s->lead == NULL)) continue;
			if (no_af ? (s->freq == freq && !s->cfg.af) : (s->freq == freq || (s->cfg.af && s->home_freq == freq))) return s;
		}
	return NULL;
}

/* --- sharing (see station.h): a station whose programme an older one already receives takes its output --- */

static uint16_t station_pi(struct station *s)
{
	uint16_t pi;
	pthread_mutex_lock(&s->hm);
	pi = s->text_pi;
	pthread_mutex_unlock(&s->hm);
	return pi;
}

/* someone listens to it, or to a station that sends its output */
static int station_listened(struct station *s)
{
	int i;
	if (s->nclients) return 1;
	for (i = 0; i < MAX_STATIONS; i++)
		if (H.active[i] && H.stations[i].lead == s && H.stations[i].nclients) return 1;
	return 0;
}

static void station_destroy(struct station *s);

/* the stations sending s's output end with it; their listeners are told why */
static void drop_followers(struct station *s, const char *why)
{
	int i;
	for (i = 0; i < MAX_STATIONS; i++)
	{
		struct station *f = &H.stations[i];
		struct client *c, *next;
		if (!H.active[i] || f->lead != s) continue;
		LOGI("station %.1f MHz: %s", f->home_freq / 1e6, why);
		for (c = H.clients; c; c = next) { next = c->gnext; if (!c->closed && c->station == f) client_close(c, why); }
		station_destroy(f);
	}
}

/* end a station; its receiver is given back (release), or returned to the caller, who hands it on (NULL:
   it had none left) */
static struct device *station_end(struct station *s, int release)
{
	struct device *d;
	struct station *lead = s->lead;
	uint32_t home = s->home_freq;		/* (station_stop clears the station) */
	int i = (int) (s - H.stations), k;
	if (s->nfollowers) drop_followers(s, "the station whose reception it shared has stopped");
	d = station_stop(s);
	if (d && release) { device_release(d); d = NULL; }
	H.active[i] = 0;
	if (lead)
	{
		for (k = 0; k < lead->nfollowers && lead->followers_home[k] != home; k++) ;
		if (k < lead->nfollowers) { lead->followers_home[k] = lead->followers_home[lead->nfollowers - 1]; lead->nfollowers--; }
	}
	return d;
}

static void station_destroy(struct station *s) { station_end(s, 1); }

#define SHARE_AFTER_S		3.0		/* a station shares only after this long (the lead's output ring must hold 2.5 s for the alignment) */
#define SHARE_BAD_S			10.0	/* the lead with another PI this long: the follower ends (its players reconnect to a station of their own) */

/* after every batch of events (several a second while anyone listens) */
static void share_check(void)
{
	int i, j;
	double now = now_s();
	for (i = 0; i < MAX_STATIONS; i++)
	{
		struct station *f = &H.stations[i], *lead = NULL;
		uint16_t pi;
		if (!H.active[i]) continue;
		if (f->lead)
		{
			/* the lead still on the programme? */
			if (station_pi(f->lead) == f->share_pi) f->share_bad_since = 0;
			else if (f->share_bad_since == 0) f->share_bad_since = now;
			else if (now - f->share_bad_since >= SHARE_BAD_S)
			{
				struct client *c, *next;
				LOGI("station %.1f MHz: the %.1f MHz station whose reception it shared carries another programme now", f->home_freq / 1e6, f->lead->home_freq / 1e6);
				for (c = H.clients; c; c = next) { next = c->gnext; if (!c->closed && c->station == f) client_close(c, "programme changed, reconnect"); }
				station_destroy(f);
			}
			continue;
		}
		/* only between stations that follow their programme (af=0 asks for a frequency), with a receiver, settled */
		if (!f->cfg.af || f->nfollowers || !station_device(f) || now - f->started_at < SHARE_AFTER_S) continue;
		if (!(pi = station_pi(f))) continue;
		for (j = 0; j < MAX_STATIONS; j++)
		{
			struct station *l = &H.stations[j];
			if (j == i || !H.active[j] || l->lead || !l->cfg.af || !station_device(l) || l->started_at >= f->started_at || now - l->started_at < SHARE_AFTER_S) continue;
			if (station_pi(l) == pi) { lead = l; break; }
		}
		if (!lead) continue;
		LOGI("station %.1f MHz: the %.1f MHz station already receives this programme (PI %04X): taking its audio, which frees a stick", f->home_freq / 1e6,
				lead->home_freq / 1e6, pi);
		pthread_mutex_lock(&f->qm);
		f->lead = lead;
		f->share_pi = pi;
		f->share_bad_since = 0;
		f->follow_req = 1;
		pthread_cond_signal(&f->qc);
		pthread_mutex_unlock(&f->qm);
		if (lead->nfollowers < MAX_STATIONS) lead->followers_home[lead->nfollowers++] = f->home_freq;
	}
}

/* --- AF: spare receivers for the stations' checks --- */

/* close what the DSP threads are done with */
static void af_close_released(struct station *s)
{
	struct device *rel[4];
	int n, i;
	pthread_mutex_lock(&s->qm);
	n = s->nrelease;
	for (i = 0; i < n; i++) rel[i] = s->release[i];
	s->nrelease = 0;
	pthread_mutex_unlock(&s->qm);
	for (i = 0; i < n; i++)
	{
		rel[i]->src.ops->stop(&rel[i]->src);
		device_release(rel[i]);
		LOGD("%s closed (AF following of %.1f MHz)", rel[i]->name, s->home_freq / 1e6);
	}
}

/* every second and on wake-ups: answer the stations that want a spare receiver */
static void af_broker(void)
{
	int i;
	for (i = 0; i < MAX_STATIONS; i++)
	{
		struct station *s = &H.stations[i];
		struct device *d;
		struct rx *p;
		int want, attached = 0;
		if (!H.active[i]) continue;
		af_close_released(s);
		pthread_mutex_lock(&s->qm);
		want = s->af.want_probe;
		s->af.want_probe = 0;
		pthread_mutex_unlock(&s->qm);
		if (!want) continue;
		d = device_try_acquire();
		p = &s->rx[!s->act];
		pthread_mutex_lock(&s->qm);
		if (d && !p->dev && !s->lead)		/* (a station that shares another's reception checks nothing itself) */
		{
			p->dev = d;
			d->rx = p;
			p->qr = p->qw = p->qcount = 0;
			p->last_chunk_at = now_s();
			attached = 1;
		}
		s->af.probe_result = attached ? 1 : -1;
		pthread_cond_signal(&s->qc);
		pthread_mutex_unlock(&s->qm);
		if (d && !attached) { device_release(d); continue; }
		if (attached && d->src.ops->start(&d->src, station_on_chunk, d))
		{
			LOGE("%s: cannot start it for the AF check; AF checks leave it alone for 10 minutes (stations still try it)", d->name);
			device_avoid(d, 600);
			pthread_mutex_lock(&s->qm);
			if (p->dev == d) { p->dev = NULL; d->rx = NULL; }
			pthread_mutex_unlock(&s->qm);
			device_release(d);
		}
	}
}

/* a receiver is wanted and none is free: take the one an AF check is using */
static int af_reclaim(void)
{
	int i, tries;
	for (i = 0; i < MAX_STATIONS; i++)
	{
		struct station *s = &H.stations[i];
		int busy;
		if (!H.active[i]) continue;
		pthread_mutex_lock(&s->qm);
		busy = s->rx[!s->act].dev != NULL && s->af.state != AF_XFADE;
		if (busy) { s->af.give_up = 1; pthread_cond_signal(&s->qc); }
		pthread_mutex_unlock(&s->qm);
		if (!busy) continue;
		for (tries = 0; tries < 60; tries++)		/* the DSP thread answers within a chunk or two */
		{
			int n;
			struct timespec nap = { 0, 5000000 };
			pthread_mutex_lock(&s->qm);
			n = s->nrelease;
			pthread_mutex_unlock(&s->qm);
			if (n) { af_close_released(s); return 1; }
			nanosleep(&nap, NULL);
		}
	}
	return 0;
}

/* the station without listeners that has been idle longest, or NULL */
static struct station *station_find_idle(void)
{
	struct station *idle = NULL;
	int i;
	for (i = 0; i < MAX_STATIONS; i++)
		if (H.active[i] && station_device(&H.stations[i]) && !station_listened(&H.stations[i]) && (!idle || H.stations[i].idle_since < idle->idle_since))
			idle = &H.stations[i];
	return idle;
}

/* again: a waiting request trying once more (logged at debug level); *no_rx is set when no receiver could be had */
static struct station *station_create(uint32_t freq, const struct station_config *cfg, int again, int *no_rx)
{
	int i;
	struct device *d = again ? device_acquire_again() : device_acquire();
	if (!d)
	{
		/* every receiver is taken, but one whose station has no listeners left is only kept warm
		 * for a reconnect: a request for another station wins (quick station change on one stick);
		 * the receiver is handed over without closing it */
		struct station *idle = station_find_idle();
		if (idle)
		{
			uint32_t was = idle->freq;
			d = station_end(idle, 0);	/* (as station_destroy: its followers, and its lead's list if it was switching over to one) */
			if (d) LOGI("station %.1f MHz had no listeners, giving %s to %.1f MHz", was / 1e6, d->name, freq / 1e6);
			else d = device_acquire();	/* (it had just switched over to a lead: its receivers are free now) */
		}
		/* or the spare receiver of an AF check: a station comes first */
		else if (af_reclaim()) d = device_acquire();
		if (!d) { *no_rx = 1; return NULL; }
	}
	for (i = 0; i < MAX_STATIONS; i++) if (!H.active[i]) break;
	if (i == MAX_STATIONS) { device_release(d); return NULL; }
	{
		/* a stick that opens but will not start (silent even after a USB reset) is held while the next
		   free one is tried, so that the next try does not get it again; all are given back after */
		struct device *failed[MAX_DEVICES];
		int nfailed = 0, k, ok;
		while (!(ok = station_start(&H.stations[i], d, freq, cfg) == 0))
		{
			failed[nfailed++] = d;
			if (nfailed == MAX_DEVICES || !(d = device_acquire())) break;
			LOGI("station %.1f MHz: trying %s instead", freq / 1e6, d->name);
		}
		for (k = 0; k < nfailed; k++) device_release(failed[k]);
		if (!ok) return NULL;
	}
	H.active[i] = 1;
	return &H.stations[i];
}

#define RECEIVER_TIMEOUT_S	2.0

/* when the station's receiver delivered last (written under qm by the source thread: a double, which
   a 32-bit processor may not read in one piece) */
static double last_chunk(struct station *s)
{
	double t;
	pthread_mutex_lock(&s->qm);
	t = station_rx(s)->last_chunk_at;
	pthread_mutex_unlock(&s->qm);
	return t;
}

static void reap_idle_stations(void)
{
	int i;
	double now = now_s();
	for (i = 0; i < MAX_STATIONS; i++)
	{
		struct station *s = &H.stations[i];
		if (!H.active[i]) continue;
		/* (its own listeners or those of a station that sends its audio; station_remove_client knows only its own) */
		s->listened = station_listened(s);
		if (s->listened) s->idle_since = now;
		else if (now - s->idle_since > H.cfg.idle_timeout_s)
		{
			if (station_device(s)) LOGI("station %.1f MHz idle for %.0f s, releasing %s", s->freq / 1e6, H.cfg.idle_timeout_s, station_device(s)->name);
			else LOGI("station %.1f MHz idle for %.0f s", s->home_freq / 1e6, H.cfg.idle_timeout_s);
			station_destroy(s);
			continue;
		}
		if (!s->following && now - last_chunk(s) > RECEIVER_TIMEOUT_S)
		{
			/* the stick stopped delivering (unplugged, USB error): drop the listeners so their players
			 * reconnect, and close the receiver so the next request opens it afresh */
			struct client *c, *next;
			LOGE("station %.1f MHz: no samples from %s for %.0f s, receiver failed", s->freq / 1e6, station_device(s) ? station_device(s)->name : "its receiver", RECEIVER_TIMEOUT_S);
			if (s->nfollowers) drop_followers(s, "receiver failed");
			for (c = H.clients; c; c = next) { next = c->gnext; if (!c->closed && c->station == s) client_close(c, "receiver failed"); }
			station_destroy(s);
		}
	}
}

/* --- requests --- */

static const char *find_header(const char *req, const char *name)
{
	size_t n = strlen(name);
	const char *p = req;
	while ((p = strcasestr(p, name)) != NULL)
	{
		if ((p == req || p[-1] == '\n') && p[n] == ':')
		{
			p += n + 1;
			while (*p == ' ' || *p == '\t') p++;
			return p;
		}
		p += n;
	}
	return NULL;
}

/* "/stream/100.4", "/stream/100.4.flac", "/stream/100400000.flac" -> Hz, 0 if invalid; the query string is ignored here */
static uint32_t parse_stream_freq(const char *path)
{
	char tmp[256], *q;
	double v;
	size_t n;
	if (strncmp(path, "/stream/", 8)) return 0;
	snprintf(tmp, sizeof(tmp), "%s", path + 8);
	if ((q = strchr(tmp, '?'))) *q = 0;
	n = strlen(tmp);
	if (n > 5 && !strcasecmp(tmp + n - 5, ".flac")) tmp[n - 5] = 0;
	v = atof(tmp);
	if (v <= 0) return 0;
	if (v < 1000) v = v * 1e6;		/* MHz */
	v = round(v / 1000.0) * 1000.0;	/* 1 kHz steps */
	if (v < 64e6 || v > 108e6) return 0;
	return (uint32_t) v;
}

/* per-station options in the query string: ?if=150&blend=0&gain=28.0 (used when the station is started) */
static void parse_stream_options(const char *path, struct station_config *cfg)
{
	const char *q = strchr(path, '?');
	while (q)
	{
		const char *key = q + 1, *eq = strchr(key, '='), *amp = strchr(key, '&');
		if (eq && (!amp || eq < amp))
		{
			size_t klen = (size_t) (eq - key);
			double v = atof(eq + 1);
			if (klen == 2 && !strncmp(key, "if", 2)) { if (!strncmp(eq + 1, "auto", 4)) cfg->if_bw_khz = 0; else if (channel_valid_if_bandwidth((int) v)) cfg->if_bw_khz = (int) v; }
			else if (klen == 5 && !strncmp(key, "blend", 5)) cfg->blend = v != 0;
			else if (klen == 4 && !strncmp(key, "mono", 4)) cfg->mono = v != 0;
			else if (klen == 7 && !strncmp(key, "hiblend", 7)) cfg->flat_blend = v == 0;
			else if (klen == 10 && !strncmp(key, "blendstart", 10) && v >= -70 && v <= -25) cfg->blend_start_db = (float) v;
			else if (klen == 3 && !strncmp(key, "tbw", 3) && v >= 0 && v <= 8000) cfg->tuner_bw_khz = (int) v;
			else if (klen == 6 && !strncmp(key, "centre", 6)) cfg->offset_tune = v == 0;
			else if (klen == 4 && !strncmp(key, "gain", 4) && v >= 0 && v <= 50) { cfg->agc = 0; cfg->gain_tenth_db = (int) (v * 10 + 0.5); }
			else if (klen == 3 && !strncmp(key, "agc", 3)) cfg->agc = v != 0;
			else if (klen == 2 && !strncmp(key, "af", 2)) cfg->af = v != 0;
			else if (klen == 6 && !strncmp(key, "cancel", 6)) cfg->cancel = v != 0;
			else if (klen == 5 && !strncmp(key, "smart", 5) && v >= 0 && v <= 2) cfg->smart = (int) v;
		}
		q = amp;
	}
}

/* a query parameter as a plain word: %XX is decoded, anything but letters, digits, '.', '-' and '_'
 * becomes '_', so the value is safe in a file name, a header and the status page; returns 0 if absent */
static int query_word(const char *path, const char *key, char *out, size_t size)
{
	size_t klen = strlen(key), n = 0;
	const char *q = strchr(path, '?');
	out[0] = 0;
	while (q)
	{
		const char *k = q + 1, *amp = strchr(k, '&');
		if (!strncmp(k, key, klen) && k[klen] == '=')
		{
			const char *v = k + klen + 1, *end = amp ? amp : v + strlen(v);
			while (v < end && n + 1 < size)
			{
				int ch = (unsigned char) *v++;
				if (ch == '%' && end - v >= 2 && isxdigit((unsigned char) v[0]) && isxdigit((unsigned char) v[1]))
				{
					char hex[3] = { v[0], v[1], 0 };
					ch = (int) strtol(hex, NULL, 16);
					v += 2;
				}
				out[n++] = (ch < 128 && isalnum(ch)) || ch == '.' || ch == '-' || ch == '_' ? (char) ch : '_';
			}
			out[n] = 0;
			return 1;
		}
		q = amp;
	}
	return 0;
}

static void status_json(struct jbuf *j)
{
	int i;
	jb_obj_begin(j);
	jb_key(j, "name"); jb_str(j, "rtl_fm2stream");
	jb_key(j, "port"); jb_int(j, H.port);
	jb_key(j, "devices"); jb_arr_begin(j);
	for (i = 0; i < devices_count(); i++)
	{
		struct device *d = devices_get(i);
		if (!d->present && !d->in_use) continue;		/* unplugged (as of the last look for a free stick) */
		jb_obj_begin(j);
		jb_key(j, "name"); jb_str(j, d->name);
		jb_key(j, "in_use"); jb_bool(j, d->in_use);
		jb_obj_end(j);
	}
	jb_arr_end(j);
	jb_key(j, "stations"); jb_arr_begin(j);
	for (i = 0; i < MAX_STATIONS; i++) if (H.active[i]) station_json(&H.stations[i], j);
	jb_arr_end(j);
	jb_key(j, "scan"); scan_progress_json(j);
	jb_obj_end(j);
}

#define RX_WAIT_S	2.0		/* how long a stream request waits for a receiver when all are taken */

static void handle_request(struct client *c)
{
	char method[8] = "", path[256] = "";
	const char *icy;
	uint32_t freq;

	if (sscanf(c->req, "%7s %255s", method, path) != 2) { send_simple(c, 400, "Bad Request", "text/plain", "bad request\n"); return; }
	LOGD("%s: %s %s", c->peer, method, path);

	if (!strcmp(path, "/api/status") || !strcmp(path, "/api/status/"))
	{
		struct jbuf j;
		jb_init(&j);
		status_json(&j);
		send_simple(c, 200, "OK", "application/json", j.p);
		jb_free(&j);
		return;
	}
	if (!strncmp(path, "/api/seek", 9) && (path[9] == 0 || path[9] == '?'))
	{
		/* next station up (dir=1) or down (dir=-1) from 'from' MHz, on a free receiver; answered when found */
		struct scan_params sp;
		char w[16];
		double from = query_word(path, "from", w, sizeof(w)) ? atof(w) : 0;
		int dir = query_word(path, "dir", w, sizeof(w)) && (atoi(w) < 0 || !strcmp(w, "down")) ? -1 : 1, r;
		if (from < 87.5 || from > 108) { send_simple(c, 400, "Bad Request", "text/plain", "from=MHz (87.5..108) needed\n"); return; }
		if (scan_running()) { send_simple(c, 409, "Conflict", "text/plain", "a band scan is running\n"); return; }
		memset(&sp, 0, sizeof(sp));
		sp.from_hz = 87500000; sp.to_hz = 108000000;
		sp.gain_tenth_db = H.cfg.agc ? 280 : H.cfg.gain_tenth_db;
		sp.cancel = H.cfg.cancel;
		sp.seek_dir = dir;
		sp.start_hz = (uint32_t) (from * 10 + 0.5) * 100000u;
		r = scan_start(&sp);
		if (r == -2 && af_reclaim()) r = scan_start(&sp);
		if (r == -2)
		{
			/* a station nobody listens to any more (the page stops its own playback to seek with its stick) */
			struct station *idle = station_find_idle();
			if (idle)
			{
				LOGI("station %.1f MHz has no listeners, seeking with %s", idle->freq / 1e6, station_device(idle)->name);
				station_destroy(idle);
				r = scan_start(&sp);
			}
		}
		if (r == -2) { send_simple(c, 503, "Service Unavailable", "text/plain", "no free receiver to seek with\n"); return; }
		if (r == -1) { send_simple(c, 409, "Conflict", "text/plain", "a band scan is running\n"); return; }
		c->state = CL_WAIT;
		c->waiting_scan = 1;
		return;
	}
	if (!strncmp(path, "/api/stereo", 11) && (path[11] == 0 || path[11] == '?'))
	{
		/* smart stereo on a playing station, at once: ?f=<home frequency, Hz or MHz> or ?id=<its id in the status>, &smart=0, 1 or 2 (side.h) */
		char w[16], idw[16], sw[16], body[48];
		unsigned id = query_word(path, "id", idw, sizeof(idw)) ? (unsigned) strtoul(idw, NULL, 10) : 0;
		double f = query_word(path, "f", w, sizeof(w)) ? atof(w) : 0;
		uint32_t want = f > 0 && f < 1000 ? (uint32_t) (f * 10 + 0.5) * 100000u : (uint32_t) f;
		int i, level = query_word(path, "smart", sw, sizeof(sw)) ? atoi(sw) : -1;
		struct station *s = NULL;
		for (i = 0; i < MAX_STATIONS && !s; i++) if (H.active[i] && (id ? H.stations[i].id == id : H.stations[i].home_freq == want)) s = &H.stations[i];
		if (!s) { send_simple(c, 404, "Not Found", "application/json", "{\"error\":\"no such station\"}\n"); return; }
		if (level < 0 || level > 2) { send_simple(c, 400, "Bad Request", "application/json", "{\"error\":\"smart must be 0, 1 or 2\"}\n"); return; }
		__atomic_store_n(&s->smart, level, __ATOMIC_RELAXED);
		if (s->lead) __atomic_store_n(&s->lead->smart, level, __ATOMIC_RELAXED);		/* it sends that one's audio */
		snprintf(body, sizeof(body), "{\"smart\":%d}\n", level);
		send_simple(c, 200, "OK", "application/json", body);
		return;
	}
	if (!strncmp(path, "/api/history", 12) && (path[12] == 0 || path[12] == '?'))
	{
		/* a station's readings of the last hour (?f=<home frequency, Hz or MHz> or ?id=<its id in the status>, &after=<count already fetched>) */
		char w[16], idw[16];
		unsigned id = query_word(path, "id", idw, sizeof(idw)) ? (unsigned) strtoul(idw, NULL, 10) : 0;
		double f = query_word(path, "f", w, sizeof(w)) ? atof(w) : 0;
		uint32_t want = f > 0 && f < 1000 ? (uint32_t) (f * 10 + 0.5) * 100000u : (uint32_t) f, after = query_word(path, "after", w, sizeof(w)) ? (uint32_t) strtoul(w, NULL, 10) : 0;
		struct station *s = NULL;
		struct jbuf j;
		int i;
		for (i = 0; i < MAX_STATIONS && !s; i++) if (H.active[i] && (id ? H.stations[i].id == id : H.stations[i].home_freq == want)) s = &H.stations[i];
		if (!s) { send_simple(c, 404, "Not Found", "application/json", "{\"error\":\"no such station\"}\n"); return; }
		jb_init(&j);
		station_history_json(s, &j, after);
		send_simple(c, 200, "OK", "application/json", j.p);
		jb_free(&j);
		return;
	}
	if (!strcmp(path, "/api/scan/last"))
	{
		char *last = scan_last();
		if (last) send_simple(c, 200, "OK", "application/json", last);
		else send_simple(c, 404, "Not Found", "application/json", "{\"error\":\"no scan yet\"}\n");
		free(last);
		return;
	}
	if (!strncmp(path, "/api/scan", 9) && (path[9] == 0 || path[9] == '?' || path[9] == '/'))
	{
		struct scan_params sp;
		const char *q = strchr(path, '?');
		int r;
		memset(&sp, 0, sizeof(sp));
		sp.from_hz = 87500000; sp.to_hz = 108000000;
		sp.gain_tenth_db = H.cfg.agc ? 280 : H.cfg.gain_tenth_db;
		sp.cancel = H.cfg.cancel;
		while (q)
		{
			const char *key = q + 1, *eq = strchr(key, '='), *amp = strchr(key, '&');
			if (eq && (!amp || eq < amp))
			{
				double v = atof(eq + 1);
				size_t klen = (size_t) (eq - key);
				if (klen == 4 && !strncmp(key, "from", 4) && v >= 64 && v <= 108) sp.from_hz = (uint32_t) (v * 1e6 + 0.5);
				else if (klen == 2 && !strncmp(key, "to", 2) && v >= 64 && v <= 108) sp.to_hz = (uint32_t) (v * 1e6 + 0.5);
				else if (klen == 3 && !strncmp(key, "rds", 3)) sp.identify = v != 0;
				else if (klen == 4 && !strncmp(key, "gain", 4) && v >= 0 && v <= 50) sp.gain_tenth_db = (int) (v * 10 + 0.5);
			}
			q = amp;
		}
		sp.from_hz = sp.from_hz / 100000 * 100000;
		if (sp.to_hz <= sp.from_hz) { send_simple(c, 400, "Bad Request", "text/plain", "to must be above from\n"); return; }
		if (scan_running() == 2) { send_simple(c, 409, "Conflict", "text/plain", "a seek is running, try again in a moment\n"); return; }
		r = scan_running() ? 0 : scan_start(&sp);
		if (r == -2 && af_reclaim()) r = scan_start(&sp);
		if (r == -2) { send_simple(c, 503, "Service Unavailable", "text/plain", "no free receiver for a scan\n"); return; }
		c->state = CL_WAIT;				/* answered when the scan finishes */
		c->waiting_scan = 1;
		return;
	}
	if (!strncmp(path, "/api/record/stop", 16) && (path[16] == 0 || path[16] == '?'))
	{
		char id[sizeof(c->rec_id)], body[32];
		struct client *x, *next;
		int n = 0;
		query_word(path, "id", id, sizeof(id));
		for (x = H.clients; x; x = next)
		{
			next = x->gnext;
			if (!x->closed && x->state == CL_STREAM && x->rec_id[0] && !strcmp(x->rec_id, id)) { client_finish(x, "recording stopped"); n++; }
		}
		snprintf(body, sizeof(body), "{\"stopped\":%d}\n", n);
		if (n) send_simple(c, 200, "OK", "application/json", body);
		else send_simple(c, 404, "Not Found", "application/json", body);
		return;
	}
	if (!strcmp(path, "/") || !strcmp(path, "/index.html"))
	{
		send_simple(c, 200, "OK", "text/html; charset=utf-8", page_html);
		return;
	}
	if (!strcmp(path, "/help"))
	{
		send_simple(c, 200, "OK", "text/plain",
				"rtl_fm2stream\n\n"
				"  /                    status page (stations, RDS, band scan, plays in the browser)\n"
				"  /stream/<MHz>.flac   FLAC audio of that station (e.g. /stream/100.4.flac)\n"
				"  /api/status          JSON: receivers, stations, listeners, RDS\n"
				"  /api/scan            JSON: band scan on a free receiver (?from=87.5&to=108&rds=1 to identify)\n"
				"  /api/seek?from=MHZ&dir=1|-1  JSON: the next station up or down, measured now on a free receiver\n"
				"  /api/scan/last       JSON: the result of the last scan (progress of a running one: \"scan\" in /api/status)\n"
				"  /api/history?f=MHZ   JSON: a station's readings of the last hour, one a second (&after=N: only newer ones; ?id=N: by its id in the status)\n"
				"  /api/record/stop     ends the recording with ?id=<id>\n\n"
				"Options when a station is started, e.g. /stream/100.4.flac?if=150&blend=0&gain=28:\n"
				"  if=auto|40|60|80|110|150|200|250  IF bandwidth   blend=0|1  stereo blend   mono=1  mono\n"
				"  gain=DB  fixed tuner gain (disables the AGC)   agc=0|1   af=0  no AF following\n\n"
				"Recording: /stream/100.4.flac?rec=<id> is sent as a download (name=<file name> names it) that\n"
				"  /api/record/stop?id=<id> ends; minutes=N ends any stream by itself after N minutes.\n\n"
				"Send 'Icy-MetaData: 1' to get the station name and RadioText as stream titles.\n");
		return;
	}
	freq = parse_stream_freq(path);
	if (!freq) { send_simple(c, 404, "Not Found", "text/plain", "not found\n"); return; }
	if (strcmp(method, "GET") && strcmp(method, "HEAD")) { send_simple(c, 405, "Method Not Allowed", "text/plain", "GET only\n"); return; }

	{
		char hdr[640], rec_id[sizeof(c->rec_id)], rec_name[100], minutes[16], disposition[160] = "", afw[8];
		int n, is_rec, no_af = query_word(path, "af", afw, sizeof(afw)) && atoi(afw) == 0, no_rx = 0;
		struct station *s;
		/* a recording is the same stream, sent as a download: the browser writes it to its own disk
		 * and the server ends it on request, nothing is stored here */
		is_rec = query_word(path, "rec", rec_id, sizeof(rec_id));
		if (is_rec)
		{
			size_t len;
			if (!rec_id[0]) snprintf(rec_id, sizeof(rec_id), "rec");
			if (!query_word(path, "name", rec_name, sizeof(rec_name) - 5) || !rec_name[0])
			{
				time_t t = time(NULL);
				struct tm tm;
				char when[32];
				localtime_r(&t, &tm);
				strftime(when, sizeof(when), "%Y-%m-%d_%H-%M", &tm);
				snprintf(rec_name, sizeof(rec_name) - 5, "%.1fMHz_%s", freq / 1e6, when);
			}
			if (rec_name[0] == '.') rec_name[0] = '_';
			len = strlen(rec_name);
			if (len < 5 || strcasecmp(rec_name + len - 5, ".flac")) strcat(rec_name, ".flac");
			snprintf(disposition, sizeof(disposition), "Content-Disposition: attachment; filename=\"%s\"\r\n", rec_name);
		}
		icy = find_header(c->req, "Icy-MetaData");
		c->wants_icy = !is_rec && icy && atoi(icy) == 1;
		n = snprintf(hdr, sizeof(hdr), "HTTP/1.0 200 OK\r\nContent-Type: audio/flac\r\nCache-Control: no-cache\r\n"
				"Connection: close\r\nicy-name: FM %.1f MHz\r\n%s%s\r\n", freq / 1e6, disposition,
				c->wants_icy ? "icy-metaint: 16384\r\nicy-pub: 0\r\n" : "");
		/* HEAD: the headers a GET would get, without starting the station (that would take a stick) */
		if (!strcmp(method, "HEAD")) { client_enqueue_bytes(c, hdr, (size_t) n); c->state = CL_RESPONSE; c->close_after_flush = 1; c->active_at = now_s(); return; }

		s = station_find(freq, no_af);
		if (!s)
		{
			struct station_config cfg = H.cfg;
			parse_stream_options(path, &cfg);
			s = station_create(freq, &cfg, c->rx_wait_until > 0, &no_rx);
		}
		else if (strchr(path, '?'))
		{
			struct station_config cfg = H.cfg;
			parse_stream_options(path, &cfg);
			if (cfg.if_bw_khz != s->cfg.if_bw_khz || cfg.blend != s->cfg.blend || cfg.mono != s->cfg.mono || cfg.agc != s->cfg.agc || cfg.gain_tenth_db != s->cfg.gain_tenth_db || cfg.af != s->cfg.af)
				LOGI("%s: options in %s ignored, %.1f MHz is already running (IF %d kHz%s, %s, blend %s, AF %s)", c->peer, path, freq / 1e6,
						station_rx(s)->chan.if_bw_khz, station_rx(s)->if_auto ? " auto" : "", s->cfg.agc ? "AGC" : "fixed gain", s->cfg.blend ? "on" : "off", s->cfg.af ? "on" : "off");
		}
		if (!s && no_rx)
		{
			/* every receiver is taken: a player changing stations may open the new stream a moment before
			   it closes the old one, whose receiver is then free to be handed over; the request waits for that */
			double now = now_s();
			if (c->rx_wait_until == 0)
			{
				c->rx_wait_until = now + RX_WAIT_S;
				LOGI("%s: every receiver is in use, waiting up to %.0f s for one", c->peer, RX_WAIT_S);
			}
			if (now < c->rx_wait_until) { c->state = CL_WAIT_RX; H.rx_waiting = 1; return; }
			LOGI("%s: no receiver came free within %.0f s", c->peer, RX_WAIT_S);
		}
		if (!s)
		{
			send_simple(c, 503, "Service Unavailable", "text/plain", "all receivers are in use\n");
			return;
		}
		if (c->rx_wait_until > 0) LOGI("%s: got a receiver after %.2f s", c->peer, now_s() - (c->rx_wait_until - RX_WAIT_S));
		client_enqueue_bytes(c, hdr, (size_t) n);
		c->state = CL_STREAM;
		c->icy_count = 0;
		if (is_rec) snprintf(c->rec_id, sizeof(c->rec_id), "%s", rec_id);
		if (query_word(path, "minutes", minutes, sizeof(minutes)) && atof(minutes) > 0) c->end_at = now_s() + atof(minutes) * 60.0;
		station_add_client(s, c);
		if (is_rec) LOGI("%s: recording %.1f MHz as %s%s%s (%d listener%s)", c->peer, freq / 1e6, rec_name, c->end_at > 0 ? ", minutes: " : "",
				c->end_at > 0 ? minutes : "", s->nclients, s->nclients == 1 ? "" : "s");
		else if (s->freq != freq) LOGI("%s: listening to %.1f MHz, on %.1f MHz now%s (%d listener%s)", c->peer, freq / 1e6, s->freq / 1e6,
				c->wants_icy ? " with ICY" : "", s->nclients, s->nclients == 1 ? "" : "s");
		else LOGI("%s: listening to %.1f MHz%s (%d listener%s)", c->peer, freq / 1e6, c->wants_icy ? " with ICY" : "",
				s->nclients, s->nclients == 1 ? "" : "s");
	}
}

/*
 * Stream requests waiting for a receiver try again when one may have come free: a connection closed
 * (its station may have no listeners left now), a receiver was given back, every 0.5 s (a stick
 * plugged in, another program letting go of one), and once their time is up (answered 503).
 */
static void retry_waiting_streams(void)
{
	struct client *c, *next;
	double now = now_s();
	unsigned released = devices_released();
	int due = H.closes != H.rx_closes_seen || released != H.rx_released_seen || now - H.rx_tried_at >= 0.5;
	if (!H.rx_waiting) return;
	for (c = H.clients; c && !due; c = c->gnext)
		if (!c->closed && c->state == CL_WAIT_RX && now >= c->rx_wait_until) due = 1;
	if (!due) return;
	H.rx_closes_seen = H.closes;
	H.rx_released_seen = released;
	H.rx_tried_at = now;
	H.rx_waiting = 0;					/* set again by each request that still has to wait */
	for (c = H.clients; c; c = next)
	{
		next = c->gnext;
		if (c->closed || c->state != CL_WAIT_RX) continue;
		handle_request(c);
		if (c->state != CL_WAIT_RX) service_client(c);
	}
}

static void on_readable(struct client *c)
{
	char buf[4096];
	ssize_t n;
	if (c->closed) return;
	n = recv(c->fd, buf, sizeof(buf), MSG_DONTWAIT);
	if (n == 0) { client_close(c, "closed by peer"); return; }
	if (n < 0) { if (errno != EAGAIN && errno != EINTR) client_close(c, strerror(errno)); return; }
	if (c->state != CL_REQUEST) return;		/* ignore anything a streaming client sends */
	if (c->req_len + (size_t) n >= sizeof(c->req) - 1) { client_close(c, "request too long"); return; }
	memcpy(c->req + c->req_len, buf, (size_t) n);
	c->req_len += (size_t) n;
	c->req[c->req_len] = 0;
	if (strstr(c->req, "\r\n\r\n") || strstr(c->req, "\n\n"))
	{
		handle_request(c);
		service_client(c);
	}
}

static void on_accept(void)
{
	for (;;)
	{
		struct sockaddr_in addr;
		socklen_t alen = sizeof(addr);
		int fd = accept(H.listen_fd, (struct sockaddr *) &addr, &alen);
		struct client *c;
		struct epoll_event ev;
		char peer[64];
		int one = 1;
		if (fd < 0)
		{
			if ((errno == EMFILE || errno == ENFILE) && !H.accept_again_at)
			{
				LOGE("no file descriptor left for another connection, trying again in a second");
				H.accept_again_at = now_s() + 1.0;
				listen_events(0);
			}
			return;
		}
		set_nonblock(fd);
		setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
		snprintf(peer, sizeof(peer), "%s:%d", inet_ntoa(addr.sin_addr), ntohs(addr.sin_port));
		c = client_new(fd, peer);
		if (!c) { close(fd); continue; }
		c->gnext = H.clients;
		H.clients = c;
		ev.events = EPOLLIN | EPOLLRDHUP;
		ev.data.ptr = c;
		epoll_ctl(H.epoll_fd, EPOLL_CTL_ADD, fd, &ev);
	}
}

/*
 * For the systemd watchdog: this thread is turning (it calls this), and every station's DSP thread
 * is getting through its chunks while its receiver delivers them. A receiver that stops is the
 * receiver watchdog's business (reap_idle_stations), not a hang.
 */
static int stations_alive(void)
{
	double now = now_s();
	int i, ok = 1;
	for (i = 0; i < MAX_STATIONS; i++)
	{
		struct station *s = &H.stations[i];
		if (!H.active[i]) continue;
		if (s->dsp_beat != s->beat_seen || s->beat_at == 0 || now - last_chunk(s) > 2.0)
		{
			s->beat_seen = s->dsp_beat;
			s->beat_at = now;
			s->beat_reported = 0;
		}
		else if (now - s->beat_at > 10.0)
		{
			if (!s->beat_reported) LOGE("station %.1f MHz: its DSP thread has not moved for %.0f s although samples come in", s->freq / 1e6, now - s->beat_at);
			s->beat_reported = 1;
			ok = 0;
		}
	}
	return ok;
}

static void *http_thread(void *arg)
{
	struct epoll_event events[MAX_EVENTS];
	while (H.running)
	{
		int n = epoll_wait(H.epoll_fd, events, MAX_EVENTS, H.rx_waiting ? 100 : 1000), i;
		for (i = 0; i < n; i++)
		{
			if (events[i].data.ptr == NULL)
			{
				/* listening socket or wake-up: data.ptr is NULL for both, tell them apart by fd */
				on_accept();
				{
					uint64_t v;
					if (read(H.wake_fd, &v, sizeof(v)) > 0)
					{
						struct client *c, *next;
						char *result = scan_take_result();
						for (c = H.clients; c; c = next)
						{
							next = c->gnext;
							if (c->closed) continue;
							if (c->state == CL_STREAM) service_client(c);
							else if (c->state == CL_WAIT && result) { c->waiting_scan = 0; send_simple(c, 200, "OK", "application/json", result); service_client(c); }
						}
						free(result);
					}
				}
				continue;
			}
			{
				struct client *c = events[i].data.ptr;
				if (c->closed) continue;			/* closed while an earlier event of this batch was handled */
				if (events[i].events & (EPOLLHUP | EPOLLERR)) { client_close(c, "hangup"); continue; }
				if (events[i].events & EPOLLIN) on_readable(c);
				if ((events[i].events & EPOLLOUT) && !c->closed) service_client(c);
			}
		}
		if (H.accept_again_at && now_s() >= H.accept_again_at) { H.accept_again_at = 0; listen_events(1); }
		end_timed_streams();
		close_stale_clients();
		reap_idle_stations();
		retry_waiting_streams();		/* (after the closes of this batch and the receivers given back above; before AF checks take one) */
		af_broker();
		share_check();
		free_closed_clients();
		if (stations_alive()) watchdog_kick();
	}
	return NULL;
}

int http_start(const char *bind_addr, int port, const struct station_config *cfg)
{
	struct sockaddr_in addr;
	struct epoll_event ev;
	int one = 1;

	memset(&H, 0, sizeof(H));
	H.cfg = *cfg;
	H.port = port;
	H.listen_fd = socket(AF_INET, SOCK_STREAM, 0);
	setsockopt(H.listen_fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
	memset(&addr, 0, sizeof(addr));
	addr.sin_family = AF_INET;
	addr.sin_port = htons((uint16_t) port);
	if (inet_aton(bind_addr, &addr.sin_addr) == 0) { LOGE("bad bind address %s", bind_addr); return -1; }
	if (bind(H.listen_fd, (struct sockaddr *) &addr, sizeof(addr)) < 0) { LOGE("bind %s:%d: %s", bind_addr, port, strerror(errno)); return -1; }
	if (listen(H.listen_fd, 16) < 0) { LOGE("listen: %s", strerror(errno)); return -1; }
	set_nonblock(H.listen_fd);

	H.epoll_fd = epoll_create1(0);
	H.wake_fd = eventfd(0, EFD_NONBLOCK);
	ev.events = EPOLLIN; ev.data.ptr = NULL;
	epoll_ctl(H.epoll_fd, EPOLL_CTL_ADD, H.listen_fd, &ev);
	ev.events = EPOLLIN; ev.data.ptr = NULL;
	epoll_ctl(H.epoll_fd, EPOLL_CTL_ADD, H.wake_fd, &ev);

	H.running = 1;
	if (pthread_create(&H.thread, NULL, http_thread, NULL)) return -1;
	LOGI("listening on %s:%d", bind_addr, port);
	watchdog_init();
	return 0;
}

void http_stop(void)
{
	int i;
	if (!H.running) return;
	H.running = 0;
	http_wake();
	pthread_join(H.thread, NULL);
	while (H.clients) client_close(H.clients, "server shutting down");
	free_closed_clients();
	for (i = 0; i < MAX_STATIONS; i++) if (H.active[i]) station_destroy(&H.stations[i]);
	close(H.listen_fd);
	close(H.wake_fd);
	close(H.epoll_fd);
}
