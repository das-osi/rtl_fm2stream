/*
 * Replays an rtl_sdr recording (u8 IQ, 1.536 MS/s) in a loop at real-time pace.
 *
 * Band mode (for AF tests): several recordings, each standing for the
 * station at its frequency, and receivers that tune between them. All
 * receivers play the recordings in step with one clock, as if they were
 * listening to the same air; a frequency without a recording delivers
 * receiver noise, and the first two chunks after a retune still come from the
 * old frequency, like the USB transfers in flight of a stick.
 */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <fcntl.h>
#include <unistd.h>
#include <pthread.h>
#include <sys/stat.h>
#include "source.h"
#include "log.h"

#define BAND_MAX		16
#define BAND_STALE		2		/* chunks still from the old frequency after a retune */
#define BAND_MATCH_HZ	50000

static struct { int fd; long long size; uint32_t freq; char path[256]; } band[BAND_MAX];
static int nband;
static struct timespec band_epoch;
static pthread_once_t band_once = PTHREAD_ONCE_INIT;
static void band_epoch_init(void) { clock_gettime(CLOCK_MONOTONIC, &band_epoch); }

struct file_priv
{
	FILE *f;
	pthread_t thread;
	volatile int running;
	iq_callback_t cb;
	void *ctx;
	/* band mode */
	int is_band;
	volatile int sel;			/* recording tuned to, -1 = none (noise) */
	int old_sel, stale;
	pthread_mutex_t m;
	uint64_t rng;
};

static void *file_thread(void *arg)
{
	struct source *s = arg;
	struct file_priv *p = s->priv;
	uint8_t *buf = malloc(SOURCE_CHUNK_BYTES);
	struct timespec next;
	long chunk_ns = (long) (1e9 * (SOURCE_CHUNK_BYTES / 2) / SOURCE_RATE);

	clock_gettime(CLOCK_MONOTONIC, &next);
	while (p->running)
	{
		size_t n = fread(buf, 1, SOURCE_CHUNK_BYTES, p->f);
		if (n < SOURCE_CHUNK_BYTES)
		{
			/* wrap around: fill the rest of the chunk from the start of the file so no samples are lost */
			rewind(p->f);
			n += fread(buf + n, 1, SOURCE_CHUNK_BYTES - n, p->f);
			if (n < SOURCE_CHUNK_BYTES) break;		/* file shorter than one chunk */
		}
		p->cb(buf, n, p->ctx);
		next.tv_nsec += chunk_ns;
		while (next.tv_nsec >= 1000000000L) { next.tv_nsec -= 1000000000L; next.tv_sec++; }
		clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
	}
	free(buf);
	return NULL;
}

static int file_start(struct source *s, iq_callback_t cb, void *ctx)
{
	struct file_priv *p = s->priv;
	p->cb = cb;
	p->ctx = ctx;
	p->running = 1;
	rewind(p->f);
	return pthread_create(&p->thread, NULL, file_thread, s) ? -1 : 0;
}

static void file_stop(struct source *s)
{
	struct file_priv *p = s->priv;
	if (!p->running) return;
	p->running = 0;
	pthread_join(p->thread, NULL);
}

static int file_set_freq(struct source *s, uint32_t hz) { LOGD("%s: tune to %u Hz ignored (file source)", s->name, hz); return 0; }
static int file_set_gain(struct source *s, int tenth_db) { return 0; }

static void file_close(struct source *s)
{
	struct file_priv *p = s->priv;
	file_stop(s);
	fclose(p->f);
	free(p);
	s->priv = NULL;
}

static const struct source_ops file_ops = { file_start, file_stop, file_set_freq, file_set_gain, file_close };

/* --- band mode --- */

static void band_read(int b, long long chunk_index, uint8_t *buf)
{
	long long off = (chunk_index * SOURCE_CHUNK_BYTES) % band[b].size;
	size_t got = 0;
	while (got < SOURCE_CHUNK_BYTES)
	{
		ssize_t n = pread(band[b].fd, buf + got, SOURCE_CHUNK_BYTES - got, (off_t) off);
		if (n <= 0) { memset(buf + got, 128, SOURCE_CHUNK_BYTES - got); return; }
		got += (size_t) n;
		off = (off + n) % band[b].size;
	}
}

/* receiver noise of a stick with nothing on the frequency: about 1.5 LSB rms around the middle */
static void band_noise(struct file_priv *p, uint8_t *buf)
{
	size_t i;
	for (i = 0; i < SOURCE_CHUNK_BYTES; i++)
	{
		int sum = 0, k;
		for (k = 0; k < 4; k++)
		{
			p->rng ^= p->rng << 13; p->rng ^= p->rng >> 7; p->rng ^= p->rng << 17;
			sum += (int) (p->rng & 0xFF);
		}
		/* four uniform bytes: mean 510, sd 147.8 -> sd 1.5 */
		buf[i] = (uint8_t) lrint(127.5 + (sum - 510) * (1.5 / 147.8));
	}
}

static void *band_thread(void *arg)
{
	struct source *s = arg;
	struct file_priv *p = s->priv;
	uint8_t *buf = malloc(SOURCE_CHUNK_BYTES);
	long long chunk_ns = (long long) (1e9 * (SOURCE_CHUNK_BYTES / 2) / SOURCE_RATE);
	struct timespec now;
	long long idx;

	pthread_once(&band_once, band_epoch_init);
	clock_gettime(CLOCK_MONOTONIC, &now);
	idx = ((now.tv_sec - band_epoch.tv_sec) * 1000000000LL + (now.tv_nsec - band_epoch.tv_nsec)) / chunk_ns + 1;
	while (p->running)
	{
		long long t = idx * chunk_ns;
		struct timespec at = band_epoch;
		int sel;
		at.tv_sec += (time_t) (t / 1000000000LL);
		at.tv_nsec += (long) (t % 1000000000LL);
		while (at.tv_nsec >= 1000000000L) { at.tv_nsec -= 1000000000L; at.tv_sec++; }
		clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &at, NULL);
		pthread_mutex_lock(&p->m);
		if (p->stale > 0) { p->stale--; sel = p->old_sel; } else sel = p->sel;
		pthread_mutex_unlock(&p->m);
		if (sel >= 0) band_read(sel, idx, buf); else band_noise(p, buf);
		p->cb(buf, SOURCE_CHUNK_BYTES, p->ctx);
		idx++;
	}
	free(buf);
	return NULL;
}

static int band_start(struct source *s, iq_callback_t cb, void *ctx)
{
	struct file_priv *p = s->priv;
	p->cb = cb;
	p->ctx = ctx;
	p->running = 1;
	return pthread_create(&p->thread, NULL, band_thread, s) ? -1 : 0;
}

static int band_set_freq(struct source *s, uint32_t hz)
{
	struct file_priv *p = s->priv;
	int i, sel = -1;
	for (i = 0; i < nband; i++) if (hz + BAND_MATCH_HZ >= band[i].freq && hz <= band[i].freq + BAND_MATCH_HZ) sel = i;
	pthread_mutex_lock(&p->m);
	if (sel != p->sel) { p->old_sel = p->stale > 0 ? p->old_sel : p->sel; p->stale = BAND_STALE; p->sel = sel; }
	pthread_mutex_unlock(&p->m);
	LOGD("%s: tuned to %.3f MHz (%s)", s->name, hz / 1e6, sel >= 0 ? band[sel].path : "nothing there");
	return 0;
}

static void band_close(struct source *s)
{
	struct file_priv *p = s->priv;
	file_stop(s);
	pthread_mutex_destroy(&p->m);
	free(p);
	s->priv = NULL;
}

static const struct source_ops band_ops = { band_start, file_stop, band_set_freq, file_set_gain, band_close };

int source_file_band_add(const char *path, uint32_t freq_hz)
{
	struct stat st;
	int fd;
	if (nband >= BAND_MAX) { LOGE("too many recordings in the band"); return -1; }
	fd = open(path, O_RDONLY);
	if (fd < 0 || fstat(fd, &st) || st.st_size < SOURCE_CHUNK_BYTES) { LOGE("cannot use %s", path); if (fd >= 0) close(fd); return -1; }
	band[nband].fd = fd;
	band[nband].size = (long long) st.st_size;
	band[nband].freq = freq_hz;
	snprintf(band[nband].path, sizeof(band[nband].path), "%s", path);
	LOGI("band: %s at %.3f MHz", path, freq_hz / 1e6);
	nband++;
	return 0;
}

int source_file_band_open(struct source *s, int index)
{
	struct file_priv *p = calloc(1, sizeof(*p));
	if (!p) return -1;
	p->is_band = 1;
	p->sel = p->old_sel = -1;
	p->rng = 0x9E3779B97F4A7C15ull * (uint64_t) (index + 1);
	pthread_mutex_init(&p->m, NULL);
	s->ops = &band_ops;
	s->tune_offset = SOURCE_RATE / 4;		/* recordings are made 384 kHz above the station */
	s->priv = p;
	snprintf(s->name, sizeof(s->name), "band:%d", index);
	s->gain_count = 0;
	return 0;
}

int source_file_open(struct source *s, const char *path)
{
	struct file_priv *p = calloc(1, sizeof(*p));
	if (!p) return -1;
	p->f = fopen(path, "rb");
	if (!p->f) { LOGE("cannot open %s", path); free(p); return -1; }
	s->ops = &file_ops;
	s->tune_offset = SOURCE_RATE / 4;		/* recordings are made 384 kHz above the station */
	s->priv = p;
	snprintf(s->name, sizeof(s->name), "file:%s", path);
	s->gain_count = 0;
	return 0;
}
