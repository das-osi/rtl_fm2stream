/* replays an rtl_sdr recording (u8 IQ, 1.536 MS/s) in a loop at real-time pace */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <pthread.h>
#include "source.h"
#include "log.h"

struct file_priv
{
	FILE *f;
	pthread_t thread;
	volatile int running;
	iq_callback_t cb;
	void *ctx;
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
