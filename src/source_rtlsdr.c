/* RTL-SDR stick via librtlsdr, tuned fs/4 above the station so the DC spike falls outside the channel */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include <rtl-sdr.h>
#include "source.h"
#include "log.h"

#define USB_BUFFERS		8		/* 8 x 10.7 ms in flight */

struct rtl_priv
{
	rtlsdr_dev_t *dev;
	pthread_t thread;
	pthread_mutex_t tuner_m;
	volatile int running;
	iq_callback_t cb;
	void *ctx;
	uint32_t applied_bw;
};

static void rtl_cb(unsigned char *buf, uint32_t len, void *ctx)
{
	struct source *s = ctx;
	struct rtl_priv *p = s->priv;
	if (p->running) p->cb(buf, len, p->ctx);
}

static void *rtl_thread(void *arg)
{
	struct source *s = arg;
	struct rtl_priv *p = s->priv;
	rtlsdr_reset_buffer(p->dev);
	rtlsdr_read_async(p->dev, rtl_cb, s, USB_BUFFERS, SOURCE_CHUNK_BYTES);
	if (p->running) LOGE("%s: USB stream ended unexpectedly", s->name);
	p->running = 0;
	return NULL;
}

static int rtl_start(struct source *s, iq_callback_t cb, void *ctx)
{
	struct rtl_priv *p = s->priv;
	p->cb = cb;
	p->ctx = ctx;
	p->running = 1;
	return pthread_create(&p->thread, NULL, rtl_thread, s) ? -1 : 0;
}

static void rtl_stop(struct source *s)
{
	struct rtl_priv *p = s->priv;
	if (!p->running) return;
	p->running = 0;
	rtlsdr_cancel_async(p->dev);
	pthread_join(p->thread, NULL);
}

static int rtl_set_freq(struct source *s, uint32_t hz)
{
	struct rtl_priv *p = s->priv;
	int r;
	pthread_mutex_lock(&p->tuner_m);
	if (s->tuner_bw != p->applied_bw)
	{
		/* the R820T's IF filter: 350, 450, 550, 700, 900 kHz ... ; the driver centres it on the tuned frequency */
		if (rtlsdr_set_tuner_bandwidth(p->dev, s->tuner_bw)) LOGE("%s: setting the tuner bandwidth to %u Hz failed", s->name, s->tuner_bw);
		else LOGI("%s: tuner filter %s", s->name, s->tuner_bw ? "narrowed" : "default");
		p->applied_bw = s->tuner_bw;
	}
	r = rtlsdr_set_center_freq(p->dev, hz + s->tune_offset);
	pthread_mutex_unlock(&p->tuner_m);
	if (r) LOGE("%s: tuning to %u Hz failed", s->name, hz);
	return r;
}

static int rtl_set_gain(struct source *s, int tenth_db)
{
	struct rtl_priv *p = s->priv;
	int r;
	pthread_mutex_lock(&p->tuner_m);
	r = rtlsdr_set_tuner_gain(p->dev, tenth_db);
	pthread_mutex_unlock(&p->tuner_m);
	return r;
}

static void rtl_close(struct source *s)
{
	struct rtl_priv *p = s->priv;
	rtl_stop(s);
	rtlsdr_close(p->dev);
	pthread_mutex_destroy(&p->tuner_m);
	free(p);
	s->priv = NULL;
}

static const struct source_ops rtl_ops = { rtl_start, rtl_stop, rtl_set_freq, rtl_set_gain, rtl_close };

int source_rtlsdr_count(void) { return (int) rtlsdr_get_device_count(); }

int source_rtlsdr_serial(int index, char *out, size_t size)
{
	char vendor[256], product[256], serial[256];
	if (rtlsdr_get_device_usb_strings(index, vendor, product, serial)) return -1;
	snprintf(out, size, "%s", serial);
	return 0;
}

int source_rtlsdr_open(struct source *s, int index)
{
	struct rtl_priv *p = calloc(1, sizeof(*p));
	char serial[256] = "";
	int n;

	if (!p) return -1;
	if (rtlsdr_open(&p->dev, index) < 0) { LOGE("cannot open RTL-SDR device %d (in use by another program?)", index); free(p); return -1; }
	pthread_mutex_init(&p->tuner_m, NULL);
	rtlsdr_set_sample_rate(p->dev, SOURCE_RATE);
	rtlsdr_set_tuner_gain_mode(p->dev, 1);
	n = rtlsdr_get_tuner_gains(p->dev, NULL);
	if (n > 0)
	{
		int *all = calloc((size_t) n, sizeof(int));
		if (all)
		{
			rtlsdr_get_tuner_gains(p->dev, all);
			s->gain_count = n > SOURCE_MAX_GAINS ? SOURCE_MAX_GAINS : n;
			memcpy(s->gains, all, (size_t) s->gain_count * sizeof(int));
			free(all);
		}
	}
	source_rtlsdr_serial(index, serial, sizeof(serial));
	s->ops = &rtl_ops;
	s->tune_offset = SOURCE_RATE / 4;
	s->tuner_bw = 0;
	s->priv = p;
	snprintf(s->name, sizeof(s->name), "rtlsdr:%d:%s", index, serial);
	LOGI("%s: %s, %d gain steps", s->name, rtlsdr_get_device_name(index), s->gain_count);
	return 0;
}
