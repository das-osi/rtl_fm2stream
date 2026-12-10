/* RTL-SDR stick via librtlsdr, tuned fs/4 above the station so the DC spike falls outside the channel */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include <time.h>
#include <dirent.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/usbdevice_fs.h>
#include <rtl-sdr.h>
#include "source.h"
#include "log.h"

#define USB_BUFFERS		8		/* 8 x 10.7 ms in flight */
#define FIRST_SAMPLES_S	1.5		/* a started stream that has delivered nothing by then is stuck */
#define STOP_GIVE_UP_S	5.0		/* a stream that has not stopped by then is left running (rtl_stop) */

struct rtl_priv
{
	rtlsdr_dev_t *dev;
	pthread_t thread;
	pthread_mutex_t tuner_m;
	volatile int running;
	volatile int stopping;		/* rtl_stop() wants the stream ended */
	volatile int finished;		/* rtlsdr_read_async() has returned */
	int started;				/* the thread exists and has to be joined */
	int abandoned;				/* its stream would not stop: thread and handle left alone (see rtl_stop) */
	iq_callback_t cb;
	void *ctx;
	uint32_t applied_bw;
	volatile unsigned got;		/* transfers delivered since the start */
	uint32_t last_hz;			/* what was asked for last, to set up again after a USB reset */
	int last_gain, have_freq, have_gain;
	int index;
	char serial[256];
	char name[96];				/* the source's name, for the reader thread's log */
};

/* the reader thread and its callback know only the private part: a reader left running by rtl_stop
   keeps it (it is never freed), while the source itself is cleared and used for the next open */
static void rtl_cb(unsigned char *buf, uint32_t len, void *ctx)
{
	struct rtl_priv *p = ctx;
	if (p->stopping) { rtlsdr_cancel_async(p->dev); return; }	/* from inside the stream: always heard */
	p->got++;
	if (p->running) p->cb(buf, len, p->ctx);
}

static void *rtl_thread(void *arg)
{
	struct rtl_priv *p = arg;
	rtlsdr_reset_buffer(p->dev);
	if (!p->stopping) rtlsdr_read_async(p->dev, rtl_cb, p, USB_BUFFERS, SOURCE_CHUNK_BYTES);
	if (p->running && !p->stopping) LOGE("%s: USB stream ended unexpectedly", p->name);
	p->running = 0;
	p->finished = 1;
	return NULL;
}

static void rtl_stop(struct source *s);
static int rtl_set_freq(struct source *s, uint32_t hz);

static int stream_start(struct source *s)
{
	struct rtl_priv *p = s->priv;
	p->stopping = p->finished = 0;
	p->got = 0;
	p->running = 1;
	snprintf(p->name, sizeof(p->name), "%s", s->name);
	if (pthread_create(&p->thread, NULL, rtl_thread, p)) { p->running = 0; return -1; }
	p->started = 1;
	return 0;
}

/* the first transfer, within FIRST_SAMPLES_S (normally it comes after some 20 ms) */
static int first_samples(struct rtl_priv *p)
{
	int i;
	for (i = 0; i < (int) (FIRST_SAMPLES_S * 100) && !p->got && !p->finished; i++)
	{
		struct timespec nap = { 0, 10000000 };
		nanosleep(&nap, NULL);
	}
	return p->got > 0;
}

static int read_sysfs(const char *dir, const char *name, char *out, size_t size)
{
	char path[512];
	FILE *f;
	size_t n;
	snprintf(path, sizeof(path), "/sys/bus/usb/devices/%s/%s", dir, name);
	if (!(f = fopen(path, "r"))) return -1;
	n = fread(out, 1, size - 1, f);
	fclose(f);
	while (n && (out[n - 1] == '\n' || out[n - 1] == '\r')) n--;
	out[n] = 0;
	return 0;
}

/*
 * What unplugging and plugging the stick back in would do: a reset of the USB device (the
 * USBDEVFS_RESET ioctl on its /dev/bus/usb node, which whoever may open the stick may also do).
 * The stick is found by its serial in sysfs; when several sticks share it, none is reset.
 */
static int usb_reset(const char *serial)
{
	DIR *d = opendir("/sys/bus/usb/devices");
	struct dirent *e;
	char found[256] = "", v[256], node[64];
	int matches = 0, fd, r;
	if (!d) return -1;
	while ((e = readdir(d)) != NULL)
	{
		if (e->d_name[0] == '.' || strchr(e->d_name, ':')) continue;		/* devices only, not their interfaces */
		if (read_sysfs(e->d_name, "idVendor", v, sizeof(v)) || strcmp(v, "0bda")) continue;
		if (read_sysfs(e->d_name, "serial", v, sizeof(v)) || strcmp(v, serial)) continue;
		snprintf(found, sizeof(found), "%s", e->d_name);
		matches++;
	}
	closedir(d);
	if (matches != 1) { LOGE("USB reset: %d sticks with the serial %s, none reset", matches, serial); return -1; }
	{
		char bus[32], dev[32];
		if (read_sysfs(found, "busnum", bus, sizeof(bus)) || read_sysfs(found, "devnum", dev, sizeof(dev))) return -1;
		snprintf(node, sizeof(node), "/dev/bus/usb/%03d/%03d", atoi(bus), atoi(dev));
	}
	if ((fd = open(node, O_WRONLY)) < 0) { LOGE("USB reset: cannot open %s", node); return -1; }
	r = ioctl(fd, USBDEVFS_RESET, 0);
	close(fd);
	if (r) { LOGE("USB reset of %s failed", node); return -1; }
	return 0;
}

/* close, reset, open again and set it up as it was */
static int reset_and_reopen(struct source *s)
{
	struct rtl_priv *p = s->priv;
	int i, idx = -1, ok = 0;
	pthread_mutex_lock(&p->tuner_m);
	if (p->dev) rtlsdr_close(p->dev);
	p->dev = NULL;
	if (usb_reset(p->serial) == 0)
		for (i = 0; i < 30 && !ok; i++)			/* it comes back within a second or so */
		{
			struct timespec nap = { 0, 100000000 };
			nanosleep(&nap, NULL);
			idx = rtlsdr_get_index_by_serial(p->serial);
			if (idx < 0) idx = p->index;
			ok = rtlsdr_open(&p->dev, (uint32_t) idx) == 0;
		}
	if (!ok)
	{
		p->dev = NULL;
		pthread_mutex_unlock(&p->tuner_m);
		LOGE("%s: cannot open it again after the USB reset", s->name);
		return -1;
	}
	rtlsdr_set_sample_rate(p->dev, SOURCE_RATE);
	rtlsdr_set_tuner_gain_mode(p->dev, 1);
	if (p->have_gain) rtlsdr_set_tuner_gain(p->dev, p->last_gain);
	p->applied_bw = ~s->tuner_bw;				/* the tuner filter again too */
	pthread_mutex_unlock(&p->tuner_m);
	if (p->have_freq) rtl_set_freq(s, p->last_hz);
	return 0;
}

/*
 * Some sticks open and start fine but then deliver nothing (seen on the Pi after hours of AF checks
 * opening and closing one: rtl_sdr got 0 bytes too, until a USB reset). So the first samples are
 * waited for; without them the stick is reset and started once more. -1 if it stays silent.
 */
static int rtl_start(struct source *s, iq_callback_t cb, void *ctx)
{
	struct rtl_priv *p = s->priv;
	p->cb = cb;
	p->ctx = ctx;
	if (!p->dev || p->abandoned || stream_start(s)) return -1;
	if (first_samples(p)) return 0;
	LOGE("%s: no samples %.1f s after starting, resetting it over USB", s->name, FIRST_SAMPLES_S);
	rtl_stop(s);
	if (p->abandoned) return -1;			/* (its reader still holds the handle: no reset under it) */
	if (reset_and_reopen(s) == 0 && stream_start(s) == 0)
	{
		if (first_samples(p)) { LOGI("%s: delivers again after the USB reset", s->name); return 0; }
		rtl_stop(s);
	}
	LOGE("%s: still no samples after a USB reset", s->name);
	return -1;
}

/*
 * rtlsdr_cancel_async() is ignored while the stream is still starting up, and a stream started
 * after that runs until the next cancel: so cancel until the reader has returned (the callback
 * cancels too, from inside the stream, as soon as the first transfer arrives). A reader that has
 * not returned after STOP_GIVE_UP_S is hung in libusb: waiting on would hang the server (the HTTP
 * thread stops sticks), so it is left as it is, with its handle and state (a small leak; the stick
 * stays busy until the program restarts, and a station asking for it is told so).
 */
static void rtl_stop(struct source *s)
{
	struct rtl_priv *p = s->priv;
	int i;
	if (!p->started) return;
	p->running = 0;
	p->stopping = 1;
	for (i = 0; !p->finished; i++)
	{
		struct timespec nap = { 0, 10000000 };
		if (i >= (int) (STOP_GIVE_UP_S * 100))
		{
			LOGE("%s: the USB stream has not stopped after %.0f s, leaving it (the stick stays busy until a restart)", s->name, STOP_GIVE_UP_S);
			pthread_detach(p->thread);
			p->started = 0;
			p->abandoned = 1;
			return;
		}
		if (p->dev) rtlsdr_cancel_async(p->dev);
		nanosleep(&nap, NULL);
	}
	pthread_join(p->thread, NULL);
	p->started = 0;
}

static int rtl_set_freq(struct source *s, uint32_t hz)
{
	struct rtl_priv *p = s->priv;
	int r;
	pthread_mutex_lock(&p->tuner_m);
	p->last_hz = hz;
	p->have_freq = 1;
	if (!p->dev) { pthread_mutex_unlock(&p->tuner_m); return -1; }
	if (s->tuner_bw != p->applied_bw)
	{
		/* the R820T's IF filter: 350, 450, 550, 700, 900 kHz ... ; the driver centres it on the tuned frequency */
		if (rtlsdr_set_tuner_bandwidth(p->dev, s->tuner_bw)) LOGE("%s: setting the tuner bandwidth to %u Hz failed", s->name, s->tuner_bw);
		else LOGI("%s: tuner filter %s", s->name, s->tuner_bw ? "narrowed" : "default");
		p->applied_bw = s->tuner_bw;
	}
	r = rtlsdr_set_center_freq(p->dev, (uint32_t) ((int64_t) hz + s->tune_offset));
	pthread_mutex_unlock(&p->tuner_m);
	if (r) LOGE("%s: tuning to %u Hz failed", s->name, hz);
	return r;
}

static int rtl_set_gain(struct source *s, int tenth_db)
{
	struct rtl_priv *p = s->priv;
	int r;
	pthread_mutex_lock(&p->tuner_m);
	p->last_gain = tenth_db;
	p->have_gain = 1;
	r = p->dev ? rtlsdr_set_tuner_gain(p->dev, tenth_db) : -1;
	pthread_mutex_unlock(&p->tuner_m);
	return r;
}

static void rtl_close(struct source *s)
{
	struct rtl_priv *p = s->priv;
	rtl_stop(s);
	if (p->abandoned) { s->priv = NULL; return; }		/* its reader may still be inside libusb with them */
	if (p->dev) rtlsdr_close(p->dev);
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

int source_rtlsdr_open(struct source *s, int index, const char *known_serial)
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
	/* the serial the caller knows the stick by: reading it now can come back empty (a USB reset under way) */
	if (known_serial && known_serial[0]) snprintf(serial, sizeof(serial), "%s", known_serial);
	else source_rtlsdr_serial(index, serial, sizeof(serial));
	snprintf(p->serial, sizeof(p->serial), "%s", serial);
	p->index = index;
	s->ops = &rtl_ops;
	s->tune_offset = SOURCE_RATE / 4;
	s->tuner_bw = 0;
	s->priv = p;
	snprintf(s->name, sizeof(s->name), "rtlsdr:%d:%.80s", index, serial);
	LOGI("%s: %s, %d gain steps", s->name, rtlsdr_get_device_name(index), s->gain_count);
	return 0;
}
