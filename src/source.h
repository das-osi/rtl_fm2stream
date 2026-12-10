/*
 * IQ sample source: an RTL-SDR stick, or a file with recorded samples for
 * testing. Sources deliver unsigned 8-bit interleaved I/Q at `rate` Hz in
 * chunks to the callback, from a thread of their own.
 */
#ifndef SOURCE_H
#define SOURCE_H
#include <stdint.h>
#include <stddef.h>

#define SOURCE_RATE			1536000		/* fixed capture rate; the channelizer assumes it */
#define SOURCE_CHUNK_BYTES	32768		/* 16384 IQ pairs = 10.7 ms */
#define SOURCE_MAX_GAINS	64

typedef void (*iq_callback_t)(const uint8_t *iq, size_t len, void *ctx);

struct source;
struct source_ops
{
	int (*start)(struct source *s, iq_callback_t cb, void *ctx);	/* begin delivering chunks */
	void (*stop)(struct source *s);									/* stop, join the thread */
	int (*set_freq)(struct source *s, uint32_t hz);				/* station frequency (the source applies its own offset) */
	int (*set_gain)(struct source *s, int tenth_db);
	void (*close)(struct source *s);
};

struct source
{
	const struct source_ops *ops;
	void *priv;
	char name[96];
	int gains[SOURCE_MAX_GAINS];	/* available tuner gains in tenths of dB, ascending */
	int gain_count;					/* 0 = no gain control */
	int32_t tune_offset;			/* the tuner is set this far above the station: +-SOURCE_RATE/4 or 0; applied at set_freq */
	uint32_t tuner_bw;				/* analog IF filter of the tuner in Hz, 0 = the driver's default; applied at set_freq */
};

/* backends */
int source_file_open(struct source *s, const char *path);
/* a band of recordings for AF tests: files at their frequencies, receivers that tune between them in step */
int source_file_band_add(const char *path, uint32_t freq_hz);
int source_file_band_open(struct source *s, int index);
#ifdef WITH_RTLSDR
int source_rtlsdr_open(struct source *s, int index, const char *known_serial);
int source_rtlsdr_count(void);
int source_rtlsdr_serial(int index, char *out, size_t size);
#endif

#endif
