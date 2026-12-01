#include <stdlib.h>
#include <FLAC/stream_encoder.h>
#include "flacenc.h"
#include "log.h"

struct flacenc
{
	FLAC__StreamEncoder *enc;
	flac_out_t out;
	void *ctx;
	int header_done;
};

static FLAC__StreamEncoderWriteStatus write_cb(const FLAC__StreamEncoder *enc, const FLAC__byte buffer[],
		size_t bytes, uint32_t samples, uint32_t current_frame, void *client_data)
{
	struct flacenc *e = client_data;
	if (samples > 0) e->header_done = 1;
	e->out(buffer, bytes, !e->header_done, e->ctx);
	return FLAC__STREAM_ENCODER_WRITE_STATUS_OK;
}

struct flacenc *flacenc_create(int level, int blocksize, flac_out_t out, void *ctx)
{
	struct flacenc *e = calloc(1, sizeof(*e));
	FLAC__StreamEncoderInitStatus st;
	if (!e) return NULL;
	e->out = out;
	e->ctx = ctx;
	e->enc = FLAC__stream_encoder_new();
	FLAC__stream_encoder_set_channels(e->enc, 2);
	FLAC__stream_encoder_set_bits_per_sample(e->enc, 16);
	FLAC__stream_encoder_set_sample_rate(e->enc, 48000);
	FLAC__stream_encoder_set_compression_level(e->enc, level);
	FLAC__stream_encoder_set_blocksize(e->enc, blocksize);
	FLAC__stream_encoder_set_streamable_subset(e->enc, true);
	FLAC__stream_encoder_set_total_samples_estimate(e->enc, 0);
	st = FLAC__stream_encoder_init_stream(e->enc, write_cb, NULL, NULL, NULL, e);
	if (st != FLAC__STREAM_ENCODER_INIT_STATUS_OK)
	{
		LOGE("FLAC encoder init failed: %s", FLAC__StreamEncoderInitStatusString[st]);
		FLAC__stream_encoder_delete(e->enc);
		free(e);
		return NULL;
	}
	return e;
}

int flacenc_process(struct flacenc *e, const int32_t *interleaved, int frames)
{
	return FLAC__stream_encoder_process_interleaved(e->enc, interleaved, frames) ? 0 : -1;
}

void flacenc_destroy(struct flacenc *e)
{
	if (!e) return;
	FLAC__stream_encoder_delete(e->enc);
	free(e);
}
