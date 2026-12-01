/* libFLAC stream encoder producing a streamable FLAC byte stream (no seeking, no MD5) */
#ifndef FLACENC_H
#define FLACENC_H
#include <stdint.h>
#include <stddef.h>

typedef void (*flac_out_t)(const uint8_t *data, size_t len, int is_header, void *ctx);

struct flacenc;
struct flacenc *flacenc_create(int level, int blocksize, flac_out_t out, void *ctx);
int flacenc_process(struct flacenc *e, const int32_t *interleaved, int frames);
void flacenc_destroy(struct flacenc *e);
#endif
