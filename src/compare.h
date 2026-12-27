/*
 * Which of two receptions of one programme sounds cleaner? (AF following, two receivers.)
 *
 * Both streams, lined up in time, are cut into spectra; what is common to them is the programme, the rest of
 * each is its own noise and distortion, whatever made it: receiver noise, a neighbour splattering in, the IF
 * filter cutting into the modulation, multipath. A noise reading outside the audio band knows only the first
 * of these (see docs/DEVELOPMENT.md, "Listening before switching").
 */
#ifndef COMPARE_H
#define COMPARE_H
#include <stdint.h>

#define CMP_N			2048			/* one spectrum: 43 ms at 48 kHz */
#define CMP_HOP			(CMP_N / 2)

struct compare;
struct compare *compare_new(void);
void compare_free(struct compare *c);
/* one more spectrum of both: CMP_N frames (L,R) from frame ia of ring a and frame ib of ring b, rings of size frames */
void compare_feed(struct compare *c, const float *a, uint64_t ia, const float *b, uint64_t ib, unsigned size);
/* seconds taken so far (whole pieces of 2 s) */
float compare_seconds(const struct compare *c);
/*
 * The programme over its own noise and distortion, weighted as the ear hears noise (ITU-R 468, 0.3..15 kHz), dB, for a
 * and b; about 30 dB is as far as it sees. Returns 0, or -1: too quiet, or too little in common to tell.
 */
int compare_result(struct compare *c, float *snr_a, float *snr_b);
#endif
