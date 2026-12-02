/* in-place radix-2 complex FFT (float, planar), for the audio alignment of an AF switch */
#ifndef FFT_H
#define FFT_H
/* n must be a power of two; inverse = 1 computes the unscaled inverse transform */
void fft(float *re, float *im, int n, int inverse);
#endif
