#ifndef FIR_H
#define FIR_H
/* windowed-sinc FIR design, normalised to unity DC/passband gain (taps are symmetric) */
enum fir_window { FIR_HAMMING, FIR_BLACKMAN };
void fir_lowpass(float *h, int taps, double cutoff_hz, double rate);				/* Hamming */
void fir_lowpass_win(float *h, int taps, double cutoff_hz, double rate, enum fir_window win);
/*
 * Symmetric filters of 47 taps, given by the first 24 (the middle one last), late by 23 samples: out[i] = sum h[k] x[i - k].
 * x has 46 samples of history in front. Sixteen outputs at a time stay in registers while the taps go by, two taps per
 * multiplication: twice as fast on the Pi 3 as a dot product per output.
 */
#define FIR_SYM_DELAY	23
void fir_sym_lowpass(float *h, double cutoff_hz, double rate);
void fir_sym(const float *restrict h, const float *restrict x, int n, float *restrict out);
void fir_bandpass(float *h, int taps, double lo_hz, double hi_hz, double rate);
#endif
