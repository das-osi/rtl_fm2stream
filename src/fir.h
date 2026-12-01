#ifndef FIR_H
#define FIR_H
/* windowed-sinc FIR design, normalised to unity DC/passband gain (taps are symmetric) */
enum fir_window { FIR_HAMMING, FIR_BLACKMAN };
void fir_lowpass(float *h, int taps, double cutoff_hz, double rate);				/* Hamming */
void fir_lowpass_win(float *h, int taps, double cutoff_hz, double rate, enum fir_window win);
void fir_bandpass(float *h, int taps, double lo_hz, double hi_hz, double rate);
#endif
