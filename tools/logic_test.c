/*
 * Logic test of the stereo decoder (src/side.c, src/stereo.c), on made-up signals: what has to hold whatever is on the
 * air. tools/logic_test.sh builds and runs it; it ends with the number of tests that failed.
 */
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include "side.h"
#include "stereo.h"

#define FS		48000
#define LEN		(FS * 8)
#define RAD		2.454f			/* 75 kHz of deviation in the demodulator's units */

static int failed;
static uint64_t seed = 88172645463325252ull;

static double uni(void) { seed ^= seed << 13; seed ^= seed >> 7; seed ^= seed << 17; return (double) (seed >> 11) / 9007199254740992.0; }
static double gauss(void) { double x = 0; int i; for (i = 0; i < 12; i++) x += uni(); return x - 6; }
static double db(double p) { return 10 * log10(p + 1e-30); }
static void check(const char *what, int ok, const char *fmt, double v)
{
	printf("%s %-66s ", ok ? "ok  " : "FAIL", what); printf(fmt, v); printf("\n");
	if (!ok) failed++;
}

/* ---- side.c: L-R by frequency and moment ---- */
static struct side sd;
static float S[LEN], D[LEN], Q[LEN], s0[LEN], d0[LEN], q0[LEN], in[LEN], ref[LEN], m1[LEN], m2[LEN];

static double power(const float *v, int from, int to) { double p = 0; int i; for (i = from; i < to; i++) p += (double) v[i] * v[i]; return p / (to - from); }
/* what comes out against what went in SIDE_N frames before */
static double error(const float *out, const float *was, int from, int to) { double p = 0; int i; for (i = from; i < to; i++) { double e = out[i] - was[i - SIDE_N]; p += e * e; } return p / (to - from); }
static void process(int on, int piece) { int i; side_init(&sd); sd.cap = sd.cap_to = 1; for (i = 0; i < LEN; i += piece) side_process(&sd, S + i, D + i, Q + i, i + piece > LEN ? LEN - i : piece, on); }
/* eight tones that start and die away, and some noise: as uneven as music */
static void music(float *m, int which)
{
	double ph[8] = { 0 }, f[8], e[8] = { 0 }, z = 0; uint64_t keep = seed; int i, k;
	seed = 1234567ull * (uint64_t) (which + 1);
	for (k = 0; k < 8; k++) f[k] = 110;
	for (i = 0; i < LEN; i++)
	{
		double y = 0;
		if (i % 9600 == 0) { k = (int) (uni() * 8); f[k] = 110 * pow(2, 6.5 * uni()); e[k] = 1; }
		for (k = 0; k < 8; k++) { ph[k] += 2 * M_PI * f[k] / FS; e[k] *= 0.99993; y += e[k] * sin(ph[k]); }
		z += 0.3 * (gauss() * e[0] - z);
		m[i] = (float) (y * 0.3 + z * 0.2);
	}
	seed = keep;
}
static void noise(int from, int to, double side, double quad) { int i; for (i = from; i < to; i++) { D[i] += (float) (side * gauss()); Q[i] = (float) (quad * gauss()); } }
static void mono(void) { int i; for (i = 0; i < LEN; i++) { S[i] = m1[i]; D[i] = 0; } }
/* how much the noise (all there is in L-R) is turned down between two moments (s) */
static double down(double from, double to) { int a = (int) (from * FS), b = (int) (to * FS); return db(power(D, a + SIDE_N, b + SIDE_N)) - db(power(in, a, b)); }
static void with_noise(void) { memcpy(in, D, sizeof in); process(1, 480); }

static void test_side(void)
{
	static const char *name[] = { "left only", "right only", "opposite phase, L+R silent", "two different channels", "mono, L-R silent" };
	double v, w; int i, j, n;
	music(m1, 1); music(m2, 2);

	printf("without noise nothing changes:\n");
	for (j = 0; j < 5; j++)
	{
		for (i = 0; i < LEN; i++)
		{
			float l = j == 1 ? 0 : m1[i], r = j == 0 ? 0 : j == 1 || j == 4 ? m1[i] : j == 2 ? -m1[i] : m2[i];
			S[i] = s0[i] = (l + r) / 2; D[i] = d0[i] = (l - r) / 2; Q[i] = 0;
		}
		process(1, 480);
		v = db(error(D, d0, FS, LEN)) - db(power(d0, FS, LEN)); w = error(S, s0, FS, LEN);
		if (j == 4) check(name[j], power(D, 0, LEN) == 0 && w == 0, "L-R %g", power(D, 0, LEN)); else check(name[j], v < -100 && w == 0, "error %.0f dB", v);
	}

	printf("bookkeeping:\n");
	for (i = 0; i < LEN; i++) { S[i] = s0[i] = (m1[i] + m2[i]) / 2; Q[i] = q0[i] = (float) (0.01 * gauss()); D[i] = d0[i] = (m1[i] - m2[i]) / 2 + (float) (0.01 * gauss()); }
	process(0, 480);
	for (i = SIDE_N, n = 0; i < LEN; i++) n += D[i] != d0[i - SIDE_N] || S[i] != s0[i - SIDE_N];
	check("switched off: everything as it came, just as late", n == 0, "%.0f differ", n);
#define AGAIN(f) for (i = 0; i < LEN; i++) { S[i] = (float) (s0[i] * (f)); D[i] = (float) (d0[i] * (f)); Q[i] = (float) (q0[i] * (f)); }
	AGAIN(1) process(1, 256); memcpy(ref, D, sizeof ref);
	{ static const int piece[] = { 1, 7, 480, 513, 4096 }; for (j = 0, n = 0; j < 5; j++) { AGAIN(1) process(1, piece[j]); for (i = 0; i < LEN; i++) n += D[i] != ref[i]; } }
	check("the same in pieces of 1, 7, 480, 513 and 4096 frames", n == 0, "%.0f differ", n);
	for (j = 0, w = -300; j < 4; j++)
	{
		double f = pow(10, j * 2 - (j < 2 ? 4 : 2)), e = 0;		/* 0.0001, 0.01, 100, 10000 */
		AGAIN(f) process(1, 480);
		for (i = FS; i < LEN; i++) e += (D[i] / f - ref[i]) * (D[i] / f - ref[i]);
		v = db(e / (LEN - FS)) - db(power(ref, FS, LEN)); if (v > w) w = v;
	}
	check("the same at 0.0001 to 10000 times the level", w < -60, "difference %.0f dB", w);

	printf("noise, 30 dB below the programme:\n");
	mono(); memset(S, 0, sizeof S); noise(0, LEN, 0.01, 0.01); with_noise(); check("silence: L-R turned down", down(1, 7.9) < -29, "%.1f dB", down(1, 7.9));
	mono(); noise(0, LEN, 0.01, 0.01); with_noise(); check("mono programme: as in silence", down(1, 7.9) < -29, "%.1f dB", down(1, 7.9));
	for (j = 0; j < 3; j++) { mono(); noise(0, LEN, 0.01 * pow(10, (j ? j : 0.25) / 20.0), 0.01); with_noise(); check(j == 0 ? "   with 0.25 dB more noise than the quadrature tells" : j == 1 ? "   with 1 dB more" : "   with 2 dB more", down(1, 7.9) < (j == 0 ? -28 : j == 1 ? -18 : -14), "%.1f dB", down(1, 7.9)); }	/* (real stations: 0.02) */
	mono(); for (i = 0; i < 4 * FS; i++) D[i] = 0.5f * m1[i];
	noise(0, LEN, 0.01, 0.01); with_noise(); check("the stereo stops, the mono goes on: quiet again after 0.4 s", down(4.4, 4.8) < -20, "%.1f dB", down(4.4, 4.8)); check("   and after 2 s", down(6, 7.9) < -23, "%.1f dB", down(6, 7.9));
	for (i = 0; i < LEN; i++) { S[i] = i % 24000 < 9600 ? (float) (0.5 * sin(2 * M_PI * 1000 * i / FS)) : 0; D[i] = d0[i] = 0.1f * S[i]; }
	noise(0, LEN, 0.01, 0.01); process(1, 480);
	for (v = w = 0, j = 6; j < 15; j++) for (i = j * 24000; i < j * 24000 + 960; i++) { v += (double) D[i + SIDE_N] * d0[i]; w += (double) d0[i] * d0[i]; }
	check("a faint tone starts: kept of its first 20 ms", v / w > 0.9, "%.0f %%", 100 * v / w);
	mono(); noise(0, 3 * FS, 0.01, 0.01); noise(3 * FS, 5 * FS, 0.1, 0.1); noise(5 * FS, LEN, 0.01, 0.01); with_noise();
	check("the noise jumps up by 20 dB: turned down in the first 0.1 s", down(3, 3.1) < -25, "%.1f dB", down(3, 3.1)); check("   and after 0.5 s", down(3.5, 5) < -23, "%.1f dB", down(3.5, 5));
	for (w = -300, j = 0; j < 20; j++) { v = down(5 + 0.1 * j, 5.1 + 0.1 * j); if (v > w) w = v; }
	check("   and back: nothing of it is left over", w < 0.5, "at most %.1f dB", w);

	mono(); noise(0, LEN, 0.01, 0.01);
	for (i = 0; i < LEN; ) { int to = i + 480 + (int) (uni() * 1440); i += (int) (uni() * 12000); to += i; if (to > LEN) to = LEN; if (i < to) { memset(D + i, 0, (size_t) (to - i) * sizeof *D); noise(i, to, 0.06, 0.06); } i = to; }
	with_noise(); check("bursts of 10 to 40 ms, 15 dB up: turned down all the time", down(1, 7.9) < -26, "%.1f dB", down(1, 7.9));

	printf("rough handling:\n");
	for (j = 0, n = 0, w = 0; j < 400; j++)
	{
		double e1 = 0, e2 = 0; int k, L = 24000;
		side_init(&sd); sd.cap = sd.cap_to = 1;
		for (i = 0; i < L; i += 480)
		{
			double ls = pow(10, 12 * uni() - 8), ld = pow(10, 12 * uni() - 8), lq = pow(10, 12 * uni() - 8); float lo, hi; int mode = (int) (uni() * 6);
			for (k = i; k < i + 480; k++)
			{
				S[k] = (float) (mode == 1 ? 0 : ls * gauss()); D[k] = (float) (mode == 2 ? 0 : mode == 3 ? ld : ld * gauss()); Q[k] = (float) (mode == 4 ? 0 : lq * gauss());
				if (mode == 5 && k % 97) S[k] = D[k] = Q[k] = 0;
				e1 += (double) D[k] * D[k];
			}
			side_process(&sd, S + i, D + i, Q + i, 480, 1); side_kept(&sd, &lo, &hi);
			n += !(lo >= 0 && lo <= 1 && hi >= 0 && hi <= 1);
		}
		for (i = 0; i < L; i++) { n += !(D[i] > -1e30f && D[i] < 1e30f); e2 += (double) D[i] * D[i]; }
		if (e1 > 0 && e2 / e1 > w) w = e2 / e1;
	}
	check("400 runs of any levels, gaps, steps, DC and clicks: all finite", n == 0, "%.0f bad", n); check("   and never louder than it came", w <= 1.0001, "at most %.3f of the power", w);
}

/* ---- stereo.c: pilot, fades, readings ---- */
static struct stereo st;
static double pilot = 0.09, left = 0.4, right, rough, sep, diff, step, last;		/* the signal; what came out: separation, power of L-R, largest step in it */
static long t;
static void listen(double seconds)
{
	static float mpx[1920], out[2 * 480 + 2]; double n1 = 0, n2 = 0, pl = 0, pr = 0, pd = 0; int i, k, q, n = 0;
	step = 0;
	for (k = 0; k < (int) (seconds * 100 + 0.5); k++)
	{
		for (i = 0; i < 1920; i++, t++)
		{
			double w = 2 * M_PI * 19000 * (double) t / 192000, a = sin(2 * M_PI * 1000 * (double) t / 192000), x = gauss();
			mpx[i] = RAD * (float) ((left + right) / 2 * a + (left - right) / 2 * a * sin(2 * w) + pilot * sin(w) + rough * (x - n2)); n2 = n1; n1 = x;
		}
		q = stereo_process(&st, mpx, 1920, out);
		for (i = 0; i < q; i++, n++)
		{
			double d = out[2 * i] - out[2 * i + 1];
			pl += out[2 * i] * out[2 * i]; pr += out[2 * i + 1] * out[2 * i + 1]; pd += d * d;
			if (fabs(d - last) > step) step = fabs(d - last);
			last = d;
		}
	}
	sep = db(pl / n) - db(pr / n); diff = pd / n;
}
static void test_stereo(void)
{
	double own, s, before = 1, reading = -200; int i, falls = 1;
	stereo_init(&st, 50); st.use_62k = 1; st.neighbour_db = -99;
	printf("pilot and fades, a tone on the left:\n");
	listen(2); listen(1); own = step; check("separation", sep > 50, "%.1f dB", sep);
	left = 0; right = 0.4; listen(0.5); listen(1); check("   on the right", sep < -50, "%.1f dB", -sep); left = 0.4; right = 0; listen(0.5); listen(1);
	pilot = 0; listen(1); s = step; listen(1); check("the pilot goes: mono, exactly", diff == 0, "L-R %g", diff); check("   no click on the way (largest step, 1 = the tone's own)", s < 1.3 * own, "%.2f", s / own);	/* (noticed after 85 ms) */
	pilot = 0.09; listen(2); s = step; listen(1); check("   and comes back: stereo", sep > 50, "%.1f dB", sep); check("   no click", s < 1.05 * own, "%.2f", s / own);
	st.force_mono = 1; listen(1); s = step; listen(0.5); check("the IF filter gets narrow: mono, exactly", diff == 0, "L-R %g", diff); st.force_mono = 0; listen(1.5); if (step > s) s = step; listen(0.5); check("   and wide again, no click", sep > 50 && s < 1.05 * own, "%.2f", s / own);
	st.multipath = 40; listen(1); listen(0.5); check("echoes, 40 %: mono, exactly", diff == 0, "L-R %g", diff);
	st.multipath = 21; listen(1.5); check("   21 %: half", fabs(st.side.cap - 0.5) < 0.01, "%.2f", st.side.cap); st.multipath = 5; listen(1.5); check("   5 %: all of it", st.side.cap == 1, "%.2f", st.side.cap);
	printf("       noise reading and how much of L-R may pass:");
	for (i = 0; i < 18; i++)
	{
		rough = 0.022 * pow(10, i * 0.06); listen(4); printf(" %.0f: %.2f", st.n62_db, st.side.cap);
		if (st.side.cap > before + 0.001 || st.n62_db < reading || (st.n62_db < -26.5 && st.side.cap < 1)) falls = 0;
		before = st.side.cap; reading = st.n62_db;
	}
	printf("\n"); check("more noise, never more stereo: all to -26 dB, none from -23 dB", falls && before == 0, "%.2f", before);
	rough = 0.0001; listen(5); listen(0.5); check("the noise goes: stereo again", sep > 50, "%.1f dB", sep);
	pilot = 0; left = right = 0.4; for (falls = 1, i = 0; i < 8; i++) { rough = 0.003 * pow(10, i * 0.25); stereo_init(&st, 50); st.neighbour_db = -99; listen(4); if (st.pilot || diff != 0) falls = 0; }
	check("no pilot, any noise: never taken for stereo", falls, "L-R %g", diff); pilot = 0.09; left = 0.4; right = 0; stereo_init(&st, 50); st.neighbour_db = -99; listen(3);
	st.blend_enabled = 0; rough = 0.05; listen(5); check("--no-blend: all of it in heavy noise", st.side.cap == 1, "%.2f", st.side.cap); pilot = 0; listen(2); listen(0.5); check("   but not without a pilot", diff == 0, "L-R %g", diff);
}

int main(void)
{
	test_side(); test_stereo();
	if (failed) printf("%d FAILED\n", failed); else printf("all passed\n");
	return failed;
}
