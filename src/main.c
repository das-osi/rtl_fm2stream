/*
 * rtl_fm2stream: FM broadcast receiver for RTL-SDR sticks that serves stations
 * as FLAC streams over HTTP, one receiver per station, any number of listeners.
 *
 * Copyright (C) 2026 das-osi and contributors
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the Free
 * Software Foundation; either version 2 of the License, or (at your option)
 * any later version. See LICENSE.
 *
 * The discriminator, de-emphasis and stereo/RDS approach descend from rtl_fm
 * (rtl-sdr project, GPL-2.0-or-later) and rtl_fm_streamer.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <signal.h>
#include <getopt.h>
#include <pthread.h>
#include "devices.h"
#include "channel.h"
#include "http.h"
#include "log.h"

#define VERSION "0.1.0"

/* a number option's value, which must be one and lie in [lo, hi]; otherwise a message and the program ends */
static double num(const char *opt, const char *v, double lo, double hi)
{
	char *end;
	double x = strtod(v, &end);
	if (end == v || *end || x < lo || x > hi)
	{
		LOGE("--%s %s: a number from %g to %g is needed", opt, v, lo, hi);
		exit(1);
	}
	return x;
}

static void usage(const char *prog)
{
	fprintf(stderr,
		"rtl_fm2stream %s\n"
		"usage: %s [options]\n"
		"  -p, --port N          HTTP port (default 2346)\n"
		"  -b, --bind ADDR       bind address (default 0.0.0.0)\n"
		"  -g, --gain DB         fixed tuner gain in dB instead of the software AGC\n"
		"      --max-gain DB     highest gain the AGC may use (default 40.2)\n"
		"      --if-bw KHZ       IF bandwidth: auto (default), 40, 60, 80, 110, 150, 200 or 250\n"
		"      --flac-level N    FLAC compression level 0..8 (default 1)\n"
		"      --flac-block N    FLAC block size in samples, 16..4608 (default 2048 = 43 ms)\n"
		"      --no-blend        full stereo regardless of signal quality\n"
		"      --mono            mono for every station\n"
		"      --flat-blend      blend all of L-R to mono equally instead of the highs first\n"
		"      --blend-start DB  noise reading up to which stereo stays full (default -45, about 41 dB\n"
		"                        signal-to-noise); the rest of the blend moves with it\n"
		"      --offset-tune     tune the stick 384 kHz above the station instead of onto it (tuners with a DC spike)\n"
		"      --tuner-bw KHZ    experimental: analog IF filter of the tuner (R820T: 350, 450, 550, 700, ...)\n"
		"      --deemphasis US   de-emphasis time constant: 50 (Europe, default) or 75 (Americas, Korea)\n"
		"      --idle S          release a receiver after S seconds without listeners (default 5)\n"
		"      --smart-stereo 0|1|2  stereo by frequency and moment: 0 off (the plain blend), 1 on\n"
		"                        (default), 2 more stereo and a little more noise\n"
		"      --no-cancel       do not take out a stronger neighbour 100 kHz away\n"
		"      --no-af           do not follow the RDS alternative frequencies\n"
		"      --af-interval S   check the AFs on a spare stick every S seconds while reception is\n"
		"                        poor (default 30); fair: twice, good: four times as far apart\n"
		"      --af-poor DB      noise reading above which reception counts as poor (default -33):\n"
		"                        after 10 s of it the AFs are checked at once, and with no spare\n"
		"                        stick the only one searches them (the audio pauses meanwhile)\n"
		"      --af-reg          follow only the exact PI (a car radio's REG on); by default a\n"
		"                        regional variant of the programme counts too (REG off)\n"
		"  -d, --device LIST     RTL-SDR sticks to use, by index or serial, comma separated (default: all)\n"
		"      --max-sticks N    use at most N RTL-SDR sticks\n"
		"      --file PATH       replay an rtl_sdr recording (1.536 MS/s u8 IQ) instead of a stick;\n"
		"                        may be given several times, one virtual receiver each;\n"
		"                        PATH@MHZ: the recordings form a band that --max-sticks receivers tune in\n"
		"      --dump-mpx FILE   debug: write the demodulated MPX (float32, 192 kHz) to FILE\n"
		"  -v, --verbose         debug logging\n"
		"streams:  http://host:port/stream/<MHz>.flac   status: http://host:port/api/status\n",
		VERSION, prog);
}

int main(int argc, char **argv)
{
	static const struct option opts[] = {
		{ "port", 1, 0, 'p' }, { "bind", 1, 0, 'b' }, { "gain", 1, 0, 'g' }, { "max-gain", 1, 0, 'G' },
		{ "if-bw", 1, 0, 'I' }, { "flac-level", 1, 0, 'L' }, { "flac-block", 1, 0, 'B' }, { "no-blend", 0, 0, 'N' }, { "mono", 0, 0, 'm' }, { "flat-blend", 0, 0, 1001 }, { "tuner-bw", 1, 0, 1002 }, { "offset-tune", 0, 0, 1003 }, { "deemphasis", 1, 0, 'E' },
		{ "idle", 1, 0, 'T' }, { "max-sticks", 1, 0, 'M' }, { "device", 1, 0, 'd' }, { "file", 1, 0, 'F' }, { "dump-mpx", 1, 0, 'D' }, { "verbose", 0, 0, 'v' }, { "no-af", 0, 0, 1004 }, { "no-cancel", 0, 0, 1009 }, { "smart-stereo", 1, 0, 1010 }, { "af-interval", 1, 0, 1005 }, { "af-poor", 1, 0, 1006 }, { "af-reg", 0, 0, 1007 }, { "blend-start", 1, 0, 1008 },
		{ "help", 0, 0, 'h' }, { 0, 0, 0, 0 } };
	struct station_config cfg = { 1, 280, 402, 0, 1, 2048, 1, 0, 1, 1, 0, 0, 0, 5.0, 50, NULL, 1, 30.0, -33.0f, 0, -45.0f };
	const char *bind_addr = "0.0.0.0";
	const char *files[MAX_DEVICES];
	int n_files = 0, port = 2346, max_sticks = 0, c;
	const char *stick_list = NULL;
	sigset_t set;
	int sig;

	while ((c = getopt_long(argc, argv, "p:b:g:d:vh", opts, NULL)) != -1)
	{
		switch (c)
		{
		case 'p': port = (int) num("port", optarg, 1, 65535); break;
		case 'b': bind_addr = optarg; break;
		case 'g': cfg.agc = 0; cfg.gain_tenth_db = (int) lrint(num("gain", optarg, 0, 50) * 10); break;
		case 'G': cfg.max_gain_tenth_db = (int) lrint(num("max-gain", optarg, 0, 50) * 10); break;
		case 'I': cfg.if_bw_khz = strcmp(optarg, "auto") ? (int) num("if-bw", optarg, 0, 1000) : 0; break;
		case 'L': cfg.flac_level = (int) num("flac-level", optarg, 0, 8); break;
		case 'B': cfg.flac_blocksize = (int) num("flac-block", optarg, 16, 4608); break;	/* the streamable subset at 48 kHz */
		case 'N': cfg.blend = 0; break;
		case 'm': cfg.mono = 1; break;
		case 1001: cfg.flat_blend = 1; break;
		case 1002: cfg.tuner_bw_khz = (int) num("tuner-bw", optarg, 0, 8000); break;
		case 1003: cfg.offset_tune = 1; break;
		case 1004: cfg.af = 0; break;
		case 1009: cfg.cancel = 0; break;
		case 1010: cfg.smart = (int) num("smart-stereo", optarg, 0, 2); break;
		case 1005: cfg.af_interval_s = num("af-interval", optarg, 5, 3600); break;
		case 1006: cfg.af_poor_db = (float) num("af-poor", optarg, -80, 0); break;
		case 1007: cfg.af_reg = 1; break;
		case 1008: cfg.blend_start_db = (float) num("blend-start", optarg, -70, -25); break;
		case 'E': cfg.deemphasis_us = (int) num("deemphasis", optarg, 50, 75); break;
		case 'T': cfg.idle_timeout_s = num("idle", optarg, 0, 86400); break;
		case 'D': cfg.dump_mpx = optarg; break;
		case 'M': max_sticks = (int) num("max-sticks", optarg, 0, 64); break;
		case 'd': stick_list = optarg; break;
		case 'F': if (n_files < MAX_DEVICES) files[n_files++] = optarg; break;
		case 'v': log_set_level(LOG_DEBUG); break;
		default: usage(argv[0]); return c == 'h' ? 0 : 1;
		}
	}
	if (cfg.deemphasis_us != 50 && cfg.deemphasis_us != 75) { LOGE("--deemphasis must be 50 or 75"); return 1; }
	if (cfg.af_interval_s < 5) { LOGE("--af-interval must be at least 5 s"); return 1; }
	if (cfg.if_bw_khz != 0 && !channel_valid_if_bandwidth(cfg.if_bw_khz))
	{
		LOGE("--if-bw must be auto, 40, 60, 80, 110, 150, 200 or 250");
		return 1;
	}

	/* signals are handled synchronously in main; threads inherit the mask */
	sigemptyset(&set);
	sigaddset(&set, SIGINT);
	sigaddset(&set, SIGTERM);
	sigaddset(&set, SIGPIPE);
	pthread_sigmask(SIG_BLOCK, &set, NULL);

	LOGI("rtl_fm2stream %s", VERSION);
	if (devices_init(files, n_files, max_sticks, stick_list) == 0)
	{
		LOGE("no receiver found (no RTL-SDR stick free, and no --file given)");
		return 1;
	}
	if (http_start(bind_addr, port, &cfg)) return 1;

	sigwait(&set, &sig);
	LOGI("signal %d, shutting down", sig);
	http_stop();
	devices_close();
	return 0;
}
