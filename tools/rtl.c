// Round-trip latency, measured the way a DAW sees it: ONE process, playback
// and capture linked (they start on the same frame), a small period, and a
// marker sent out and found again in the capture.
//
//   gcc -O2 -o rtl tools/rtl.c -lasound
//   ./rtl [device] [rate] [period] [periods] [channel] [format]
//   ./rtl hw:3,0 96000 32 2 1 S24_3LE [seconds] [v]   (v: print every marker)
//
// The playback stream is primed with `periods` periods of silence before the
// start (what any duplex client does), so the figure includes the host
// buffering, exactly like the RTL a DAW reports: frames from "written to
// playback position n" to "read back at capture position m", m - n.
// The loop must be bit-exact (a network loop is): the marker is 32 random
// non-zero samples found by exact comparison.
#define _GNU_SOURCE
#include <alsa/asoundlib.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <sched.h>

#define NCH 16
#define MARK 32                // marker samples (at most one period)

static snd_pcm_t *open_pcm(const char *dev, snd_pcm_stream_t dir, unsigned rate,
                           snd_pcm_uframes_t period, unsigned periods, snd_pcm_format_t fmt)
{
    snd_pcm_t *p;
    if (snd_pcm_open(&p, dev, dir, 0) < 0) { fprintf(stderr, "open %s failed\n", dev); exit(1); }
    snd_pcm_hw_params_t *hw; snd_pcm_hw_params_alloca(&hw);
    snd_pcm_hw_params_any(p, hw);
    snd_pcm_hw_params_set_access(p, hw, SND_PCM_ACCESS_RW_INTERLEAVED);
    snd_pcm_hw_params_set_format(p, hw, fmt);
    snd_pcm_hw_params_set_channels(p, hw, NCH);
    snd_pcm_hw_params_set_rate(p, hw, rate, 0);
    snd_pcm_hw_params_set_period_size(p, hw, period, 0);
    snd_pcm_hw_params_set_periods(p, hw, periods, 0);
    int e = snd_pcm_hw_params(p, hw);
    if (e < 0) { fprintf(stderr, "hw_params (%s): %s\n", dir == SND_PCM_STREAM_PLAYBACK ? "play" : "cap", snd_strerror(e)); exit(1); }
    snd_pcm_uframes_t ps, bs; snd_pcm_hw_params_get_period_size(hw, &ps, 0); snd_pcm_hw_params_get_buffer_size(hw, &bs);
    fprintf(stderr, "%s: period %lu, buffer %lu frames\n", dir == SND_PCM_STREAM_PLAYBACK ? "play" : "cap ", ps, bs);
    snd_pcm_sw_params_t *sw; snd_pcm_sw_params_alloca(&sw);
    snd_pcm_sw_params_current(p, sw);
    snd_pcm_sw_params_set_start_threshold(p, sw, dir == SND_PCM_STREAM_PLAYBACK ? bs : 1);
    snd_pcm_sw_params_set_avail_min(p, sw, ps);
    snd_pcm_sw_params(p, sw);
    return p;
}

static void put(uint8_t *f, int bps, int32_t v)     // v: 24-bit value, left-justified for 32-bit
{
    if (bps == 3) { f[0] = v; f[1] = v >> 8; f[2] = v >> 16; }
    else { uint32_t u = (uint32_t)v << 8; f[0] = u; f[1] = u >> 8; f[2] = u >> 16; f[3] = u >> 24; }
}
static int32_t get(const uint8_t *f, int bps)
{
    if (bps == 3) return (int32_t)((uint32_t)f[0] | f[1] << 8 | f[2] << 16) << 8 >> 8;
    return (int32_t)((uint32_t)f[0] | f[1] << 8 | f[2] << 16 | (uint32_t)f[3] << 24) >> 8;
}

int main(int argc, char **argv)
{
    const char *dev = argc > 1 ? argv[1] : "hw:3,0";
    unsigned rate = argc > 2 ? atoi(argv[2]) : 96000;
    snd_pcm_uframes_t period = argc > 3 ? atoi(argv[3]) : 32;
    unsigned periods = argc > 4 ? atoi(argv[4]) : 2;
    int ch = (argc > 5 ? atoi(argv[5]) : 1) - 1;
    snd_pcm_format_t fmt = argc > 6 && !strcmp(argv[6], "S32_LE") ? SND_PCM_FORMAT_S32_LE : SND_PCM_FORMAT_S24_3LE;
    const int bps = fmt == SND_PCM_FORMAT_S32_LE ? 4 : 3, fb = NCH * bps;

    struct sched_param sp = { .sched_priority = 80 };
    if (sched_setscheduler(0, SCHED_FIFO, &sp) != 0) fprintf(stderr, "(no SCHED_FIFO: xruns are more likely)\n");

    snd_pcm_t *pl = open_pcm(dev, SND_PCM_STREAM_PLAYBACK, rate, period, periods, fmt);
    snd_pcm_t *cp = open_pcm(dev, SND_PCM_STREAM_CAPTURE, rate, period, periods, fmt);
    if (snd_pcm_link(cp, pl) < 0) { fprintf(stderr, "snd_pcm_link failed: alignment not guaranteed\n"); return 1; }

    int32_t mark[MARK];
    srand(12345);
    for (int i = 0; i < MARK; i++) { int32_t v = (rand() & 0x7FFFFF) | 0x100000; mark[i] = (rand() & 1) ? v : -v; }

    const long mlen = (long)period < MARK ? (long)period : MARK;
    uint8_t *buf = calloc(period, fb);
    for (unsigned i = 0; i < periods; i++) snd_pcm_writei(pl, buf, period);   // prime: starts both (linked)

    const long secs = argc > 7 ? atol(argv[7]) : 4;
    const int verbose = argc > 8;
    const long total = rate * secs;
    long wpos = periods * period, rpos = 0, mark_at = -1, found_at = -1;
    int match = 0, xruns = 0, results = 0;
    long sum = 0, mn = 1 << 30, mx = 0;
    while (rpos < total) {
        snd_pcm_sframes_t n = snd_pcm_readi(cp, buf, period);
        if (n < 0) { xruns++; snd_pcm_prepare(cp); snd_pcm_prepare(pl); fprintf(stderr, "xrun (capture): restart\n"); return 2; }
        for (long f = 0; f < n; f++) {                     // look for the marker in the capture
            const int32_t v = get(buf + f * fb + ch * bps, bps);
            if (v == mark[match]) {
                if (++match == mlen) {
                    found_at = rpos + f - (mlen - 1);
                    if (mark_at >= 0) {
                        const long d = found_at - mark_at;
                        sum += d; results++; if (d < mn) mn = d; if (d > mx) mx = d;
                        if (verbose) printf("  t %.2f s: %ld frames\n", (double)mark_at / rate, d);
                        mark_at = -1;
                    }
                    match = 0;
                }
            } else match = v == mark[0];
        }
        rpos += n;
        memset(buf, 0, period * fb);                        // playback: silence, a marker every 0.25 s
        if (mark_at < 0 && (wpos / period) % (rate / period / 4) == 0) {
            mark_at = wpos;
            for (long f = 0; f < mlen; f++) put(buf + f * fb + ch * bps, bps, mark[f]);
        }
        snd_pcm_sframes_t w = snd_pcm_writei(pl, buf, period);
        if (w < 0) { fprintf(stderr, "xrun (playback)\n"); return 2; }
        wpos += period;
    }
    if (!results) { printf("marker never came back (is the loop patched? channel %d)\n", ch + 1); return 1; }
    printf("RTL %s %u Hz, period %lu x %u: %.3f ms (%ld frames)  [min %ld max %ld over %d markers]  xruns %d\n",
           dev, rate, period, periods, 1000.0 * sum / results / rate, sum / results, mn, mx, results, xruns);
    return 0;
}
