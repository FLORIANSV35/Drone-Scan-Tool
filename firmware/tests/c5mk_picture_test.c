// Host test of the picture rebuild (c5mk_ident/vpic.h) on a simulated analog
// transmitter, NTSC and PAL: the snapshot and the long exposure.
//   cc -O2 -Wall -I firmware/c5mk_ident firmware/tests/c5mk_picture_test.c -lm -o /tmp/pictest && /tmp/pictest
// With an argument, also writes the two pictures as <argument>_ntsc.pgm / _pal.pgm.
#include <stdio.h>
#include <stdlib.h>

#include "vpic.h"

#define PI 3.14159265358979323846

static double rnd(void) { return rand() / (RAND_MAX + 1.0); }

// The test card, in IRE (0 black, 100 white). x, y from 0 to 1.
static double card(double x, double y) {
    if (x > 0.6 && x < 0.85 && y > 0.15 && y < 0.45) return 5;      // dark square
    if (x > 0.1 && x < 0.3 && y > 0.6 && y < 0.85) return 95;       // bright square
    if (x > 0.45 && x < 0.55 && y > 0.75 && y < 0.9) return 130;    // whiter than white, like on-screen text
    if (fabs(x - y) < 0.03) return 90;                              // diagonal
    return 20 + 50 * x;                                             // gradient
}

// Level of the composite signal (IRE, sync tip at -40) at `pos` lines.
static double composite(double pos, int pal, double lineUs) {
    const double field = pal ? 312.5 : 262.5;
    const double vsLen = pal ? 2.5 : 3.0;
    const double f = fmod(pos, field);
    if (f < vsLen) {                                   // broad pulses, one per half line
        return fmod(f, 0.5) * lineUs < 27.1 ? -40 : 0;
    }
    if (f < 2 * vsLen || f > field - vsLen) {          // equalizing pulses
        return fmod(f, 0.5) * lineUs < 2.3 ? -40 : 0;
    }
    const double u = (pos - floor(pos)) * lineUs;      // us into the line
    if (u < 4.7) return -40;
    if (u > 5.3 && u < 7.8) return 20 * sin(2 * PI * (pal ? 4.433619 : 3.579545) * u);
    const double start = pal ? 10.5 : 9.4, width = pal ? 52.0 : 52.6;
    if (u < start || u >= start + width) return 0;
    // The line's place in its field: the picture starts `first` lines after the vertical sync.
    const double lineStart = fmod(floor(pos), field);
    const double y = (lineStart - (pal ? 22 : 18)) / (pal ? 288.0 : 240.0);
    if (y < 0 || y >= 1) return 0;
    return card((u - start) / width, y);
}

static void capture(uint32_t* w, double tUs, int pal, double lineUs, double noise) {
    double phase = rnd() * 2 * PI;
    for (int i = 0; i < VPIC_CAP; ++i) {
        const double ire = composite((tUs + i / 80.0) / lineUs, pal, lineUs);
        const double mhz = 5.0 + 0.75 - ire * 0.03125;   // carrier 5 MHz off, sync upward
        phase += 2 * PI * mhz / 80.0;
        const double g1 = sqrt(-2 * log(rnd() + 1e-12)), a = 2 * PI * rnd();
        const int I = (int)lround(270 * cos(phase) + noise * g1 * cos(a) + 3);
        const int Q = (int)lround(270 * sin(phase) + noise * g1 * sin(a) - 2);
        w[i] = ((uint32_t)I & 0x3FF) | (((uint32_t)Q & 0x3FF) << 10);
    }
}

static int run(int pal, double noise, int fields, const char* out) {
    static vpic_t p;
    static uint32_t words[VPIC_CAP];
    static int16_t video[VPIC_N], tmp[VPIC_N];
    vpic_init(&p);
    const double lineUs = (pal ? 64.0 : 63.5556) * (1 + 40e-6);   // transmitter crystal 40 ppm off
    double t = 12345.0;
    int n = 0;
    // 1. random captures until the timing is known
    for (; n < 3000 && !vpic_ready(&p); ++n) {
        const double stamp = floor(t + rnd());     // the C5 stamps to the microsecond, with jitter
        capture(words, t, pal, lineUs, noise);
        vpic_demod(&p, words, video, tmp);
        vpic_feed(&p, video, stamp);
        t += 1000 + rnd() * 200;
    }
    const double lockMs = (t - 12345.0) / 1000;
    // 2. the picture: one field for a snapshot, many averaged for a long exposure
    capture(words, t, pal, lineUs, noise);
    vpic_fast_prepare(&p, words, VPIC_CAP);
    vpic_clear_picture(&p);
    double busyUntil = 0, first = 0, last = 0;
    int shots = 0, lines = 0;
    for (int field = 0; vpic_ready(&p) && field < fields; ++field) {
        const double top = vpic_next_top(&p, t + 200);
        const double topAt = p.t0 + top * p.period;
        int drift = 0, found = 0;
        for (int y = field % 3; y < (pal ? 288 : 240); ++y) {
            const double sync = topAt + y * p.period;
            const double start = sync - 4 + rnd() * 3 - 1.5;    // the aim is a bit off
            if (busyUntil > start) continue;
            capture(words, start, pal, lineUs, noise);
            const double stamp = floor(start + rnd());
            const int expected = (int)((sync - stamp) * 80);
            if (!shots++) first = start;
            busyUntil = start + 70 + 50;                        // capture, then about 50 us to paint the line
            last = busyUntil;
            if (!vpic_fast_line(&p, words, expected, y)) continue;
            drift += p.lastAt - expected;
            ++found;
        }
        lines += found;
        if (found > 10) p.t0 += (double)drift / found / 80 / 2;
        t = busyUntil;
    }
    const double snapMs = (last - first) / 1000;
    const int rows = vpic_rows(&p, 1);
    vpic_finish(&p);
    if (fields == 1) vpic_smooth(&p);
    double err = 0;
    int count = 0;
    for (int y = 2; y < VPIC_H - 2; ++y)
        for (int x = 4; x < VPIC_W - 4; ++x) {
            const double want = fmin(255, card((x + 0.5) / VPIC_W, (y + 0.5) / VPIC_H) * 2.55);
            err += fabs(p.img[y][x] - want);
            ++count;
        }
    err /= count;
    int osd = 255;   // darkest pixel inside the whiter-than-white patch
    for (int y = VPIC_H * 79 / 100; y < VPIC_H * 86 / 100; ++y)
        for (int x = VPIC_W * 47 / 100; x < VPIC_W * 53 / 100; ++x)
            if (p.img[y][x] < osd) osd = p.img[y][x];
    printf("%s noise %2.0f: timing found after %d captures (%.0f ms), %s; %s, %d lines of %d shots in %.0f ms, %d rows, mean error %.1f / 255, text white %d\n",
           pal ? "PAL " : "NTSC", noise, n, lockMs, p.pal ? "PAL" : "NTSC", fields == 1 ? "snapshot" : "long exposure",
           lines, shots, snapMs, rows, err, osd);
    if (out) {
        char name[512];
        snprintf(name, sizeof name, "%s_%s.pgm", out, pal ? "pal" : "ntsc");
        FILE* f = fopen(name, "wb");
        if (f) {
            fprintf(f, "P5\n%d %d\n255\n", VPIC_W, VPIC_H);
            fwrite(p.img, 1, sizeof p.img, f);
            fclose(f);
        }
    }
    if (!p.locked || p.pal != pal || osd <= 200) return 0;
    if (fields == 1) return rows > 0 && lines >= 100 && err < 16 && snapMs < 21;
    return rows >= VPIC_H - 1 && lines >= 60 * fields && err < 12;
}

int main(int argc, char** argv) {
    srand(7);
    const char* out = argc > 1 ? argv[1] : NULL;
    int ok = run(0, 8, 1, out);
    ok &= run(1, 8, 1, out);
    ok &= run(0, 30, 1, NULL);
    ok &= run(0, 8, 40, NULL);
    ok &= run(1, 8, 40, NULL);
    ok &= run(0, 30, 40, NULL);
    printf(ok ? "OK\n" : "FAIL\n");
    return ok ? 0 : 1;
}
