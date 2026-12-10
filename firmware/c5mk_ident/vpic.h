// Rebuild a still picture of an analog FPV signal from short I/Q captures.
// Added to FPVGate C5MK by the Drone Scan Tool project; same licence as C5MK (CC BY-NC-SA 4.0).
// Plain C, no hardware: tested on a PC by ../tests/c5mk_picture_test.c.
//
// A capture is 8192 samples at 80 MS/s = 102 us, about 1.6 video lines. Each one
// is FM-demodulated, its sync pulses are located, and its line is painted where
// it belongs:
//  - horizontally, from the sync pulse inside the capture;
//  - vertically, from the capture's time: the line period is fitted over all
//    the sync pulses seen, and the vertical sync (long pulses) gives the top.
// A few thousand captures taken at random moments fill the whole picture.
#ifndef VPIC_INCLUDED
#define VPIC_INCLUDED

#include <math.h>
#include <stdint.h>
#include <string.h>

#define VPIC_W 240
#define VPIC_H 180
#define VPIC_CAP 8192             // I/Q words per capture
#define VPIC_N (VPIC_CAP / 4)     // video samples per capture, 20 MS/s
#define VPIC_FIELD_CAP 5600       // words of an aimed capture: 70 us, one line
#define VPIC_LAG 11               // words between the samples the snapshot compares: 137.5 ns
#define VPIC_US 0.05              // one video sample

// Video samples are frequencies: 65536 = 20 MHz. The sync tip is the highest.
#define VPIC_MHZ 3277
#define VPIC_MIN_AMP (VPIC_MHZ / 2)         // sync tip above blanking level
#define VPIC_MAX_AMP (VPIC_MHZ * 5 / 2)
#define VPIC_HS_MIN 76            // a line sync pulse is 4.7 us
#define VPIC_HS_MAX 116
#define VPIC_BROAD_MIN 300        // a vertical sync pulse is 27 us
#define VPIC_VS_KEEP 32

typedef struct {
    uint8_t img[VPIC_H][VPIC_W];
    uint8_t hits[VPIC_H];         // lines painted into each row
    int32_t lastAt;               // word where vpic_fast_line found the last sync pulse

    // levels
    int32_t tip, amp;             // running averages, 0 until the first sync

    // line grid: time of line n = t0 + n * period
    int locked, pal, pairs;
    double pairSum, period, nominal, t0;
    double s1, sx, sxx, sy, sxy;  // least squares of (n, t - n * nominal)
    double nFirst, nLast;
    int fitted, missed;

    // vertical sync positions, in lines modulo one field
    double vs[VPIC_VS_KEEP];
    int vsCount, vsReady;
    double vsPos;

    uint32_t captures, syncs, painted;
    uint16_t atanTab[257];        // kept here: no static memory to spare on the C5

    // snapshot (vpic_fast_prepare)
    uint8_t phase[4096];          // phase of a raw word from the top 6 bits of I and Q, 256 = a turn
    int32_t step;                 // phase advance over VPIC_LAG words in the middle of the video range
    int32_t fastAmp;              // sync height, in the units of vpic_fast_freq
    int32_t fastBlank;            // blanking level averaged over the lines, times 16
} vpic_t;

static inline void vpic_init(vpic_t* p) {
    memset(p, 0, sizeof *p);
    for (int i = 0; i <= 256; ++i)
        p->atanTab[i] = (uint16_t)(atanf((float)i / 256.0f) * (65536.0f / 6.2831853f) + 0.5f);
}

static inline uint16_t vpic_atan2(const uint16_t* tab, int32_t y, int32_t x) {
    const uint32_t ax = (uint32_t)(x < 0 ? -x : x), ay = (uint32_t)(y < 0 ? -y : y);
    if (!ax && !ay) return 0;
    uint32_t a = ax >= ay ? tab[(ay << 8) / ax] : 16384u - tab[(ax << 8) / ay];
    if (x < 0) a = 32768u - a;
    if (y < 0) a = 65536u - a;
    return (uint16_t)a;
}

// words: VPIC_CAP raw samples. video: VPIC_N values, smoothed over 0.3 us
// (which also removes most of the colour carrier). tmp: VPIC_N, scratch.
static inline void vpic_demod(const vpic_t* p, const volatile uint32_t* words, int16_t* video, int16_t* tmp) {
    int32_t sumI = 0, sumQ = 0;
    for (int i = 0; i < VPIC_CAP; ++i) {
        const uint32_t w = words[i];
        sumI += (int32_t)(w << 22) >> 22;
        sumQ += (int32_t)(w << 12) >> 22;
    }
    const int32_t dcI = sumI / (VPIC_CAP / 4), dcQ = sumQ / (VPIC_CAP / 4);   // for 4 samples
    uint16_t prev = 0;
    for (int k = 0; k < VPIC_N; ++k) {
        int32_t re = -dcI, im = -dcQ;
        for (int j = 0; j < 4; ++j) {
            const uint32_t w = words[4 * k + j];
            re += (int32_t)(w << 22) >> 22;
            im += (int32_t)(w << 12) >> 22;
        }
        const uint16_t ph = vpic_atan2(p->atanTab, im, re);
        tmp[k] = (int16_t)(uint16_t)(ph - prev);
        prev = ph;
    }
    tmp[0] = tmp[1];
    int32_t sum = 0;
    for (int i = -2; i <= 3; ++i) sum += tmp[i < 0 ? 0 : i];
    for (int i = 0; i < VPIC_N; ++i) {
        video[i] = (int16_t)(sum / 6);
        const int in = i + 4 < VPIC_N ? i + 4 : VPIC_N - 1;
        const int out = i - 2 > 0 ? i - 2 : 0;
        sum += tmp[in] - tmp[out];
    }
}

static inline int32_t vpic_mean(const int16_t* v, int from, int to) {
    int32_t s = 0;
    for (int i = from; i < to; ++i) s += v[i];
    return s / (to - from);
}

static inline double vpic_field(const vpic_t* p) { return p->pal ? 312.5 : 262.5; }

// a - b on a circle of one field.
static inline double vpic_wrap(double a, double b, double field) {
    double d = fmod(a - b, field);
    if (d > field / 2) d -= field;
    if (d < -field / 2) d += field;
    return d;
}

static inline void vpic_unlock(vpic_t* p) {
    p->locked = p->pairs = p->fitted = p->missed = p->vsCount = p->vsReady = 0;
    p->pairSum = 0;
    p->tip = p->amp = 0;
}

static inline void vpic_lock(vpic_t* p, double t) {
    p->pal = p->pairSum / p->pairs > 63.78;
    p->nominal = p->period = p->pal ? 64.0 : 63.5556;
    p->t0 = t;
    p->s1 = p->sx = p->sxx = p->sy = p->sxy = 0;
    p->nFirst = p->nLast = 0;
    p->locked = 1;
}

// A line sync at time t. Returns 1 and the line number if it fits the grid.
static inline int vpic_track(vpic_t* p, double t, double* line) {
    const double n = floor((t - p->t0) / p->period + 0.5);
    const double err = t - (p->t0 + n * p->period);
    if (err > 3.0 || err < -3.0) {
        if (++p->missed > 40) vpic_unlock(p);
        return 0;
    }
    p->missed = 0;
    const double y = t - n * p->nominal;
    p->s1 += 1;
    p->sx += n;
    p->sxx += n * n;
    p->sy += y;
    p->sxy += n * y;
    if (n < p->nFirst) p->nFirst = n;
    if (n > p->nLast) p->nLast = n;
    const double det = p->s1 * p->sxx - p->sx * p->sx;
    if (p->s1 >= 16 && p->nLast - p->nFirst > 300 && det > 0) {
        const double b = (p->s1 * p->sxy - p->sx * p->sy) / det;
        if (b < 0.03 && b > -0.03) {   // a crystal is within a few hundred ppm
            p->period = p->nominal + b;
            p->t0 = (p->sy - b * p->sx) / p->s1;
            p->fitted = 1;
        }
    } else {
        p->t0 += 0.25 * err;
    }
    *line = n;
    return err < 1.5 && err > -1.5;
}

// A vertical sync pulse started at time t. The first of the group marks the field.
static inline void vpic_vsync(vpic_t* p, double t) {
    const double field = vpic_field(p);
    double pos = fmod((t - p->t0) / p->period, field);
    if (pos < 0) pos += field;
    p->vs[p->vsCount % VPIC_VS_KEEP] = pos;
    ++p->vsCount;
    const int n = p->vsCount < VPIC_VS_KEEP ? p->vsCount : VPIC_VS_KEEP;
    int best = 0, bestN = 0;
    for (int i = 0; i < n; ++i) {
        int close = 0;
        for (int j = 0; j < n; ++j) close += fabs(vpic_wrap(p->vs[j], p->vs[i], field)) < 3.5;
        if (close > bestN) bestN = close, best = i;
    }
    double first = 0;
    for (int j = 0; j < n; ++j) {
        const double d = vpic_wrap(p->vs[j], p->vs[best], field);
        if (fabs(d) < 3.5 && d < first) first = d;
    }
    p->vsPos = p->vs[best] + first;
    p->vsReady = bestN >= 4;
}

// The picture row that video line number `line` belongs to, or -1 (not visible).
static inline int vpic_row_at(const vpic_t* p, double rel) {
    const int first = p->pal ? 22 : 18, active = p->pal ? 288 : 240;
    const double y = rel - first + 0.25;   // rel: lines after the vertical sync, within one field
    if (y < 0 || y >= active) return -1;
    const int row = (int)(y * VPIC_H / active);
    return row < VPIC_H ? row : -1;
}

static inline double vpic_rel(const vpic_t* p, double line) {
    const double field = vpic_field(p);
    double rel = fmod(line - p->vsPos, field);
    return rel < 0 ? rel + field : rel;
}

// Paint video line number `line`, whose sync pulse starts at sample `start`
// (may be negative: only the picture part has to be inside the capture).
static inline void vpic_paint(vpic_t* p, const int16_t* v, int start, double line, int32_t blank) {
    const int from = p->pal ? 210 : 188;       // picture starts 10.5 / 9.4 us after the sync
    const int width = p->pal ? 1040 : 1052;    // and lasts 52 / 52.6 us
    if (start + from < 3 || start + from + width >= VPIC_N - 4) return;
    const int row = vpic_row_at(p, vpic_rel(p, line));
    if (row < 0) return;
    const int32_t span = p->amp * 5 / 2;       // white is 2.5 sync heights below blanking
    const int old = p->hits[row] < 3 ? p->hits[row] : 3;
    for (int x = 0; x < VPIC_W; ++x) {
        const int i = start + from + (x * width + width / 2) / VPIC_W;
        int32_t g = (blank - v[i]) * 255 / span;
        g = g < 0 ? 0 : g > 255 ? 255 : g;
        p->img[row][x] = (uint8_t)((p->img[row][x] * old + g) / (old + 1));
    }
    if (p->hits[row] < 255) ++p->hits[row];
    ++p->painted;
}

// video: from vpic_demod. t: time of the capture's first sample, in us.
static inline void vpic_feed(vpic_t* p, const int16_t* v, double t) {
    ++p->captures;
    int32_t thr;
    if (p->amp) {
        thr = p->tip - p->amp / 2;
    } else {
        int32_t hi = -32768;
        for (int i = 4; i < VPIC_N - 4; ++i)
            if (v[i] > hi) hi = v[i];
        thr = hi - VPIC_MHZ * 6 / 10;
    }
    int prevStart = -10000;
    int i = 4;
    while (i < VPIC_N - 4) {
        if (v[i] <= thr) {
            ++i;
            continue;
        }
        const int start = i;
        while (i < VPIC_N - 4 && v[i] > thr - VPIC_MHZ / 8) ++i;
        const int len = i - start;
        if (start <= 4) continue;   // already high at the start: its edge was missed
        const double when = t + start * VPIC_US;
        if (len >= VPIC_BROAD_MIN) {
            if (p->locked && p->fitted) vpic_vsync(p, when);
            continue;
        }
        if (len < VPIC_HS_MIN || len > VPIC_HS_MAX || start + 190 >= VPIC_N) continue;
        const int32_t tip = vpic_mean(v, start + 20, start + len - 20);
        const int32_t blank = vpic_mean(v, start + 164, start + 184);
        const int32_t amp = tip - blank;
        if (amp < VPIC_MIN_AMP || amp > VPIC_MAX_AMP) continue;
        if (p->amp && (amp < p->amp * 6 / 10 || amp > p->amp * 16 / 10)) continue;
        ++p->syncs;
        if (!p->locked) {
            const double gap = (start - prevStart) * VPIC_US;
            prevStart = start;
            if (gap > 62.8 && gap < 64.8) {
                p->pairSum += gap;
                if (++p->pairs >= 8) {
                    p->tip = tip;
                    p->amp = amp;
                    vpic_lock(p, when);
                }
            }
            continue;
        }
        double line = 0;
        if (!vpic_track(p, when, &line)) continue;
        p->tip += (tip - p->tip) / 8;
        p->amp += (amp - p->amp) / 8;
        if (!p->vsReady) continue;
        const int lineLen = (int)(p->period / VPIC_US + 0.5);
        vpic_paint(p, v, start, line, blank);
        vpic_paint(p, v, start - lineLen, line - 1, blank);   // the line before it
    }
}

static inline int vpic_rows(const vpic_t* p, int minHits) {
    int n = 0;
    for (int y = 0; y < VPIC_H; ++y) n += p->hits[y] >= minHits;
    return n;
}

// ---- The snapshot -------------------------------------------------------
// Random captures need seconds to fill a picture, and anything that moves gets
// smeared. So once the timing is known, the picture is taken again from ONE
// video field (1/60 or 1/50 s): a capture is aimed at a line, painted, then the
// next one is aimed at the first line still to come. To keep up, the painting
// is coarse (a table lookup per sample, 3 samples per pixel): it manages about
// every other line, and the lines between are interpolated.
// The long exposure does the same over many fields and averages them, which
// fills every line and brings out what doesn't move, like the on-screen text.

// Is the timing good enough to aim at a line?
static inline int vpic_ready(const vpic_t* p) {
    return p->locked && p->fitted && p->vsReady && p->nLast - p->nFirst > 1500;
}

// Forget the picture, keep the timing.
static inline void vpic_clear_picture(vpic_t* p) {
    memset(p->hits, 0, sizeof p->hits);
    p->painted = 0;
}

// Number of the top line of the first field starting after time `now`.
static inline double vpic_next_top(const vpic_t* p, double now) {
    const double n = ceil((now - p->t0) / p->period);
    double ahead = (p->pal ? 22 : 18) - 0.25 - vpic_rel(p, n);
    if (ahead < 0) ahead += vpic_field(p);
    return n + ceil(ahead);
}

// Builds the lookup table, from any capture taken at the gain in use (it gives
// the receiver's offset), and the levels measured while finding the timing.
static inline void vpic_fast_prepare(vpic_t* p, const volatile uint32_t* words, int n) {
    int32_t sumI = 0, sumQ = 0;
    for (int i = 0; i < n; ++i) {
        const uint32_t w = words[i];
        sumI += (int32_t)(w << 22) >> 22;
        sumQ += (int32_t)(w << 12) >> 22;
    }
    const int32_t dcI = sumI / n, dcQ = sumQ / n;
    for (int idx = 0; idx < 4096; ++idx) {
        const int i = (((idx & 63) ^ 32) - 32) * 16 + 8 - dcI;
        const int q = ((((idx >> 6) & 63) ^ 32) - 32) * 16 + 8 - dcQ;
        p->phase[idx] = (uint8_t)((vpic_atan2(p->atanTab, q * 16, i * 16) + 128) >> 8);
    }
    // Video units (65536 = 20 MHz) to phase over 137.5 ns (256 = a turn): x 2.75 x 256 / 65536.
    p->fastAmp = (p->amp * 1408) >> 16;
    p->fastBlank = 0;
    // A phase step is only read within half a turn of `step`. It sits one sync height below
    // blanking, so that on-screen text, whiter than white, doesn't wrap round to black.
    p->step = (((p->tip - p->amp) * 704 + 32768) >> 16) - p->fastAmp / 2;
}

static inline int vpic_phase(const vpic_t* p, uint32_t w) {
    return p->phase[((w >> 4) & 0x3F) | ((w >> 8) & 0xFC0)];
}

// Frequency around word `at`, relative to the blanking level (about 70 per MHz):
// two phase steps of 137.5 ns, together the period of the colour carrier, which
// therefore cancels out.
static inline int vpic_fast_freq(const vpic_t* p, const uint32_t* w, int at) {
    const int a = vpic_phase(p, w[at - VPIC_LAG]), b = vpic_phase(p, w[at]), c = vpic_phase(p, w[at + VPIC_LAG]);
    return (int8_t)(b - a - p->step) + (int8_t)(c - b - p->step) - 2 * (p->fastAmp / 2);
}

// words: a capture of VPIC_FIELD_CAP words in which the sync pulse of visible
// line y (0 = top) should start around word `expected`. Paints the line if the
// pulse is there. Returns 1 if painted. Integers only: it has to be quick.
static inline int vpic_fast_line(vpic_t* p, const volatile uint32_t* words, int expected, int y) {
    const uint32_t* w = (const uint32_t*)words;      // the capture is over: nothing changes it now
    const int from = p->pal ? 840 : 752;             // picture starts 10.5 / 9.4 us after the sync
    const int width = p->pal ? 4160 : 4208;          // and lasts 52 / 52.6 us
    const int thr = p->fastAmp / 2;
    int lo = expected - 320, hi = expected + 320;    // 4 us either side
    if (lo < 32) lo = 32;
    if (hi > VPIC_FIELD_CAP - from - width - 32) hi = VPIC_FIELD_CAP - from - width - 32;
    if (lo >= hi || vpic_fast_freq(p, w, lo) > thr) return 0;
    int at = lo + 16;
    while (at <= hi && vpic_fast_freq(p, w, at) <= thr) at += 16;
    if (at > hi) return 0;
    at -= 14;
    while (vpic_fast_freq(p, w, at) <= thr) at += 2;
    if (vpic_fast_freq(p, w, at + 120) <= thr || vpic_fast_freq(p, w, at + 240) <= thr) return 0;   // 4.7 us long
    int porch = 0;                                   // 8 looks at the back porch, 8.2 to 9.3 us
    for (int i = 0; i < 8; ++i) porch += vpic_fast_freq(p, w, at + 656 + 12 * i);
    if (porch > 8 * thr || porch < -8 * thr) return 0;
    // One line's measurement is noisy and would show as stripes: average over the lines.
    p->fastBlank = p->painted ? p->fastBlank + (2 * porch - p->fastBlank) / 4 : 2 * porch;
    const int blank = (p->fastBlank + 8) >> 4;

    const int active = p->pal ? 288 : 240;
    const int row = y * VPIC_H / active;
    // The row is the average of the lines painted into it (of the last 16 or so).
    const int old = p->hits[row] < 15 ? p->hits[row] : 15;
    const int32_t weight = 65536 / (old + 1);
    const int32_t scale = (255 << 9) / (p->fastAmp * 5);    // white is 2.5 sync heights below blanking
    const int32_t dx = (width << 8) / VPIC_W;
    int32_t pos = ((at + from) << 8) + dx / 2;
    for (int x = 0; x < VPIC_W; ++x, pos += dx) {
        int32_t g = ((blank - vpic_fast_freq(p, w, pos >> 8)) * scale) >> 8;
        g = g < 0 ? 0 : g > 255 ? 255 : g;
        // Rounded up or down at random, or small differences would never get into the average.
        const int32_t dither = (uint16_t)((uint32_t)p->painted * 40503u + (uint32_t)x * 25031u);
        p->img[row][x] = (uint8_t)(p->img[row][x] + (((g - p->img[row][x]) * weight + dither) >> 16));
    }
    if (p->hits[row] < 255) ++p->hits[row];
    p->lastAt = at;
    ++p->painted;
    return 1;
}

// Softens the grain along each line.
static inline void vpic_smooth(vpic_t* p) {
    for (int y = 0; y < VPIC_H; ++y) {
        int left = p->img[y][0];
        for (int x = 0; x < VPIC_W; ++x) {
            const int here = p->img[y][x];
            const int right = x + 1 < VPIC_W ? p->img[y][x + 1] : here;
            p->img[y][x] = (uint8_t)((left + 2 * here + right + 2) >> 2);
            left = here;
        }
    }
}

// Fill the rows never seen, from the nearest ones that were (blended).
static inline void vpic_finish(vpic_t* p) {
    int above = -1;
    for (int y = 0; y < VPIC_H; ++y) {
        if (p->hits[y]) {
            above = y;
            continue;
        }
        int below = y + 1;
        while (below < VPIC_H && !p->hits[below]) ++below;
        const int a = above >= 0 ? above : below, b = below < VPIC_H ? below : above;
        if (a < 0 || a >= VPIC_H) continue;      // nothing at all
        const int span = b - a, at = span ? y - a : 0;
        for (int x = 0; x < VPIC_W; ++x)
            p->img[y][x] = (uint8_t)(span ? (p->img[a][x] * (span - at) + p->img[b][x] * at) / span : p->img[a][x]);
    }
}

#endif
