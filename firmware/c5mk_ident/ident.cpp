// Signal-type identification on one frequency: analog / HDZero / DJI.
// Added to FPVGate C5MK by the Drone Scan Tool project; same licence as C5MK (CC BY-NC-SA 4.0).
//
// One "shot" is 1600 short I/Q dumps, one every 50 us (80 ms). Each gives the
// power in the ~10 MHz around the frequency: that envelope shows the on/off
// rhythm (DJI repeats every 2.46 ms). The spread of the power within the dumps
// tells a constant-amplitude FM carrier (analog) from a noise-like OFDM one
// (HDZero). The rules are in sigid_rhythm.h.
#include "ident.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include <algorithm>

#include "dump.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "link.h"
#include "meter.h"
#include "radio.h"
#include "sigid_rhythm.h"

namespace ident {
namespace {

constexpr int kOffsetMhz = 10;      // the frequency sits this far above the LO
constexpr int kSamples = 128;       // one dump: 1.6 us at 80 MS/s
constexpr int kBlocks = kSamples / mp::kBlock;
constexpr int kPoints = 1600;
constexpr int kStepUs = 50;         // a DJI frame (2500 us) is exactly 50 steps: short bursts line up
constexpr int kShots = 5;
constexpr int kMinVotes = 3;
constexpr int kAgcDumps = 100;      // 5 ms: two DJI frames
constexpr int kStartGain = 40;
constexpr float kLevelOffsetDb = -36.0f;   // maps (power in dB - gain) to a rough dBm: noise alone reads about -95

// Hann window x exp(+j 2 pi k / 8), Q6: brings the frequency to 0 Hz (see meter.cpp).
const int kRe[mp::kBlock] = {2, 14, 0, -44, -62, -31, 0, 2};
const int kIm[mp::kBlock] = {0, 14, 44, 44, 0, -31, -20, -2};

struct Dump {
    uint32_t power = 0;   // mean block power
    int clipped = 0;      // samples at a rail
    int peak = 0;         // largest |I| or |Q|
};

struct Spread {
    uint64_t sum = 0, sumSq = 0;
    uint32_t n = 0;
};

__attribute__((optimize("O3"))) bool grab(Dump* d, Spread* spread) {
    int64_t tMid;
    bool fellBack;
    if (!dump::capture(kSamples, dump::Mode::Direct, &tMid, &fellBack)) return false;
    const uint32_t* w = (const uint32_t*)dump::words();
    int32_t dcI = 0, dcQ = 0;
    for (int i = 0; i < kSamples; ++i) {
        dcI += mp::wordI(w[i]);
        dcQ += mp::wordQ(w[i]);
    }
    dcI /= kSamples;
    dcQ /= kSamples;
    uint64_t total = 0;
    *d = Dump();
    for (int b = 0; b < kBlocks; ++b) {
        int32_t re = 0, im = 0;
        for (int k = 0; k < mp::kBlock; ++k) {
            const uint32_t word = w[b * mp::kBlock + k];
            const int i = mp::wordI(word), q = mp::wordQ(word);
            const int top = std::max(abs(i), abs(q));
            if (top > d->peak) d->peak = top;
            d->clipped += top >= 511;
            re += (i - dcI) * kRe[k] - (q - dcQ) * kIm[k];
            im += (i - dcI) * kIm[k] + (q - dcQ) * kRe[k];
        }
        re >>= 6;
        im >>= 6;
        const uint32_t p = (uint32_t)(re * re) + (uint32_t)(im * im);
        total += p;
        if (spread) {
            const uint64_t s = p >> 3;   // keeps the sum of squares inside 64 bits
            spread->sum += s;
            spread->sumSq += s * s;
            ++spread->n;
        }
    }
    d->power = (uint32_t)(total / kBlocks);
    return true;
}

// The highest gain that doesn't clip.
int autoGain() {
    const int top = radio::gainMax();
    int gain = std::min(kStartGain, top);
    for (int pass = 0; pass < 6; ++pass) {
        radio::forceGain(gain);
        esp_rom_delay_us(50);
        int clipped = 0, peak = 0;
        const int64_t t0 = esp_timer_get_time();
        for (int i = 0; i < kAgcDumps; ++i) {
            while (esp_timer_get_time() - t0 < (int64_t)i * kStepUs) {}
            Dump d;
            if (!grab(&d, nullptr)) continue;
            clipped += d.clipped;
            if (d.peak > peak) peak = d.peak;
        }
        if (clipped > kAgcDumps * kSamples / 200 && gain > 0) gain = std::max(0, gain - 12);
        else if (peak < 150 && gain < top) gain = std::min(top, gain + 10);
        else break;
    }
    radio::forceGain(gain);
    esp_rom_delay_us(50);
    return gain;
}

}  // namespace

bool run(int mhz, Result* out, bool verbose) {
    uint32_t* raw = (uint32_t*)malloc(sizeof(uint32_t) * kPoints);
    uint32_t* sorted = (uint32_t*)malloc(sizeof(uint32_t) * kPoints);
    uint8_t* env = (uint8_t*)malloc(kPoints);
    if (!raw || !sorted || !env) {
        free(raw);
        free(sorted);
        free(env);
        return false;
    }
    radio::hop(mhz - kOffsetMhz);
    const int gain = autoGain();

    int count[7] = {0};
    int shots = 0;
    int bestLevel = -127;
    for (int s = 0; s < kShots; ++s) {
        Spread spread;
        uint64_t clipped = 0;
        int failed = 0;
        const int64_t t0 = esp_timer_get_time();
        for (int i = 0; i < kPoints; ++i) {
            while (esp_timer_get_time() - t0 < (int64_t)i * kStepUs) {}
            Dump d;
            if (!grab(&d, &spread)) ++failed;
            raw[i] = d.power;
            clipped += d.clipped;
        }
        const int64_t elapsed = esp_timer_get_time() - t0;
        if (failed > kPoints / 10 || !spread.n) continue;

        std::copy(raw, raw + kPoints, sorted);
        std::sort(sorted, sorted + kPoints);
        const uint32_t high = sorted[kPoints * 98 / 100];
        for (int i = 0; i < kPoints; ++i)
            env[i] = high ? (uint8_t)std::min<uint64_t>(255, (uint64_t)raw[i] * 200 / high) : 0;
        const rhythm_t r = rhythm_measure(env, kPoints, (unsigned)(elapsed * 1000 / kPoints));

        const double mean = (double)spread.sum / spread.n;
        const double var = (double)spread.sumSq / spread.n - mean * mean;
        const unsigned cv = mean > 0 ? (unsigned)(100.0 * sqrt(var > 0 ? var : 0) / mean + 0.5) : 0;
        const unsigned clipPct = (unsigned)(clipped * 100 / ((uint64_t)kPoints * kSamples));
        // 16 x amplitude^2 per block (Hann gain); the 95th percentile so that bursts count.
        const float db = 10.0f * log10f(sorted[kPoints * 95 / 100] / 16.0f + 0.01f);
        const int level = (int)lroundf(db - (float)gain + kLevelOffsetDb);
        const sig_kind_t k = sig_classify(&r, level, 0, cv, clipPct);

        ++count[k];
        ++shots;
        if (level > bestLevel) bestLevel = level;
        if (verbose)
            hostlink::say("SHOT kind=%s level_dbm=%d db=%.1f gain=%d duty=%u period_us=%u corr=%u corr10=%u smooth10=%u cv=%u clip=%u lo=%u hi=%u failed=%d us=%d\n",
                          sig_name(k), level, db, gain, r.duty_pct, r.period_us, r.corr_pct, r.corr10_pct, r.smooth10_pct, cv, clipPct, r.lo,
                          r.hi, failed, (int)elapsed);
        if (verbose && r.bursty) {   // time from one burst to the next, to see the rhythm
            char gaps[400];
            int n = 0, last = -1, listed = 0;
            const unsigned thr = (r.lo + r.hi) / 2u;
            for (int i = 1; i < kPoints && listed < 40; ++i)
                if (env[i] > thr && env[i - 1] <= thr) {
                    if (last >= 0) {
                        n += snprintf(gaps + n, sizeof gaps - n, " %d", (i - last) * kStepUs);
                        ++listed;
                    }
                    last = i;
                }
            hostlink::say("GAPS%s\n", listed ? gaps : " -");
        }
        if (verbose)   // the raw envelope, 64 points a line (hex), to tune the rules on a PC
            for (int i = 0; i < kPoints; i += 64) {
                char hex[129];
                for (int j = 0; j < 64; ++j) snprintf(hex + 2 * j, 3, "%02x", i + j < kPoints ? env[i + j] : 0);
                hostlink::say("ENV %s\n", hex);
                vTaskDelay(1);
            }
        vTaskDelay(1);
    }
    free(raw);
    free(sorted);
    free(env);
    if (!shots) return false;

    // Without a video demodulator, "constant amplitude" is the analog signature.
    const int analog = count[SIG_ANALOG] + count[SIG_ANALOG_WEAK];
    const struct { const char* name; int n; } votes[] = {
        {"ANALOG", analog},
        {"HDZERO", count[SIG_HDZERO]},
        {"DJI", count[SIG_DJI]},
        {"TOO_STRONG", count[SIG_TOO_STRONG]},
    };
    out->kind = nullptr;
    for (const auto& v : votes)
        if (v.n >= kMinVotes) {
            out->kind = v.name;
            out->votes = v.n;
        }
    if (!out->kind) {
        const bool none = count[SIG_NONE] >= kMinVotes;
        out->kind = none ? "NONE" : "OTHER";
        out->votes = none ? count[SIG_NONE] : count[SIG_OTHER];
    }
    out->shots = shots;
    out->levelDbm = bestLevel;
    out->gain = gain;
    return true;
}

}  // namespace ident
