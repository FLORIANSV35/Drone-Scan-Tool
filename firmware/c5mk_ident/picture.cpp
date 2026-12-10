// Still picture of an analog signal: captures of the video, assembled by vpic.h.
// Added to FPVGate C5MK by the Drone Scan Tool project; same licence as C5MK (CC BY-NC-SA 4.0).
#include "picture.h"

#include <stdio.h>
#include <stdlib.h>

#include <algorithm>

#include "dump.h"
#include "esp_random.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "link.h"
#include "meter.h"
#include "radio.h"

namespace picture {
namespace {

constexpr int kOffsetMhz = 5;           // keeps the carrier away from 0 Hz, where the receiver's offset sits
constexpr int kStartGain = 40;
constexpr int kAgcSamples = 1024;
constexpr int64_t kMaxUs = 3000000;     // to find the video timing
constexpr int64_t kExposureUs = 1000000; // a long exposure lasts this long, finding the timing included
constexpr int kMinFields = 12;           // and averages at least this many fields
constexpr int64_t kNoVideoUs = 1500000; // no line sync found by then: not analog video
constexpr int64_t kBeforeSyncUs = 4;    // an aimed capture starts this long before the line's sync

// The picture needs 53 KB and the heap only has about 39. It goes in the lower
// half of the SRAM bank reserved for the radio (see dump.cpp): the captures are
// written in the upper half only, which the console command "sramtest" checks.
constexpr uintptr_t kWorkAddr = 0x40820000;
constexpr size_t kWorkSize = 0x10000;
constexpr size_t kVideoAt = (sizeof(vpic_t) + 7) & ~size_t(7);
static_assert(kVideoAt + 2 * sizeof(int16_t) * VPIC_N <= kWorkSize, "picture buffers too large");
static_assert(dump::kBankAddr >= kWorkAddr + kWorkSize, "captures would overwrite the picture");

// The highest gain that doesn't clip.
int autoGain() {
    const int top = radio::gainMax();
    int gain = std::min(kStartGain, top);
    for (int pass = 0; pass < 8; ++pass) {
        radio::forceGain(gain);
        esp_rom_delay_us(50);
        int clipped = 0, peak = 0;
        for (int k = 0; k < 20; ++k) {
            int64_t tMid;
            bool fellBack;
            if (!dump::capture(kAgcSamples, dump::Mode::Direct, &tMid, &fellBack)) continue;
            const uint32_t* w = (const uint32_t*)dump::words();
            for (int i = 0; i < kAgcSamples; ++i) {
                const int v = std::max(abs(mp::wordI(w[i])), abs(mp::wordQ(w[i])));
                peak = std::max(peak, v);
                clipped += v >= 511;
            }
            esp_rom_delay_us(500);
        }
        if (clipped > 100 && gain > 0) gain = std::max(0, gain - 10);
        else if (peak < 150 && gain < top) gain = std::min(top, gain + 8);
        else break;
    }
    radio::forceGain(gain);
    esp_rom_delay_us(50);
    return gain;
}

}  // namespace

vpic_t* take(int mhz, bool longExposure, Info* info) {
    *info = Info();
    vpic_t* p = (vpic_t*)kWorkAddr;
    int16_t* video = (int16_t*)(kWorkAddr + kVideoAt);
    int16_t* tmp = video + VPIC_N;
    const int64_t start = esp_timer_get_time();
    radio::hop(mhz - kOffsetMhz);
    info->gain = autoGain();
    vpic_init(p);
    const int64_t t0 = esp_timer_get_time();
    int64_t lastYield = t0;
    // 1. Captures at random moments, until the video timing is known.
    while (!vpic_ready(p)) {
        const int64_t now = esp_timer_get_time();
        if (now - t0 > kMaxUs || (!p->locked && now - t0 > kNoVideoUs)) break;
        int64_t tMid;
        bool fellBack;
        // A fallback capture has a poor time stamp: skip it.
        if (dump::capture(VPIC_CAP, dump::Mode::Direct, &tMid, &fellBack) && !fellBack) {
            vpic_demod(p, dump::words(), video, tmp);
            vpic_feed(p, video, (double)(tMid - VPIC_CAP / 160 - t0));
        }
        esp_rom_delay_us(esp_random() % 150);   // so that captures don't beat against the video
        if (esp_timer_get_time() - lastYield > 100000) {
            vTaskDelay(1);
            lastYield = esp_timer_get_time();
        }
    }
    // 2. The picture, one video field at a time. A snapshot is a single field, so that nothing in it has time to
    // move. A long exposure averages fields until a second has passed: what doesn't move, like the on-screen
    // text, comes out sharp, the rest is smeared.
    // (Without a good enough timing, what the random captures painted is kept.)
    int64_t tMid;
    bool fellBack;
    if (vpic_ready(p) && dump::capture(VPIC_CAP, dump::Mode::Direct, &tMid, &fellBack)) {
        vpic_fast_prepare(p, dump::words(), VPIC_CAP);
        vTaskDelay(1);
        vpic_clear_picture(p);
        const int active = p->pal ? 288 : 240;
        int64_t setup = 3;   // time from calling the capture to its first sample, measured as we go
        const int64_t snapStart = esp_timer_get_time();
        for (int field = 0;
             field == 0 || (longExposure && (field < kMinFields || esp_timer_get_time() - t0 < kExposureUs)); ++field) {
            const double top = vpic_next_top(p, (double)(esp_timer_get_time() - t0 + 200));
            // During the field integers only, in 1/256 us: there is no time for floating point.
            const int64_t topAt = (int64_t)((p->t0 + top * p->period) * 256);
            const int32_t lineQ8 = (int32_t)(p->period * 256 + 0.5);
            int32_t drift = 0;
            int found = 0;
            // About one line in three can be caught: start on a different one each time.
            for (int y = field % 3; y < active; ++y) {
                const int64_t sync = topAt + (int64_t)y * lineQ8;
                const int64_t callAt = t0 + (sync >> 8) - kBeforeSyncUs - setup;
                if (esp_timer_get_time() > callAt + 1) continue;   // still busy with the previous one
                while (esp_timer_get_time() < callAt) {}
                const int64_t called = esp_timer_get_time();
                ++info->shots;
                // No memory fill nor checks around it: a bad capture shows no sync pulse.
                if (!dump::captureQuick(VPIC_FIELD_CAP, &tMid)) continue;
                const int64_t first = tMid - VPIC_FIELD_CAP / 160;
                setup = std::min<int64_t>(20, std::max<int64_t>(0, first - called));
                const int expected = (int)(((sync - ((first - t0) << 8)) * 80) >> 8);
                if (!vpic_fast_line(p, dump::words(), expected, y)) continue;
                drift += p->lastAt - expected;
                ++found;
            }
            info->lines += found;
            // Keep our line timing on the transmitter's.
            if (found > 10) p->t0 += (double)drift / found / 80 / 2;
            if (esp_timer_get_time() - lastYield > 100000) {
                vTaskDelay(1);
                lastYield = esp_timer_get_time();
            }
        }
        info->snapMs = (int)((esp_timer_get_time() - snapStart) / 1000);
    }
    info->ms = (int)((esp_timer_get_time() - start) / 1000);
    info->rows = vpic_rows(p, 1);
    if (info->rows < VPIC_H / 4) {
        hostlink::say("PIC stats captures=%u syncs=%u locked=%d vsync=%d rows=%d\n", (unsigned)p->captures,
                      (unsigned)p->syncs, p->locked, p->vsCount, info->rows);
        return nullptr;
    }
    vpic_finish(p);
    if (!longExposure) vpic_smooth(p);   // the snapshot is grainy
    return p;
}

void print(int mhz, bool longExposure) {
    Info info;
    vpic_t* p = take(mhz, longExposure, &info);
    if (!p) {
        hostlink::say("PIC FAIL NOVIDEO\n");
        return;
    }
    hostlink::say("PIC BEGIN %d %d %s rows=%d captures=%u syncs=%u ms=%d gain=%d snap_ms=%d shots=%d lines=%d\n", VPIC_W, VPIC_H,
                  p->pal ? "PAL" : "NTSC", info.rows, (unsigned)p->captures, (unsigned)p->syncs, info.ms, info.gain,
                  info.snapMs, info.shots, info.lines);
    char* hex = (char*)malloc(VPIC_W * 2 + 1);
    for (int y = 0; hex && y < VPIC_H; ++y) {
        for (int x = 0; x < VPIC_W; ++x) snprintf(hex + 2 * x, 3, "%02x", p->img[y][x]);
        hostlink::say("PIC %d %s\n", y, hex);
        vTaskDelay(pdMS_TO_TICKS(4));
    }
    hostlink::say("PIC END\n");
    free(hex);
}

}  // namespace picture
