// Still picture of an analog signal on one frequency (the rebuild is in vpic.h).
// Added to FPVGate C5MK by the Drone Scan Tool project; same licence as C5MK (CC BY-NC-SA 4.0).
#ifndef MP_PICTURE_H
#define MP_PICTURE_H

#include "vpic.h"

namespace picture {

struct Info {
    int ms = 0;      // time taken
    int gain = 0;    // receive gain index used
    int rows = 0;    // rows really received, out of VPIC_H
    int snapMs = 0;  // time the picture itself took (0: the timing was too poor to aim)
    int shots = 0;   // captures aimed for it
    int lines = 0;   // video lines it got, out of 240 (NTSC) or 288 (PAL)
};

// Takes the radio; the caller retunes afterwards. Two kinds of picture:
//  - snapshot (about 0.5 s): one video field, nothing moves in it, but it is coarse;
//  - long exposure (about 1 s): many fields averaged, sharp on-screen text, movement smeared.
// Returns the picture (valid until the next call), or nullptr if no analog video was found.
vpic_t* take(int mhz, bool longExposure, Info* info);

// take(), then print the picture on the USB console:
//   PIC BEGIN <w> <h> <PAL|NTSC> rows=… captures=… syncs=… ms=… gain=… snap_ms=… shots=… lines=…
//   PIC <row> <hex, 2 digits per pixel>
//   PIC END                      (or PIC FAIL <reason>)
void print(int mhz, bool longExposure);

}  // namespace picture

#endif
