// Signal-type identification on one frequency: analog / HDZero / DJI.
// Added to FPVGate C5MK by the Drone Scan Tool project; same licence as C5MK (CC BY-NC-SA 4.0).
#ifndef MP_IDENT_H
#define MP_IDENT_H

namespace ident {

struct Result {
    const char* kind = "NONE";   // ANALOG, HDZERO, DJI, NONE, OTHER, TOO_STRONG
    int votes = 0, shots = 0;    // how many of the shots agree
    int levelDbm = -127;         // rough: for display and the "no signal" decision
    int gain = 0;                // receive gain index used
};

// Takes the radio for about 0.3 s; the caller retunes afterwards.
// verbose: print each shot's measurements on the USB console.
bool run(int mhz, Result* out, bool verbose);

}  // namespace ident

#endif
