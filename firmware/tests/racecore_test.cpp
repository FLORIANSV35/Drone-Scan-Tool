// Test hôte : g++ -std=c++11 -Wall -I../drone_scan_tool racecore_test.cpp -o /tmp/racetest && /tmp/racetest
#include "RaceCore.h"
#include <cassert>
#include <cstdio>

static RcSettings settings(uint8_t mode = 0, uint8_t laps = 3, uint32_t hs = 1000, uint32_t lap = 1000, const char *track = "Garage") {
  RcSettings s; memset(&s, 0, sizeof(s));
  s.mode = mode; s.laps = laps; s.minHoleshotMs = hs; s.minLapMs = lap; strncpy(s.track, track, 24);
  return s;
}

int main() {
  // 1) Hole shot, puis tours : le tour 1 va du 1er au 2e passage.
  RaceCore c; c.begin(settings(), 2);
  RcEvent e = c.onPass(0, 2500);
  assert(e.type == RcEvent::HOLESHOT && e.durMs == 2500 && c.holeshot(0) == 2500 && c.nLaps(0) == 0);
  e = c.onPass(0, 5000);
  assert(e.type == RcEvent::LAP && e.lapNo == 1 && e.durMs == 2500 && !e.finish);
  e = c.onPass(0, 5300);                                   // moins d'1 s après : ignoré
  assert(e.type == RcEvent::NONE);
  e = c.onPass(0, 9000);
  assert(e.type == RcEvent::LAP && e.lapNo == 2 && e.durMs == 4000);
  assert(c.nLaps(0) == 2 && c.lapMs(0, 0) == 2500 && c.lapMs(0, 1) == 4000);
  uint32_t b; assert(c.best(0, &b) && b == 2500);
  assert(c.p[0].nRaw == 4);                                // le passage ignoré est gardé en brut

  // 2) Temps minimum du hole shot : un passage trop tôt (drone devant la porte) ne compte pas.
  c.begin(settings(0, 3, 3000, 1000), 1);
  assert(c.onPass(0, 800).type == RcEvent::NONE);
  assert(c.onPass(0, 4200).type == RcEvent::HOLESHOT);
  assert(c.holeshot(0) == 4200);

  // 3) Temps minimum d'un tour de 5 s
  c.begin(settings(0, 3, 0, 5000), 1);
  assert(c.onPass(0, 1000).type == RcEvent::HOLESHOT);
  assert(c.onPass(0, 4000).type == RcEvent::NONE);          // 3 s < 5 s
  assert(c.onPass(0, 6500).type == RcEvent::LAP);           // 5,5 s
  assert(c.lapMs(0, 0) == 5500);

  // 4) Mode Race : fin au N-ième tour (hole shot non compté), plus aucun passage ensuite
  c.begin(settings(1, 2), 2);
  assert(c.onPass(0, 2000).type == RcEvent::HOLESHOT);
  assert(c.onPass(1, 2200).type == RcEvent::HOLESHOT);
  assert(c.onPass(0, 5000).type == RcEvent::LAP);
  assert(c.onPass(1, 5100).type == RcEvent::LAP);
  e = c.onPass(0, 8000);                                    // 2e tour du pilote 0 : il gagne
  assert(e.type == RcEvent::LAP && e.lapNo == 2 && e.finish && c.finished && c.winner == 0 && c.finishT == 8000);
  assert(c.onPass(1, 8100).type == RcEvent::NONE);          // la course est finie
  assert(c.nLaps(1) == 1);

  // 5) Classement : plus de passages devant, à égalité le plus tôt ; sans passage : pas de rang
  c.begin(settings(), 3);
  c.onPass(1, 2000); c.onPass(0, 2500);                     // 2 hole shots
  assert(c.rank(1) == 1 && c.rank(0) == 2 && c.rank(2) == 0);
  c.onPass(0, 5000);                                        // le pilote 0 passe devant (2 passages comptés)
  assert(c.rank(0) == 1 && c.rank(1) == 2);
  c.onPass(1, 5200);                                        // égalité de passages : 0 était le plus tôt
  assert(c.rank(0) == 1 && c.rank(1) == 2);
  // slot hors des pilotes déclarés : ignoré
  assert(c.onPass(5, 3000).type == RcEvent::NONE);

  // 6) Textes d'OSD
  char o[96];
  rcOsdAnnounce(o, sizeof(o), "Garage", 3); assert(strcmp(o, "Garage  RACE 3") == 0);
  rcOsdAnnounce(o, sizeof(o), "", 3);       assert(strcmp(o, "RACE 3") == 0);
  rcOsdHoleshot(o, sizeof(o), 2510);        assert(strcmp(o, "HOLE SHOT  2.51") == 0);
  rcOsdLap(o, sizeof(o), 4, 12340);         assert(strcmp(o, "TOUR 4  12.34") == 0);
  rcOsdEnd(o, sizeof(o), "Garage", 3, true, 2500); assert(strcmp(o, "Garage  RACE 3  MEILLEUR 2.50") == 0);
  rcOsdEnd(o, sizeof(o), "", 1, false, 0);  assert(strcmp(o, "RACE 1  FIN") == 0);
  char s[96];
  rcSanitize("Garage  RACE 3", s, sizeof(s));               assert(strcmp(s, "GARAGE  RACE 3") == 0);
  rcSanitize("Terrain d'été #2", s, sizeof(s));             assert(strcmp(s, "TERRAIN D ETE  2") == 0);   // accents retirés, # et ' remplacés
  rcSanitize("GO~Café du Port  RACE 1", s, sizeof(s));      assert(strcmp(s, "GO~CAFE DU PORT  RACE 1") == 0);
  rcSanitize("  HOLE SHOT  2.51  ", s, sizeof(s));          assert(strcmp(s, "HOLE SHOT  2.51") == 0);
  rcSanitize("", s, sizeof(s));                             assert(s[0] == 0);

  // 7) Un enregistrement rejoué donne le même résultat que la course
  RcRecord r; memset(&r, 0, sizeof(r));
  r.magic = RC_RECORD_MAGIC; r.raceNum = 7; r.s = settings(1, 2); r.nPilots = 2;
  uint32_t a0[] = {2000, 5000, 5300, 8000}, a1[] = {2200, 5100, 8100};
  r.pilot[0].nRaw = 4; memcpy(r.pilot[0].raw, a0, sizeof(a0));
  r.pilot[1].nRaw = 3; memcpy(r.pilot[1].raw, a1, sizeof(a1));
  RaceCore rp; rcReplay(r, rp);
  assert(rp.finished && rp.winner == 0 && rp.nLaps(0) == 2 && rp.nLaps(1) == 1 && rp.holeshot(1) == 2200);
  printf("taille d'un enregistrement : %u octets\n", (unsigned)sizeof(RcRecord));
  assert(sizeof(RcRecord) < 2600);

  // 8) Canal envoyé par la radio : fréquence et message des lunettes
  assert(rcVtxFreq(0) == 5865 && rcVtxFreq(8) == 5733 && rcVtxFreq(16) == 5705 && rcVtxFreq(24) == 5740);
  assert(rcVtxFreq(32) == 5658 && rcVtxFreq(34) == 5732 && rcVtxFreq(39) == 5917 && rcVtxFreq(40) == 0);
  rcOsdChannel(s, sizeof(s), 34);                           assert(strcmp(s, "TIMER SET TO R3") == 0);
  rcOsdChannel(s, sizeof(s), 0);                            assert(strcmp(s, "TIMER SET TO A1") == 0);

  printf("racecore_test OK\n");
  return 0;
}
