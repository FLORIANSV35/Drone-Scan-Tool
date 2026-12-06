// Test hôte : g++ -std=c++11 -Wall -I../drone_scan_tool ridframes_test.cpp -o /tmp/ridtest && /tmp/ridtest
#include "RidFrames.h"
#include <vector>
#include <cassert>
#include <cstdio>

// Paquet de messages : en-tête 0xF2 (type F, version 2), taille 25, nb de messages, messages de 25 octets.
static std::vector<uint8_t> makePack(int n) {
  std::vector<uint8_t> p = {0xF2, 25, (uint8_t)n};
  for (int i = 0; i < n; i++) for (int k = 0; k < 25; k++) p.push_back((uint8_t)(0x10 * (i + 1) + (k == 0 ? 0 : 1)));
  return p;
}

int main() {
  // 1) Balise : les octets d'un élément vendor = OUI, type, COMPTEUR, paquet.
  for (int counter : {0x00, 0x07, 0x5A, 0xF3, 0xFF}) {       // le compteur ne doit jamais être pris pour l'en-tête
    auto pack = makePack(4);
    std::vector<uint8_t> ie = {0xFA, 0x0B, 0xBC, 0x0D, (uint8_t)counter};
    ie.insert(ie.end(), pack.begin(), pack.end());
    const uint8_t *p; size_t pl;
    assert(ridBeaconIe(ie.data(), ie.size(), &p, &pl));
    assert(pl == pack.size() && memcmp(p, pack.data(), pl) == 0);
    assert(p[0] == 0xF2 && p[1] == 25 && p[2] == 4);
  }
  // paquet de 9 messages (228 octets) : plus long que l'ancien tampon de 128 octets
  { auto pack = makePack(9); std::vector<uint8_t> ie = {0xFA, 0x0B, 0xBC, 0x0D, 0x01}; ie.insert(ie.end(), pack.begin(), pack.end());
    const uint8_t *p; size_t pl; assert(ridBeaconIe(ie.data(), ie.size(), &p, &pl) && pl == 228); }
  // mauvais OUI / type / trop court
  { uint8_t bad1[] = {0x6A, 0x5C, 0x35, 0x01, 0x00, 0xF2}; uint8_t bad2[] = {0xFA, 0x0B, 0xBC, 0x0E, 0x00, 0xF2}; uint8_t sh[] = {0xFA, 0x0B, 0xBC, 0x0D, 0x00};
    const uint8_t *p; size_t pl;
    assert(!ridBeaconIe(bad1, sizeof bad1, &p, &pl) && !ridBeaconIe(bad2, sizeof bad2, &p, &pl) && !ridBeaconIe(sh, sizeof sh, &p, &pl)); }

  // 2) Trame d'action NAN
  auto buildNan = [](int counter, int nmsg, bool extAttr, std::vector<uint8_t> &out, uint8_t da0 = 0x51) {
    auto pack = makePack(nmsg);
    std::vector<uint8_t> f = {0xD0, 0x00, 0x00, 0x00, da0, 0x6F, 0x9A, 0x01, 0x00, 0x00,           // FC, durée, DA
                              0x11, 0x22, 0x33, 0x44, 0x55, 0x66,                                  // SA
                              0x50, 0x6F, 0x9A, 0x01, 0x00, 0xFF, 0x00, 0x00};                     // BSSID (cluster), seq
    f.insert(f.end(), {0x04, 0x09, 0x50, 0x6F, 0x9A, 0x13});                                       // action NAN
    size_t sil = 1 + pack.size();
    std::vector<uint8_t> attr = {0x88, 0x69, 0x19, 0x9D, 0x92, 0x09, 0x01, 0x00, 0x10, (uint8_t)sil, (uint8_t)counter};
    attr.insert(attr.end(), pack.begin(), pack.end());
    f.push_back(0x03); f.push_back((uint8_t)attr.size()); f.push_back((uint8_t)(attr.size() >> 8));
    f.insert(f.end(), attr.begin(), attr.end());
    if (extAttr) f.insert(f.end(), {0x0E, 0x04, 0x00, 0x01, 0x00, 0x02, 0x07});
    f.insert(f.end(), {0xDE, 0xAD, 0xBE, 0xEF});                                                   // FCS
    out = f; return pack;
  };
  for (int counter : {0x00, 0x42, 0xF3}) {
    std::vector<uint8_t> f; auto pack = buildNan(counter, 5, true, f);
    const uint8_t *p, *mac; size_t pl;
    assert(ridNanAction(f.data(), f.size(), &p, &pl, &mac));
    assert(pl == pack.size() && memcmp(p, pack.data(), pl) == 0 && p[0] == 0xF2 && p[2] == 5);
    assert(mac[0] == 0x11 && mac[5] == 0x66);
  }
  { std::vector<uint8_t> f; auto pack = buildNan(9, 9, false, f);                                 // pas d'attribut d'extension, 9 messages
    const uint8_t *p, *mac; size_t pl; assert(ridNanAction(f.data(), f.size(), &p, &pl, &mac) && pl == pack.size()); }
  // refus : mauvaise adresse de destination, autre service, trame tronquée, balise prise pour une action
  { std::vector<uint8_t> f; buildNan(1, 3, true, f, 0x52); const uint8_t *p, *mac; size_t pl; assert(!ridNanAction(f.data(), f.size(), &p, &pl, &mac)); }
  { std::vector<uint8_t> f; buildNan(1, 3, true, f); f[24 + 6 + 3] ^= 0xFF;                       // id de service altéré
    const uint8_t *p, *mac; size_t pl; assert(!ridNanAction(f.data(), f.size(), &p, &pl, &mac)); }
  { std::vector<uint8_t> f; buildNan(1, 3, true, f); const uint8_t *p, *mac; size_t pl;
    assert(!ridNanAction(f.data(), 40, &p, &pl, &mac)); assert(!ridNanAction(f.data(), 24 + 6 + 3 + 12, &p, &pl, &mac));
    f[0] = 0x80; assert(!ridNanAction(f.data(), f.size(), &p, &pl, &mac)); }

  // 3) Message Location : bit 0 = multiplicateur de vitesse, bit 1 = Est/Ouest, bit 2 = type de hauteur
  assert(ridSpeedMult(0x01) && !ridSpeedMult(0x02) && !ridSpeedMult(0x04));
  assert(ridWestSegment(0x02) && !ridWestSegment(0x01) && !ridWestSegment(0x04));
  assert(ridHeightAboveGround(0x04) && !ridHeightAboveGround(0x03));
  assert(ridSpeedMult(0x31) && !ridWestSegment(0x31));                 // statut 3, mult. actif, secteur Est
  assert(ridSpeedMs(100, false) == 25.0f);                              // 100 x 0,25
  assert(ridSpeedMs(0, true) == 63.75f && ridSpeedMs(255, true) == 255.0f);   // 255 x 0,25 = 63,75 ; 255 x 0,75 + 63,75 = 255
  assert(ridSpeedMs(100, true) == 138.75f);                             // l'ancien calcul donnait (100+255) x 0,75 = 266

  // 4) Valeurs inconnues d'OpenDroneID : altitude brut 0 (= −1000 m), vitesse verticale 63
  { float m = 99; assert(!ridAltitudeM(0, &m)); assert(ridAltitudeM(2000, &m) && m == 0.0f);
    assert(ridAltitudeM(2100, &m) && m == 50.0f); assert(ridAltitudeM(0xFFFF, &m) && m == 31767.5f);
    assert(!ridVSpeedValid(63) && ridVSpeedValid(-62) && ridVSpeedValid(0)); }

  printf("ridframes_test OK\n");
  return 0;
}
