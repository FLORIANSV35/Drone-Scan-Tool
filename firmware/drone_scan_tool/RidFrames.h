// Extraction du paquet de messages Remote ID (ASTM F3411, « OpenDroneID ») des trames Wi-Fi 2,4 GHz.
// Deux façons d'émettre sur le Wi-Fi, toutes deux prévues par le standard :
//   - la BALISE (beacon) : élément « vendor specific » (id 0xDD) d'OUI FA:0B:BC, type 0x0D, suivi d'UN OCTET
//     DE COMPTEUR de message (qui change à chaque trame), puis du paquet de messages ;
//   - la trame d'action NAN (Wi-Fi Aware) : trame d'action publique adressée à 51:6F:9A:01:00:00, OUI Wi-Fi
//     Alliance 50:6F:9A type 0x13, contenant un « descripteur de service » (id d'attribut 0x03) dont
//     l'identifiant de service est 88:69:19:9D:92:09 ; son contenu est lui aussi « compteur + paquet ».
// Le paquet commence par son en-tête (0xF« version »), puis la taille d'un message (25), le nombre de
// messages, et les messages de 25 octets. Écrit d'après la description du format et le code de référence
// opendroneid-core-c (Apache-2.0), sans en reprendre le code.
//
// C++ pur, sans dépendance Arduino : testé sur PC (tests/ridframes_test.cpp).
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>

// Élément vendor d'une balise. v / ie_len : le contenu de l'élément, après l'id (0xDD) et la longueur.
inline bool ridBeaconIe(const uint8_t *v, size_t ie_len, const uint8_t **pack, size_t *plen) {
  static const uint8_t OUI[3] = {0xFA, 0x0B, 0xBC};
  if (ie_len < 6) return false;                          // OUI (3) + type (1) + compteur (1) + au moins 1 octet
  if (memcmp(v, OUI, 3) != 0 || v[3] != 0x0D) return false;
  *pack = v + 5;                                         // saute l'octet de compteur
  *plen = ie_len - 5;
  return true;
}

// Trame d'action NAN complète (en-tête 802.11 compris). Renvoie le paquet de messages et l'adresse source.
inline bool ridNanAction(const uint8_t *f, size_t len, const uint8_t **pack, size_t *plen, const uint8_t **mac) {
  static const uint8_t NAN_DA[6]  = {0x51, 0x6F, 0x9A, 0x01, 0x00, 0x00};
  static const uint8_t WFA_OUI[3] = {0x50, 0x6F, 0x9A};
  static const uint8_t SERVICE[6] = {0x88, 0x69, 0x19, 0x9D, 0x92, 0x09};   // « org.opendroneid.remoteid »
  const size_t HDR = 24;                                  // en-tête de gestion 802.11
  if (len < HDR + 6) return false;
  if ((f[0] & 0xFC) != 0xD0) return false;                // trame d'action
  if (memcmp(f + 4, NAN_DA, 6) != 0) return false;        // adresse de destination NAN
  const uint8_t *b = f + HDR;
  if (b[0] != 0x04 || b[1] != 0x09) return false;        // catégorie « public », action « vendor specific »
  if (memcmp(b + 2, WFA_OUI, 3) != 0 || b[5] != 0x13) return false;
  // Attributs NAN : id (1), longueur (2, petit-boutiste), contenu.
  size_t off = HDR + 6;
  while (off + 3 <= len) {
    uint8_t id = f[off];
    size_t alen = (size_t)f[off + 1] | ((size_t)f[off + 2] << 8);
    const uint8_t *a = f + off + 3;
    if (off + 3 + alen > len) return false;               // attribut tronqué
    if (id == 0x03) {                                      // descripteur de service
      // id de service (6) + instance (1) + instance demandeur (1) + contrôle (1) + longueur des infos (1) + infos
      if (alen < 10 || memcmp(a, SERVICE, 6) != 0) return false;
      size_t sil = a[9];
      if (sil < 2 || 10 + sil > alen) return false;       // compteur (1) + au moins 1 octet
      *pack = a + 10 + 1;                                  // saute l'octet de compteur
      *plen = sil - 1;
      *mac = f + 10;                                       // adresse source
      return true;
    }
    off += 3 + alen;
  }
  return false;
}

// ── Message « Location » (type 1) : octet 1 = [statut:4][réservé:1][type de hauteur:1][E/O:1][multiplicateur:1],
//    bit 0 = multiplicateur de vitesse, bit 1 = direction Est/Ouest, bit 2 = type de hauteur.
inline bool ridSpeedMult(uint8_t flags)   { return flags & 0x01; }
inline bool ridWestSegment(uint8_t flags) { return flags & 0x02; }   // direction 180..359°
inline bool ridHeightAboveGround(uint8_t flags) { return flags & 0x04; }
// Vitesse horizontale en m/s : octet brut × 0,25, ou × 0,75 + 63,75 quand le multiplicateur est actif.
inline float ridSpeedMs(uint8_t raw, bool mult) { return mult ? raw * 0.75f + 63.75f : raw * 0.25f; }
// Altitude / hauteur : octet brut × 0,5 − 1000 m. La valeur « inconnue » est −1000 m, c'est-à-dire brut = 0
// (et pas 0xFFFF). Renvoie false si la valeur est inconnue.
inline bool ridAltitudeM(uint16_t raw, float *meters) {
  if (raw == 0) return false;
  *meters = raw * 0.5f - 1000.0f;
  return true;
}
// Vitesse verticale : octet signé × 0,5 m/s ; 63 = inconnue.
inline bool ridVSpeedValid(int8_t raw) { return raw != 63; }

