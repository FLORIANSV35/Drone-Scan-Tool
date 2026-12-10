// Liaison entre le chrono (ESP32-S3) et les scanners secondaires « slaves »
// (ESP32-C3 + ESP32-C5, voir ../slave_c3/), pour la localisation d'un émetteur.
// Bluetooth LE en PHY codé (longue portée), annonce comprise : le slave est le
// périphérique, le S3 se connecte à lui. Il faut CONFIG_BT_NIMBLE_EXT_ADV
// (fichier build_opt.h de chaque croquis).
//
// Une seule caractéristique, du texte, une ligne par écriture / notification :
//   S3 -> slave   F,<MHz>          mesurer cette fréquence (0 = arrêter) ; renvoyé toutes les 2 s
//   slave -> S3   M,<MHz>,<niveau> niveau 0..1023 (~16 points par dB), 4 fois par seconde (LocMeter.h)
//                 H,<0|1>          toutes les 2 s : 1 = le C5 du slave répond
#pragma once

#define SLAVE_SERVICE_UUID "7D5C0001-9B1E-4C7A-8F43-2A6E5D10C3B2"
#define SLAVE_CHAR_UUID    "7D5C0002-9B1E-4C7A-8F43-2A6E5D10C3B2"
#define SLAVE_NAME_PREFIX  "DST-S-"     // suivi de 4 chiffres hexa : l'identifiant du slave
