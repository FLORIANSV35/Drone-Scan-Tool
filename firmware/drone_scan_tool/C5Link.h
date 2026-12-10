// Lien UART avec un récepteur ESP32-C5 « C5MK » (voir C5Parser.h) : il remplace
// le RX5808 comme capteur de signal des pilotes (8 fréquences, ~1 kHz chacune,
// datées par l'horloge du C5). Le S3 lit le flux, le réduit (pic par fenêtre de
// quelques ms) et l'envoie à l'appli web en texte, par Bluetooth/USB :
//
//   R,<ms C5>,<v0>,<v1>,...,<v7>    pic du RSSI (0..1023, ~16 points/dB) de
//                                    chaque slot sur la fenêtre commençant à
//                                    <ms C5> (0 = slot éteint / pas de mesure)
//
// Commandes (texte, comme le reste du protocole) :
//   C5:PILOTS:<f0>,...,<f7>   fréquences MHz des pilotes (0 = slot éteint)
//   C5:OFF                    éteint tous les slots (arrête le flux R,…)
//   C5:GAIN:<n>               gain de réception forcé
//   C5:ID:<MHz>               identifie le signal à cette fréquence (C5MK avec l'ajout ../c5mk_ident/ seulement)
//                             -> "ID,<MHz>,<ANALOG|HDZERO|DJI|NONE|OTHER|TOO_STRONG>,<votes>,<mesures>,<dBm>"
//                             ou "ID,<MHz>,BUSY" (pilotes actifs) · "ID,<MHz>,ERR_FREQ" · "ID,<MHz>,NOREPLY"
//   C5:PIC:<MHz>              photo instantanée du signal analogique à cette fréquence (même ajout au C5MK) : une seule
//                             image vidéo, rien n'a le temps de bouger, mais peu fine (environ 0,5 s)
//   C5:PIC:<MHz>,OSD          pose longue (environ 1 s) : l'OSD, immobile, ressort net ; ce qui bouge est flou
//                             -> "PIC,<MHz>,B,<largeur>,<hauteur>", puis "PIC,<MHz>,R,<rangée>,<pixels>" (1 caractère
//                             par pixel : '0' + gris/4), puis "PIC,<MHz>,E" ; ou "PIC,<MHz>,NONE" (pas de vidéo
//                             analogique) · BUSY · ERR_FREQ · NOREPLY · ERR
//   C5:RATE:<ms>              fenêtre de réduction, 5..200 ms (défaut 20)
//   C5:STATUS?                dernier statut du C5 et compteurs
//   C5:SYNC?                  dernière ligne de vérification « V,… » (voir ci-dessous)
// Réponses : "ACK:C5=…", "ACK:C5STATS=…".
//
// Vérification des fréquences : le C5 ne renvoie pas sa liste, mais chaque enregistrement
// dit quels slots il mesure. Toutes les 500 ms le S3 compare les slots demandés (fréquence ≠ 0)
// à ceux qui reviennent, l'annonce à l'appli et, si le C5 ne suit pas, lui renvoie la liste.
//   V,<état>,<slots vus, hexa>,<f0>,...,<f7>   (f = la liste que le S3 a reçue de l'appli)
//   état : 0 aucun pilote · 1 OK (le C5 mesure chaque slot demandé) · 2 en cours (liste changée
//          il y a moins de 1,5 s) · 3 le C5 ne mesure pas tous les slots · 4 le C5 est muet
// Émise à chaque changement, puis toutes les 2 s tant que des pilotes sont actifs.
//
// Détection des passages (LapEngine.h) : le S3 applique lui-même les seuils
// Entry/Exit à ces mêmes fenêtres et mémorise les passages de la course (en
// PSRAM), donc rien n'est perdu si la liaison avec l'appli coupe : à la
// reconnexion elle relit la liste. Tous les temps sont en ms depuis le départ,
// à l'horloge du C5 (ni gigue Bluetooth, ni décalage d'horloge).
//   LAP:CFG:<e0>,<x0>,...,<e7>,<x7>   seuils Entry/Exit (0..100) des 8 slots ; Entry > 100 = pas de détection
//   LAP:START[:<t0>] / LAP:STOP       départ / arrêt ; t0 = instant du bip en ms de l'horloge du C5 (sinon : dernière fenêtre reçue)
//   LAP:NOISE:<v0>,...,<v7>           bruit de fond figé de chaque slot (analyse du bruit de l'appli), en dixièmes de comptes ; 0 = suivi automatique
//   LAP:SPAN:<dB>                     échelle du niveau relatif (100 = <dB> au-dessus du bruit de fond, 10..90 ; 45 par défaut) — la même que celle des seuils
//   LAP:STATE?                        -> "L,T,<0 arrêtée|1 départ en attente|2 en cours>,<t0>,<ms C5>,<n0>..<n7>,<échelle dB>"
//   LAP:DUMP:<slot>,<depuis>          -> "L,D,<slot>,<idx>,<t>,<tPic>,<pic*10>,<tFin>" ... "L,DEND,<slot>,<n>"
//   LAP:HIST:<slot>,<de>,<à>          -> "L,H,<slot>,<tranche>,<hex>" ... "L,HEND,<slot>"  (pic 0..100 par tranche de 100 ms, FF = pas de mesure)
// En direct : "L,A,START,<t0>", "L,A,STOP,<t0>", "L,P,<slot>,<idx>,<t>" (début de passage),
//   "L,E,<slot>,<idx>,<tPic>,<pic*10>,<tFin>" (fin). Réponses d'erreur : "L,A,NONE|BUSY|ERR".
//
// Balayage de bande (vue « Scanner » de l'appli) : tant qu'aucun pilote n'est
// actif, la tâche balaie la plage par groupes de 8 fréquences et produit le flux
// historique "<MHz>:<valeur>" puis "EOS" (valeur 0..1023 moyennée sur ~10 ms ;
// le C5 ne couvre que 5180..5917 MHz).
//
// Câblage (UART1 du S3) : S3 GPIO17 (TX) -> C5 RX ; S3 GPIO18 (RX) <- C5 TX ;
// GND commun ; 5 V -> 5 V du C5 (pas le 3V3 du S3 : voir README du projet C5MK).
#pragma once
#include <Arduino.h>

void c5LinkBegin();
// À appeler souvent depuis loop() : vide la file et imprime les lignes R,… (le
// thread de lecture, lui, n'écrit jamais sur IO pour ne pas mélanger les lignes).
void c5LinkPoll();
// Retourne true si la commande était une commande "C5:…" (traitée ici).
bool c5LinkHandleCommand(const char *cmd);
// Des pilotes sont actifs (liste C5:PILOTS non vide) : le Laptimer est utilisé.
bool c5LinkPilotsActive();

// ── Interface avec la course autonome (RaceCtl) ──────────────────────
// Un passage vient d'être détecté (slot, ms depuis le départ). Rappelé depuis la tâche du C5 : ne pas bloquer.
void c5LinkSetPassListener(void (*cb)(uint8_t slot, uint32_t tMs));
// Même effet que « C5:PILOTS: » (liste des fréquences). Renvoie true si au moins un pilote est actif.
bool c5ApplyPilots(const uint16_t f[8]);
bool c5LapAvailable();
bool c5LapClock(uint32_t *lastMs);          // horloge du C5 (ms) de la dernière fenêtre reçue ; false si aucune
void c5LapStartAt(uint32_t t0);
void c5LapStop();
void c5LapSetThresholds(uint8_t slot, uint8_t entry, uint8_t exit);
void c5LapSetSpan(float db);
void c5LapSetFixedFloor(uint8_t slot, float counts);   // 0 = suivi automatique

// Pour la mise à jour du C5 (C5Update.h) : rien d'autre ne l'utilise ; sa version et sa carte.
bool c5LinkIdle();
bool c5Identity(char *version, size_t versionSize, char *board, size_t boardSize);

// Localisation : mesurer cette seule fréquence (0 = reprendre le balayage), voir Slaves.h.
void c5LocSet(uint16_t mhz);

// Plage / pas du balayage (RANGE: et STEP: de l'appli), et liste de focus
// (n = 0 : pas de focus, on balaie la plage).
void c5SweepConfigure(uint16_t rangeMin, uint16_t rangeMax, uint8_t step);
void c5SweepSetFocus(const uint16_t *freqs, uint8_t n);
uint16_t c5SweepChannelCount();
