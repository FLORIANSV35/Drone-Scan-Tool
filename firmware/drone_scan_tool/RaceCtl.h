// Course autonome sur le S3 : configuration mémorisée dans le S3, départ (interrupteur « DVR Rec » ou commande), calcul
// du hole shot et des tours (RaceCore.h), messages d'OSD envoyés par le backpack intégré, et garde les 2 dernières courses.
// L'appli web sert à régler et à regarder ; elle n'est plus nécessaire pour courir.
//
// Réglages (envoyés par l'appli, mémorisés en flash) :
//   RACE:N:<n>                                         nombre de pilotes affichés (1..8)
//   RACE:PILOT:<slot>|<MHz>|<entry>|<exit>|<options>|<nom>|<bind phrase>     options : +1 OSD, +2 ne pas suivre
//                                                      le canal de la radio
//   RACE:SET:<mode 0/1>|<tours>|<min hole shot ms>|<min tour ms>|<track>
//   RACE:AUTO:<0|1>                                    ignoré : le S3 gère toujours les courses seul
//   RACE:TIME:<secondes Unix>                          horodatage des résultats
// Course :
//   RACE:START / RACE:STOP                             départ (délai 1..5 s, OSD « RACE n », « GO ») / arrêt
//   RACE:STATE? / RACE:CFG? / RACE:RESULTS?
// Réponses et événements (toutes en « RC,… ») :
//   RC,A,STAGING,<n>,<délai ms> · RC,A,START,<n>,<t0 horloge C5> · RC,A,STOP,<n>,<durée ms> · RC,A,ERR,<code>
//   RC,H,<slot>,<ms>          hole shot            RC,L,<slot>,<tour>,<ms>   tour             RC,F,<slot>   vainqueur
//   RC,T,<0 repos|1 départ|2 en cours>,<n>,<auto>,<pilotes>
//   RC,C,S,… / RC,C,P,… / RC,C,END                  configuration
//   RC,R,… / RC,P,… / RC,Q,… / RC,REND               résultats des 2 dernières courses (les plus récentes d'abord)
#pragma once
#include <Arduino.h>

void raceBegin();
void racePoll();                          // depuis loop() : imprime les réponses
bool raceHandleCommand(const char *cmd);  // true si traitée

// Appelés quand l'appli ou une commande change ces réglages : le S3 les mémorise pour courir seul.
void raceNoteFreqs(const uint16_t f[8]);
void raceNoteThresholds(uint8_t slot, uint8_t entry, uint8_t exit);
void raceNoteSpan(float db);
void raceNoteNoise(uint8_t slot, int valueX10);
// Interrupteur « DVR Rec » reçu du radio.
void raceOnDvr(bool on);
// Canal VTx (index 0..47) reçu du radio : le pilote de cette radio change de fréquence, et ses lunettes le confirment.
void raceOnVtx(uint8_t index);
