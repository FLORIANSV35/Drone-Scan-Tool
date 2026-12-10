// Localisation d'un émetteur avec deux scanners secondaires (../slave_c3/).
// Tant que l'appli le demande, le S3 se connecte aux slaves en Bluetooth longue
// portée (SlaveProto.h) et tous mesurent la même fréquence.
//
//   LOC:<MHz>     localiser cette fréquence (0 = seulement rester connecté aux slaves) ;
//                 à répéter toutes les 3 s : sans nouvelles pendant 15 s, tout s'arrête
//   LOC:OFF       arrêter, le balayage reprend
//   -> "LOC,<MHz>,<qui>,<niveau>"   qui = 0 (ce scanner) ou l'identifiant d'un slave ; 4 fois par seconde
//      "SL,<id>:<C5 ok>:<signal Bluetooth dBm>,…"   les slaves connectés, 1 fois par seconde ("SL" : aucun)
//      "LOC,<MHz>,BUSY" (le chrono utilise le C5) · "LOC,<MHz>,ERR_FREQ" · "ACK:LOC=OFF"
#pragma once

void slavesBegin();                              // après bleUartBegin()
void slavesPoll();                               // depuis loop()
bool slavesHandleCommand(const char *cmd);       // true si c'était une commande LOC:
