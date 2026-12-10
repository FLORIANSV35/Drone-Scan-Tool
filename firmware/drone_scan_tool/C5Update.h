// Mise à jour du programme du C5 depuis l'appli, à travers le S3 et les deux fils
// de la liaison (pas de câble en plus). L'appli envoie le fichier au S3, qui le
// garde en PSRAM, le vérifie, puis l'écrit dans le C5 (C5Updater.h).
//
//   C5FW?                          -> "FW,VERSION,<version>,<carte>" ("FW,VERSION,?" : C5 muet)
//   C5FW:BEGIN:<octets>,<sha256>   -> "FW,READY"
//   C5FW:D:<position>,<base64>     un morceau (150 octets au plus) -> "FW,ACK,<octets reçus>"
//   C5FW:END                       vérifie puis écrit : "FW,FLASH,<pourcentage>"… puis "FW,DONE,<version>"
//   C5FW:ABORT
//   Erreurs : "FW,ERR,<BUSY|ARGS|MEM|TIMEOUT|INCOMPLETE|CHECKSUM|NOTC5|NOC5|BOARD|
//             REFUSED|WRITE|LOST|VERIFY|NOEND|NOREPLY|NOREBOOT|ABORT>"
#pragma once
#include <Arduino.h>

bool c5UpdateHandleCommand(const char *cmd);   // depuis loop() ; true si c'était une commande C5FW
void c5UpdatePoll();                           // depuis loop() : annonce l'avancement

// Pour la tâche du C5 (C5Link.cpp) :
bool c5UpdateActive();                         // en cours : elle ne fait alors rien d'autre avec le C5
void c5UpdateStep(uint32_t now);
void c5UpdateOnLine(const char *payload);      // lignes « u,… » et « S,… » du C5
