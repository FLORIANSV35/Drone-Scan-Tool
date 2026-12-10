// Backpack intégré au S3 : l'ESP-NOW ExpressLRS (OSD, canal VTx, switch DVR-REC) sans C3 ni Bluetooth.
// Adapté du firmware backpack_c3/ (lui-même adapté d'ExpressLRS Backpack, GPL-3.0) et du backpack
// officiel pour l'envoi vers un pilote ; envoi « -LR » : chaque trame part une fois au débit normal
// (1 Mb/s, pour les récepteurs sans LR) puis une fois en Wi-Fi Long Range.
//
// Choix du backpack (mémorisé dans le S3) :
//   BACKPACK:MODE=INT    backpack intégré (ce module)
//   BACKPACK:MODE=EXT    backpack C3 en Bluetooth (l'appli lui parle directement) — défaut
//   BACKPACK:MODE=NONE   aucun
//   BACKPACK:MODE? / BACKPACK:STATUS?
// En mode INT seulement :
//   BACKPACK:PHRASE:<phrase> / BACKPACK:PHRASE?   bind phrase du timer -> "ACK:PHRASE=<phrase>,UID=…"
//   BACKPACK:BIND                                  adopte l'UID du prochain appairage -> "ACK:BIND=…"
//   LAPTIMER:OSD:<phrase pilote>|<texte>           texte dans les lunettes (~ = ligne suivante) -> "ACK:OSD=…"
//   BACKPACK:VTX:<phrase pilote>|<index 0..47>     canal des lunettes -> "ACK:VTX=…"
// Reçu du radio : "BP,DVR,<0|1>" et "BP,VTX,<hexa>".
//
// Canal Wi-Fi : le S3 n'a qu'une radio. Le sniffer de balises écoute le canal 6, le backpack le canal 1.
// La radio passe sur le canal 1 tant que des pilotes sont actifs (onglet Laptimer, C5:PILOTS) ou pendant
// quelques secondes après une commande ; sinon elle revient au sniffer.
#pragma once
#include <Arduino.h>

// restoreSniffer(channel) : remet la radio comme l'attend le sniffer sur ce canal.
void ibpBegin(void (*restoreSniffer)(uint8_t channel), uint8_t snifferChannel);
// Depuis loop() : imprime les réponses et les événements (sur IO).
void ibpPoll();
// true si la commande a été traitée par le backpack intégré.
bool ibpHandleCommand(const char *cmd);
// ── Pour la course autonome (RaceCtl) ──
// true si le backpack intégré est le backpack choisi (BACKPACK:MODE=INT).
bool ibpOsdAvailable();
// Envoie un texte à l'OSD des lunettes d'un pilote (même texte que LAPTIMER:OSD, déjà nettoyé : majuscules, lignes
// séparées par '~'). Sans accusé de réception imprimé. Utilisable depuis n'importe quelle tâche.
void ibpQueueOsd(const char *phrase, const char *text);
// true si cette bind phrase est celle de la radio que le timer écoute.
bool ibpIsRadioPhrase(const char *phrase);
