#ifndef CONFIG_H
#define CONFIG_H

// ═══════════════════════════════════════════════
//  CONFIGURATION — Sniffer de balises + récepteur C5
//  Cible : ESP32-S3 DevKit
//  Fonctions : Sniffer DGAC/EU-RID + lien UART vers le récepteur C5 + Bluetooth
//  (le backpack de chronométrage est un firmware à part : ../backpack_c3/)
// ═══════════════════════════════════════════════

// ── Récepteur ESP32-C5 (C5MK) sur UART1 — voir C5Link.h ──────────
//  S3 GPIO17 (TX) -> C5 RX ; S3 GPIO18 (RX) <- C5 TX ; 921600 bauds
#define C5_UART_TX    17
#define C5_UART_RX    18
#define C5_UART_BAUD  921600

// ── Buzzer du départ (course autonome) — -1 = aucun ─────────────
//  Un buzzer actif ou passif sur ce GPIO (et GND) sonne 450 ms au « GO ».
#define PIN_BUZZER -1

// ── Plage de scan spectre (réglable depuis l'appli) ────────────
#define FMIN       5645          // plage par défaut
#define FMAX       5945
#define DEFAULT_FREQ_STEP  5
#define C5_FMIN    5180          // limites du récepteur C5 (le C5 refuse le reste)
#define C5_FMAX    5917

// ── Série ──────────────────────────────────────
#define BAUD_RATE  115200

// ── Sniffer balises drone ──────────────────────
#define WIFI_SNIFFER_CHANNEL   6     // Canal 2.4GHz (6 = 2.437 GHz, courant FR/EU)
#define MAX_BALISES            8
#define BEACON_TIMEOUT         30000  // ms sans paquet → suppression
#define CLEAN_INTERVAL          5000  // ms entre nettoyages
#define PKT_BUF_SIZE           240   // un paquet Remote ID de 9 messages fait 228 octets (compteur non compris)
#define PKT_QUEUE_LEN           16

#endif
