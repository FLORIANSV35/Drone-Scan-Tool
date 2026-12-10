// Voir C5Update.h. Ce fichier n'a pas la macro "#define Serial IO" du .ino.
#include "C5Update.h"

#include <mbedtls/base64.h>
#include <mbedtls/sha256.h>

#include "BleUart.h"
#include "C5Link.h"
#include "C5Updater.h"

#define FW_MAX     0x1E0000     // taille d'une partition programme du C5
#define FW_IDLE_MS 30000        // l'appli n'envoie plus rien : on abandonne

enum Phase { NONE, RECEIVING, FLASHING };
// RECEIVING appartient à loop() ; FLASHING à la tâche du C5, jusqu'à DONE ou FAILED.
static volatile Phase s_phase = NONE;
static volatile bool  s_start = false, s_abort = false;
static uint8_t *s_image = nullptr;
static uint32_t s_size = 0, s_got = 0, s_dataAt = 0;
static char     s_sha[65];
static char     s_version[32];

static void writeC5(const uint8_t *data, size_t n, void *) { Serial1.write(data, n); }
static C5Updater s_updater(writeC5, nullptr);

static void release() {
  s_phase = NONE;
  free(s_image);
  s_image = nullptr;
}

static void error(const char *why) {
  IO.printf("FW,ERR,%s\n", why);
  release();
}

bool c5UpdateActive() { return s_phase != NONE; }

void c5UpdateStep(uint32_t now) {
  if (s_phase != FLASHING) return;
  if (s_start) {
    s_updater.start(s_image, s_size, s_sha, now);
    s_start = false;
  }
  if (s_abort) {
    s_abort = false;
    s_updater.abort();
  }
  s_updater.poll(now);
}

void c5UpdateOnLine(const char *payload) {
  if (s_phase == FLASHING && !s_start) s_updater.onLine(payload, millis());
}

void c5UpdatePoll() {
  if (s_phase == RECEIVING && millis() - s_dataAt > FW_IDLE_MS) error("TIMEOUT");
  if (s_phase != FLASHING || s_start) return;
  static uint32_t saidAt = 0;
  C5Updater::State st = s_updater.state();
  if (st == C5Updater::DONE) {
    IO.printf("FW,DONE,%s\n", s_version);
    release();
  } else if (st == C5Updater::FAILED) {
    error(s_updater.error());
  } else if (millis() - saidAt >= 500) {
    saidAt = millis();
    IO.printf("FW,FLASH,%d\n", s_updater.percent());
  }
}

static void begin(const char *args) {
  if (s_phase == FLASHING || !c5LinkIdle()) { IO.println("FW,ERR,BUSY"); return; }
  if (s_phase == RECEIVING) release();           // l'appli recommence
  char *comma;
  uint32_t size = strtoul(args, &comma, 10);
  if (*comma != ',' || strlen(comma + 1) != 64 || size < 1000 || size > FW_MAX) { IO.println("FW,ERR,ARGS"); return; }
  s_image = (uint8_t *)ps_malloc(size);
  if (!s_image) { IO.println("FW,ERR,MEM"); return; }
  memcpy(s_sha, comma + 1, 65);
  s_size = size;
  s_got = 0;
  s_dataAt = millis();
  s_phase = RECEIVING;
  IO.println("FW,READY");
}

// "<position>,<base64>" : pris s'il suit ce qu'on a déjà ; dans tous les cas on dit où on en est.
static void data(const char *args) {
  char *comma;
  uint32_t at = strtoul(args, &comma, 10);
  if (*comma == ',' && at == s_got) {
    size_t n = 0;
    if (mbedtls_base64_decode(s_image + s_got, s_size - s_got, &n, (const unsigned char *)comma + 1, strlen(comma + 1)) == 0)
      s_got += n;
  }
  s_dataAt = millis();
  IO.printf("FW,ACK,%lu\n", (unsigned long)s_got);
}

// Tout est reçu : on ne l'écrit que si c'est bien le fichier envoyé, et fait pour ce C5.
static void end() {
  if (s_got != s_size) { error("INCOMPLETE"); return; }
  uint8_t hash[32];
  mbedtls_sha256(s_image, s_size, hash, 0);
  char hex[65];
  for (int i = 0; i < 32; i++) snprintf(hex + 2 * i, 3, "%02x", hash[i]);
  if (strcasecmp(hex, s_sha) != 0) { error("CHECKSUM"); return; }
  if (!c5ImageVersion(s_image, s_size, s_version)) { error("NOTC5"); return; }
  char version[32], board[16];
  if (!c5Identity(version, sizeof(version), board, sizeof(board))) { error("NOC5"); return; }
  // Les cartes n'ont pas les mêmes broches : une image faite pour une autre rendrait le C5 muet.
  const char *plus = strchr(s_version, '+');
  if (!plus || strcmp(plus + 1, board) != 0) { error("BOARD"); return; }
  if (!c5LinkIdle()) { error("BUSY"); return; }
  s_abort = false;
  s_start = true;
  s_phase = FLASHING;
}

bool c5UpdateHandleCommand(const char *cmd) {
  if (strncmp(cmd, "C5FW", 4) != 0) return false;
  const char *c = cmd + 4;
  if (strcmp(c, "?") == 0) {
    char version[32], board[16];
    if (c5Identity(version, sizeof(version), board, sizeof(board))) IO.printf("FW,VERSION,%s,%s\n", version, board);
    else IO.println("FW,VERSION,?");
  } else if (strncmp(c, ":BEGIN:", 7) == 0) {
    begin(c + 7);
  } else if (strncmp(c, ":D:", 3) == 0) {
    if (s_phase == RECEIVING) data(c + 3);
  } else if (strcmp(c, ":END") == 0) {
    if (s_phase == RECEIVING) end();
  } else if (strcmp(c, ":ABORT") == 0) {
    if (s_phase == RECEIVING) error("ABORT");
    else if (s_phase == FLASHING) s_abort = true;
  }
  return true;
}
