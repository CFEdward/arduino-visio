/*
  Speurplein prototype – tap a tag, hear a sound (step 2b)
  Board:  Arduino Nano Every
  Reader: PN532 "NFC MODULE V3" (SPI mode: switch 1 OFF, switch 2 ON)
  Sound:  DY-SV5W (UART mode: switch 1 OFF, switch 2 OFF, switch 3 ON)

  What it does:
  - CARD tag    -> plays the card's objective sound and starts that objective:
                   a list of checkpoints (OBJECT tags) to scan in a fixed order.
                   Scanning a card while an objective is running starts the new one.
  - OBJECT tag  -> correct next checkpoint: plays the object's sound and moves on;
                   last checkpoint: plays the success sound and the objective ends.
                   Wrong object: plays the error sound and everything resets.
                   Same object as the checkpoint just completed: ignored
                   (so lifting and replacing it is not a mistake).
                   No objective running: ignored (scan a card first).
  - PAIR tags   -> sets of two tags, A and B, that must be scanned A first, then B.
                   Every pair tag has its own sound, which always plays to the end
                   before the success or error sound.
                   A: plays A's sound and waits for its B.
                   B right after its own A: plays B's sound, then the success sound.
                   B of another pair while an A waits: B's sound, then the error sound,
                     and the waiting A is forgotten.
                   B with no A waiting (B before A): B's sound, then the error sound.
                   Another A while an A waits: the new A replaces the old one.
                   Same A again, or same B again right after its success: ignored
                   (so lifting and replacing it is not a mistake).
                   Pairs are separate from cards/objectives: neither affects the other.
  - Unknown or empty tag -> prints a message, no sound, nothing changes.
  Progress is kept in memory only: it is lost when the board restarts.

  WIRING (as you have it now)
    PN532:   SCK->D13  MISO->D12  MOSI->D11  SS->D10  VCC->5V  GND->GND
    DY-SV5W: TXD/IO0->D0  RXD/IO1->D1  5V+->5V  GND->GND  speaker->"Speaker" holes

  SD CARD: FAT32, files in the main folder: 00001.mp3, 00002.mp3, 00003.mp3 ...
    00001 card A, 00002 swing, 00003 playhouse, 00004 sandbox, 00005 success, 00006 failure
    00007 pair 1 A, 00008 pair 1 B, 00009 pair 2 A, 00010 pair 2 B, 00011 pair 3 A,
    00012 pair 3 B, 00013 pair 4 A, 00014 pair 5 A
    (pair 4 B uses 00003, pair 5 B uses 00004)

  Serial Monitor: 115200 baud (it shows what happens on every tap).
*/

#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_PN532.h>

// Forward declarations (the Arduino IDE adds these automatically for .ino files)
void onNewTag(const String &code, bool readOk);
void onTagRemoved();
bool readTextRecord(String &out);
int findCard(const String &code);
int findObject(const String &code);
void startObjective(int c);
void handleObject(int o);
bool findPairTag(const String &code, int &pair, bool &isA);
void handlePairTag(int p, bool isA);
void checkTables();

#define PN532_SS 10
Adafruit_PN532 nfc(PN532_SS);   // hardware SPI

// ================== SETTINGS YOU CAN CHANGE ==================

// Sound file numbers: file 1 = 00001.mp3, file 2 = 00002.mp3, etc.

// OBJECTS: tags that complete a checkpoint.
//   code on the tag, sound played when it is the correct next checkpoint
//   (0 = no sound), description
struct ObjectTag { const char* code; uint16_t file; const char* meaning; };
ObjectTag objects[] = {
  { "LM01", 2, "Landmark: swing" },
  { "LM02", 3, "Landmark: playhouse" },
  { "LM03", 4, "Landmark: sandbox" },
};

// CARDS: tags that start an objective.
//   code on the tag, sound that explains the objective, description,
//   then the object codes to scan, IN ORDER (up to MAX_CHECKPOINTS).
const uint8_t MAX_CHECKPOINTS = 8;
struct Card {
  const char* code; uint16_t file; const char* meaning;
  const char* checkpoints[MAX_CHECKPOINTS];
};
Card cards[] = {
  { "CARD01", 1, "Card A", { "LM01", "LM02", "LM03" } },
};

// PAIRS: two tags that must be scanned in order, A first, then B.
//   description, code on tag A, A's sound, code on tag B, B's sound
//   (sound 0 = no sound of its own; the success/error sound then plays at once)
struct TagPair {
  const char* meaning;
  const char* codeA; uint16_t fileA;
  const char* codeB; uint16_t fileB;
};
TagPair pairs[] = {
  { "Pair 1", "PAIR1A",  7, "PAIR1B",  8 },
  { "Pair 2", "PAIR2A",  9, "PAIR2B", 10 },
  { "Pair 3", "PAIR3A", 11, "PAIR3B", 12 },
  { "Pair 4", "PAIR4A", 13, "PAIR4B",  3 },   // B reuses playhouse
  { "Pair 5", "PAIR5A", 14, "PAIR5B",  4 },   // B reuses sandbox
};

const uint16_t SUCCESS_SOUND = 5;  // all checkpoints done in the right order
const uint16_t ERROR_SOUND   = 6;  // wrong object scanned -> everything resets;
                                   // also: pair tags scanned in the wrong order

int  VOLUME = 20;                 // 0 (silent) ... 30 (max)
bool STOP_WHEN_REMOVED = false;   // true  = sound stops when the tag is lifted
                                  // false = sound always plays to the end
                                  // (keep false so objectives/success/error play fully)

// =============================================================

const int OBJECT_COUNT = sizeof(objects) / sizeof(objects[0]);
const int CARD_COUNT   = sizeof(cards)   / sizeof(cards[0]);
const int PAIR_COUNT   = sizeof(pairs)   / sizeof(pairs[0]);

// ---------- Sound module (DY-SV5W) ----------
void sendCommand(uint8_t cmd, uint8_t *data, uint8_t len) {
  uint8_t sum = 0xAA + cmd + len;
  Serial1.write(0xAA); Serial1.write(cmd); Serial1.write(len);
  for (uint8_t i = 0; i < len; i++) { Serial1.write(data[i]); sum += data[i]; }
  Serial1.write(sum);
}
void startFile(uint16_t number) {
  uint8_t data[2] = { (uint8_t)(number >> 8), (uint8_t)(number & 0xFF) };
  sendCommand(0x07, data, 2);
}

// A sound waiting for the current one to finish (0 = nothing waiting)
uint16_t queuedFile = 0;
unsigned long queuedSince = 0;
unsigned long lastStatusCheck = 0;
uint8_t noReplyCount = 0;

// Play a sound now (cancels any sound that was waiting)
void playFile(uint16_t number) {
  queuedFile = 0;
  startFile(number);
}
void stopPlaying() {
  queuedFile = 0;
  sendCommand(0x04, nullptr, 0);
}

// Play a sound as soon as the one playing now has finished
void playAfterCurrent(uint16_t number) {
  queuedFile = number;
  queuedSince = millis();
  lastStatusCheck = queuedSince;
  noReplyCount = 0;
}

// Asks the module whether it is playing: 1 = playing, 0 = not playing, -1 = no answer
int queryPlaying() {
  while (Serial1.available()) Serial1.read();     // throw away old bytes
  sendCommand(0x01, nullptr, 0);                  // "play status?"
  uint8_t buf[5];
  uint8_t n = 0;
  unsigned long start = millis();
  while (millis() - start < 50) {                 // answer: AA 01 01 <state> <sum>
    if (!Serial1.available()) continue;
    uint8_t b = Serial1.read();
    if (n == 0 && b != 0xAA) continue;
    buf[n++] = b;
    if (n == 5) {
      if (buf[1] == 0x01 && buf[2] == 0x01 &&
          (uint8_t)(buf[0] + buf[1] + buf[2] + buf[3]) == buf[4]) {
        return buf[3] == 1 ? 1 : 0;
      }
      n = 0;
    }
  }
  return -1;
}

// Called from loop(): starts the waiting sound once the current one is done
void serviceQueuedSound() {
  if (queuedFile == 0) return;
  unsigned long now = millis();
  if (now - queuedSince < 500) return;            // let the current sound get going
  if (now - lastStatusCheck < 200) return;        // check ~5 times per second
  lastStatusCheck = now;

  int state = queryPlaying();
  if (state == 1) { noReplyCount = 0; return; }   // still playing: keep waiting
  if (state == -1 && ++noReplyCount < 15) return; // no answer: retry for ~3 s
  if (state == -1) Serial.println(F("(sound module not answering, playing next sound anyway)"));

  uint16_t next = queuedFile;
  queuedFile = 0;
  startFile(next);
}
void setVolume(int v) {
  uint8_t data[1] = { (uint8_t)constrain(v, 0, 30) };
  sendCommand(0x13, data, 1);
}

// ---------- Remembering which tag is on the reader ----------
uint8_t currentUid[7];
uint8_t currentUidLength = 0;              // 0 = no tag on the reader
uint8_t missedChecks = 0;
const uint8_t MISSES_BEFORE_REMOVED = 3;   // ~3 empty checks = tag really removed
uint8_t readFailures = 0;
const uint8_t READ_ATTEMPTS = 5;           // tries to read a new tag's code before giving up

bool sameAsCurrent(uint8_t *uid, uint8_t len) {
  if (len != currentUidLength) return false;
  for (uint8_t i = 0; i < len; i++) if (uid[i] != currentUid[i]) return false;
  return true;
}

void setup() {
  Serial.begin(115200);
  Serial1.begin(9600);                     // DY-SV5W
  while (!Serial) { }

  nfc.begin();
  if (!nfc.getFirmwareVersion()) {
    Serial.println(F("PN532 not found. Check: switches (SPI mode), wiring, power."));
    while (1) { }
  }
  nfc.SAMConfig();

  delay(1500);                             // give the sound module time to start
  setVolume(VOLUME);
  checkTables();
  Serial.println(F("Ready. Scan a card to start an objective..."));
}

void loop() {
  uint8_t uid[7];
  uint8_t uidLength;

  serviceQueuedSound();

  bool found = nfc.readPassiveTargetID(PN532_MIFARE_ISO14443A, uid, &uidLength, 100);

  if (!found) {
    if (currentUidLength > 0) {
      missedChecks++;
      if (missedChecks >= MISSES_BEFORE_REMOVED) {
        onTagRemoved();
        currentUidLength = 0;
        missedChecks = 0;
      }
    }
    return;
  }

  missedChecks = 0;
  if (sameAsCurrent(uid, uidLength)) return;     // same tag still there: do nothing

  // New tag: read its code. A read can fail while the tag is still moving or
  // sits right on the antenna, so don't remember the tag yet: the next pass of
  // loop() detects it again and tries once more.
  String code;
  bool readOk = (uidLength == 7) && readTextRecord(code);
  if (!readOk) {
    readFailures++;
    if (readFailures < READ_ATTEMPTS) return;    // try again on the next pass
  } else if (readFailures > 0) {
    Serial.print(F("(read OK after ")); Serial.print(readFailures);
    Serial.println(F(" failed attempt(s))"));
  }
  readFailures = 0;

  if (currentUidLength > 0) onTagRemoved();      // tags swapped very quickly
  memcpy(currentUid, uid, uidLength);
  currentUidLength = uidLength;
  onNewTag(code, readOk);
}

// Runs ONCE when a tag is placed (after its code was read, or all attempts failed)
void onNewTag(const String &code, bool readOk) {
  if (!readOk) {
    Serial.println(F("Tag without a code (empty or not readable)."));
    return;
  }

  int c = findCard(code);
  if (c >= 0) { startObjective(c); return; }

  int o = findObject(code);
  if (o >= 0) { handleObject(o); return; }

  int p; bool isA;
  if (findPairTag(code, p, isA)) { handlePairTag(p, isA); return; }

  Serial.print(F("Unknown code: ")); Serial.println(code);
}

// ---------- Objectives and checkpoints ----------
int activeCard = -1;          // index in cards[], -1 = no objective running
uint8_t nextCheckpoint = 0;   // index of the checkpoint to scan next

int findCard(const String &code) {
  for (int i = 0; i < CARD_COUNT; i++) if (code == cards[i].code) return i;
  return -1;
}

int findObject(const String &code) {
  for (int i = 0; i < OBJECT_COUNT; i++) if (code == objects[i].code) return i;
  return -1;
}

uint8_t checkpointCount(int card) {
  uint8_t n = 0;
  while (n < MAX_CHECKPOINTS && cards[card].checkpoints[n] != nullptr) n++;
  return n;
}

void resetObjective() {
  activeCard = -1;
  nextCheckpoint = 0;
}

void startObjective(int c) {
  activeCard = c;
  nextCheckpoint = 0;
  Serial.print(F("Card ")); Serial.print(cards[c].code);
  Serial.print(F(" = ")); Serial.print(cards[c].meaning);
  Serial.print(F(" -> objective with ")); Serial.print(checkpointCount(c));
  Serial.print(F(" checkpoint(s):"));
  for (uint8_t i = 0; i < checkpointCount(c); i++) {
    Serial.print(' '); Serial.print(cards[c].checkpoints[i]);
  }
  Serial.println();
  playFile(cards[c].file);
  if (checkpointCount(c) == 0) resetObjective();   // nothing to do for this card
}

void handleObject(int o) {
  const char *code = objects[o].code;

  if (activeCard < 0) {
    Serial.print(F("Object ")); Serial.print(code);
    Serial.println(F(" ignored: no objective running. Scan a card first."));
    return;
  }

  const char *const *steps = cards[activeCard].checkpoints;
  uint8_t total = checkpointCount(activeCard);

  // Same object as the checkpoint just completed (lifted and put back): ignore
  if (nextCheckpoint > 0 && strcmp(code, steps[nextCheckpoint - 1]) == 0) {
    Serial.print(F("Object ")); Serial.print(code);
    Serial.println(F(" already done, waiting for the next checkpoint."));
    return;
  }

  if (strcmp(code, steps[nextCheckpoint]) != 0) {
    Serial.print(F("WRONG: scanned ")); Serial.print(code);
    Serial.print(F(", expected ")); Serial.print(steps[nextCheckpoint]);
    Serial.println(F(" -> error sound, everything reset. Scan a card to start again."));
    playFile(ERROR_SOUND);
    resetObjective();
    return;
  }

  nextCheckpoint++;
  Serial.print(F("Checkpoint ")); Serial.print(nextCheckpoint);
  Serial.print('/'); Serial.print(total);
  Serial.print(F(" OK: ")); Serial.print(code);
  Serial.print(F(" = ")); Serial.println(objects[o].meaning);

  if (nextCheckpoint >= total) {
    Serial.println(F("Objective complete! -> checkpoint sound, then success sound"));
    if (objects[o].file != 0) {
      playFile(objects[o].file);
      playAfterCurrent(SUCCESS_SOUND);
    } else {
      playFile(SUCCESS_SOUND);
    }
    resetObjective();
  } else if (objects[o].file != 0) {
    playFile(objects[o].file);
  }
}

// ---------- Pairs (A then B) ----------
int pendingPair  = -1;   // pair whose A was scanned and whose B is awaited, -1 = none
int lastPairDone = -1;   // pair just completed (so putting its B back is ignored)

bool findPairTag(const String &code, int &pair, bool &isA) {
  for (int i = 0; i < PAIR_COUNT; i++) {
    if (code == pairs[i].codeA) { pair = i; isA = true;  return true; }
    if (code == pairs[i].codeB) { pair = i; isA = false; return true; }
  }
  return false;
}

// Plays the tag's own sound, then the cue once that sound has finished
void playTagThenCue(uint16_t tagFile, uint16_t cue) {
  if (tagFile != 0) {
    playFile(tagFile);
    playAfterCurrent(cue);
  } else {
    playFile(cue);
  }
}

void handlePairTag(int p, bool isA) {
  const TagPair &pr = pairs[p];

  if (isA) {
    if (pendingPair == p) {
      Serial.print(F("Pair tag ")); Serial.print(pr.codeA);
      Serial.println(F(" already scanned, waiting for its B tag."));
      return;
    }
    if (pendingPair >= 0) {
      Serial.print(F("(")); Serial.print(pairs[pendingPair].codeA);
      Serial.println(F(" was waiting for its B tag; replaced)"));
    }
    pendingPair  = p;
    lastPairDone = -1;
    Serial.print(F("Pair tag ")); Serial.print(pr.codeA);
    Serial.print(F(" = ")); Serial.print(pr.meaning);
    Serial.print(F(" A -> now scan ")); Serial.println(pr.codeB);
    if (pr.fileA != 0) playFile(pr.fileA);
    return;
  }

  // B tag
  if (pendingPair == p) {
    Serial.print(F("Pair tag ")); Serial.print(pr.codeB);
    Serial.print(F(" = ")); Serial.print(pr.meaning);
    Serial.println(F(" B -> pair complete! B's sound, then success sound"));
    playTagThenCue(pr.fileB, SUCCESS_SOUND);
    pendingPair  = -1;
    lastPairDone = p;
    return;
  }

  if (pendingPair < 0 && lastPairDone == p) {
    Serial.print(F("Pair tag ")); Serial.print(pr.codeB);
    Serial.println(F(" ignored: this pair was just completed."));
    return;
  }

  Serial.print(F("WRONG: pair tag ")); Serial.print(pr.codeB);
  if (pendingPair < 0) {
    Serial.print(F(" scanned before its A tag ")); Serial.print(pr.codeA);
  } else {
    Serial.print(F(" does not belong to ")); Serial.print(pairs[pendingPair].codeA);
  }
  Serial.println(F(" -> B's sound, then error sound. Scan an A tag to start again."));
  playTagThenCue(pr.fileB, ERROR_SOUND);
  pendingPair  = -1;
  lastPairDone = -1;
}

// Prints a warning for every checkpoint that is not in the objects table
// (a typo there would make the objective impossible to complete).
void checkTables() {
  for (int c = 0; c < CARD_COUNT; c++) {
    if (checkpointCount(c) == 0) {
      Serial.print(F("WARNING: card ")); Serial.print(cards[c].code);
      Serial.println(F(" has no checkpoints."));
    }
    for (uint8_t i = 0; i < checkpointCount(c); i++) {
      if (findObject(cards[c].checkpoints[i]) < 0) {
        Serial.print(F("WARNING: card ")); Serial.print(cards[c].code);
        Serial.print(F(" uses checkpoint ")); Serial.print(cards[c].checkpoints[i]);
        Serial.println(F(", which is not in the objects table."));
      }
    }
  }

  // Pair codes must not be used by a card, an object or another pair tag:
  // cards and objects are checked first, so such a pair tag would never be seen.
  for (int p = 0; p < PAIR_COUNT; p++) {
    const char *codes[2] = { pairs[p].codeA, pairs[p].codeB };
    for (uint8_t k = 0; k < 2; k++) {
      String code = codes[k];
      int q; bool isA;
      // findPairTag returns the FIRST tag with this code: if that is not this
      // tag, the code is used twice
      findPairTag(code, q, isA);
      bool clash = findCard(code) >= 0 || findObject(code) >= 0 ||
                   q != p || isA != (k == 0);
      if (clash) {
        Serial.print(F("WARNING: pair tag code ")); Serial.print(code);
        Serial.println(F(" is used more than once."));
      }
    }
  }
}

// Runs ONCE when the tag is removed
void onTagRemoved() {
  Serial.println(F("Tag removed."));
  if (STOP_WHEN_REMOVED) stopPlaying();
}

bool readTextRecord(String &out) {
  uint8_t data[64];
  int n = 0;

  // NTAG user memory starts at page 4; each page is 4 bytes.
  for (uint8_t page = 4; page < 20; page++) {
    uint8_t buf[32];
    if (!nfc.ntag2xx_ReadPage(page, buf)) return false;
    for (int i = 0; i < 4; i++) data[n++] = buf[i];
  }

  // Walk through the TLV blocks until we find the NDEF message (type 0x03)
  int i = 0;
  while (i < n - 1) {
    uint8_t type = data[i];
    if (type == 0x00) { i++; continue; }      // empty block, skip
    if (type == 0xFE) return false;           // end of data
    uint8_t len = data[i + 1];

    if (type == 0x03) {                       // NDEF message found
      int r = i + 2;                          // start of the record
      uint8_t header  = data[r];
      uint8_t typeLen = data[r + 1];
      int p, payloadLen;
      if (header & 0x10) { payloadLen = data[r + 2]; p = r + 3; }  // short record
      else               { payloadLen = data[r + 5]; p = r + 6; }  // long record
      uint8_t idLen = 0;
      if (header & 0x08) { idLen = data[p]; p++; }                 // optional ID length
      uint8_t recType = data[p];
      p += typeLen + idLen;

      if (typeLen != 1 || recType != 'T') return false;            // not a text record

      uint8_t langLen = data[p] & 0x3F;        // e.g. 2 for "en"
      int textStart = p + 1 + langLen;
      int textLen   = payloadLen - 1 - langLen;

      out = "";
      for (int k = 0; k < textLen && textStart + k < n; k++) out += (char)data[textStart + k];
      return true;
    }
    i += 2 + len;                             // skip other blocks (e.g. lock control)
  }
  return false;
}
