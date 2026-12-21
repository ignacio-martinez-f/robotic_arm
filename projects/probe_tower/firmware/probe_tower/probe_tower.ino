// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// probe_tower.ino - the probe tower's three limit switches, to BARC over USB.
//
// Boards: Arduino Uno, ESP32-S3 and the classic ESP32 (the same sketch; the
// board is chosen at compile time). Protocol v1, in docs/en/probe_tower.md,
// "Serial protocol":
//   BARC-PROBE <version> <board> <inputs>*HH   at boot and on "?"
//   E <seq> <mask> <t_us>*HH                   an input changed
//   S <seq> <mask> <t_us>*HH                   the state, every HEARTBEAT_MS
// mask = the raw level of each input (bit 0 = X, 1 = Y, 2 = Z; 1 = high).
// The sketch only reports levels: which level means "pressed" is the
// node's parameter (active_level), so the wiring of the module (NO or NC)
// does not need a new sketch.
//
// Wiring (the module's XH connector: VCC, GND, SIG):
//   Uno      X -> D2, Y -> D3, Z -> D4; modules at 5 V.
//   ESP32-S3 X -> GPIO4, Y -> GPIO5, Z -> GPIO6; modules at 3V3 (NEVER
//            5 V: the S3's pins are not 5 V tolerant).
//   ESP32    X -> GPIO18, Y -> GPIO19, Z -> GPIO21 (the classic ESP32, e.g.
//            a DevKit with a CP2102). Its pins are not 5 V tolerant either:
//            modules at 3V3, or at 5 V only on a carrier board whose SIG
//            line measures 3.3 V or less with the switch released.
// Inputs with the internal pull-up: an unplugged switch reads high.
//
// ESP32-S3: Tools > "USB CDC On Boot: Enabled" so that Serial is the
// native USB port (the one /dev/serial/by-id names).
//
// Debounce on the leading edge: the first change is reported at once (that
// instant is what the arm's capture uses), then the input is ignored for
// DEBOUNCE_US so the contact's bounces do not count.
//
// Each pass of loop(), in order:
//   1. read every input; a change (after DEBOUNCE_US) updates its level;
//   2. if any changed, count it in seq and send an E line;
//   3. if the host sent "?", send the hello line again;
//   4. every HEARTBEAT_MS, send an S line with the state.

#include <Arduino.h>

#if defined(ARDUINO_ARCH_ESP32) && defined(CONFIG_IDF_TARGET_ESP32S3)
static const char BOARD[] = "esp32s3";
static const uint8_t PINS[] = {4, 5, 6};
#elif defined(ARDUINO_ARCH_ESP32) && defined(CONFIG_IDF_TARGET_ESP32)
static const char BOARD[] = "esp32";
static const uint8_t PINS[] = {18, 19, 21};
#elif defined(ARDUINO_AVR_UNO)
static const char BOARD[] = "uno";
static const uint8_t PINS[] = {2, 3, 4};
#else
#error "probe_tower: Arduino Uno, ESP32-S3 or ESP32 only"
#endif

static const uint8_t VERSION = 1;
static const uint8_t N = sizeof(PINS) / sizeof(PINS[0]);
static const uint32_t DEBOUNCE_US = 5000;    // [us] input ignored after a change
static const uint32_t HEARTBEAT_MS = 50;     // [ms] period of the S line
static const unsigned long BAUD = 115200;   // the Uno's; the S3's USB ignores it

static uint8_t level[N];
static uint32_t changedAt[N];
static uint16_t seq = 0;
static uint32_t lastBeat = 0;

// Sends `body` closed by "*HH", the XOR checksum of its bytes in hex.
static void sendLine(const char *body) {
  uint8_t c = 0;
  for (const char *p = body; *p; ++p) c ^= (uint8_t)*p;
  char out[48];
  snprintf(out, sizeof(out), "%s*%02X\n", body, c);
  Serial.print(out);
}

// The input levels as a bit mask, bit i = input i (1 = high).
static uint8_t mask() {
  uint8_t m = 0;
  for (uint8_t i = 0; i < N; ++i)
    if (level[i]) m |= (uint8_t)(1u << i);
  return m;
}

// Sends the hello line: protocol version, board name, number of inputs.
static void hello() {
  char b[40];
  snprintf(b, sizeof(b), "BARC-PROBE %u %s %u", (unsigned)VERSION, BOARD, (unsigned)N);
  sendLine(b);
}

// Sends an E or S line with seq, the mask and the time `t` [us].
static void report(char kind, uint32_t t) {
  char b[40];
  snprintf(b, sizeof(b), "%c %u %u %lu", kind, (unsigned)seq, (unsigned)mask(),
           (unsigned long)t);
  sendLine(b);
}

void setup() {
  Serial.begin(BAUD);
  uint32_t now = micros();
  for (uint8_t i = 0; i < N; ++i) {
    pinMode(PINS[i], INPUT_PULLUP);
    level[i] = digitalRead(PINS[i]) == HIGH;
    changedAt[i] = now - DEBOUNCE_US;
  }
  hello();
}

void loop() {
  uint32_t now = micros();
  bool changed = false;
  for (uint8_t i = 0; i < N; ++i) {
    uint8_t r = digitalRead(PINS[i]) == HIGH;
    if (r != level[i] && (uint32_t)(now - changedAt[i]) >= DEBOUNCE_US) {
      level[i] = r;
      changedAt[i] = now;
      changed = true;
    }
  }
  if (changed) {
    ++seq;
    report('E', now);
  }
  while (Serial.available() > 0) {
    if (Serial.read() == '?') hello();
  }
  uint32_t ms = millis();
  if ((uint32_t)(ms - lastBeat) >= HEARTBEAT_MS) {
    lastBeat = ms;
    report('S', now);
  }
}
