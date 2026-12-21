// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// BARC serial bridge, the board's side (protocol 1). Arduino Uno or ESP32-S3.
//
// Lines in the NMEA manner: $FIELDS*HH\n, HH = XOR of the bytes between $ and *.
//   host -> board   $HELLO   $CFG,<pin>,<IN|IN_PULLUP|OUT|PWM|ANALOG>   $SET,<pin>,<value>
//   board -> host   $READY,<board>,1,<analog max>   $IN,<pin>,<value>   $ERR,<text>
// An input goes out on every change (debounced 5 ms) and all of them every
// 50 ms. Every output drops to 0 after 1 s without a line from the host.
// Which pin is what lives on the host (the pin file), not here.

#if defined(ARDUINO_ARCH_ESP32)
  #define BOARD_NAME "esp32s3"
  #define ANALOG_MAX 4095
#else
  #define BOARD_NAME "uno"
  #define ANALOG_MAX 1023
#endif

const uint8_t MAX_PINS = 49;   // pin numbers 0..48, the highest GPIO of the ESP32-S3
// [ms]: between reports of every input; silence from the host before every output
// drops to 0; minimum time between two changes of one input sent.
const unsigned long REPORT_MS = 50, HOST_SILENCE_MS = 1000, DEBOUNCE_MS = 5;

enum Mode : uint8_t { NONE, IN, IN_PULLUP, OUT, PWM, ANALOG };
// State, indexed by pin number:
Mode modes[MAX_PINS];             // what the host configured; NONE until a CFG
int lastValue[MAX_PINS];          // last value sent for an input (raw: 0/1, or ADC counts)
unsigned long changedAt[MAX_PINS];   // [ms] when the last change was sent, for the debounce
char line[64];                    // the line being received from the host
uint8_t len = 0;                  // bytes of `line` so far
unsigned long lastHost = 0, lastReport = 0;   // [ms] of the last valid host line / report
bool hostSeen = false;            // a host line came and the outputs have not dropped since

uint8_t checksum(const char *s) {
  uint8_t c = 0;
  while (*s) c ^= (uint8_t)*s++;
  return c;
}

void send(const char *body) {
  char out[72];
  snprintf(out, sizeof(out), "$%s*%02X\n", body, checksum(body));
  Serial.print(out);
}

// Send the input line for `pin` with `value`.
void sendIn(uint8_t pin, int value) {
  char body[24];
  snprintf(body, sizeof(body), "IN,%u,%d", pin, value);
  send(body);
}

int readPin(uint8_t pin) {
  return modes[pin] == ANALOG ? analogRead(pin) : digitalRead(pin);
}

void writePin(uint8_t pin, int value) {
  if (modes[pin] == PWM) analogWrite(pin, constrain(value, 0, 255));
  else digitalWrite(pin, value ? HIGH : LOW);
}

void allOutputsOff() {
  for (uint8_t p = 0; p < MAX_PINS; p++)
    if (modes[p] == OUT || modes[p] == PWM) writePin(p, 0);
}

// Act on one valid line without its `$` and checksum: HELLO, CFG or SET.
void handle(char *body) {
  char *cmd = strtok(body, ",");
  char *a = strtok(NULL, ",");
  char *b = strtok(NULL, ",");
  if (!cmd) return;
  if (!strcmp(cmd, "HELLO")) {
    allOutputsOff();
    for (uint8_t p = 0; p < MAX_PINS; p++) modes[p] = NONE;
    char ready[40];
    snprintf(ready, sizeof(ready), "READY,%s,1,%d", BOARD_NAME, ANALOG_MAX);
    send(ready);
    return;
  }
  int pin = a ? atoi(a) : -1;
  if (pin < 0 || pin >= MAX_PINS || !b) { send("ERR,bad line"); return; }
  if (!strcmp(cmd, "CFG")) {
    Mode m = !strcmp(b, "IN") ? IN : !strcmp(b, "IN_PULLUP") ? IN_PULLUP :
             !strcmp(b, "OUT") ? OUT : !strcmp(b, "PWM") ? PWM :
             !strcmp(b, "ANALOG") ? ANALOG : NONE;
    if (m == NONE) { send("ERR,bad mode"); return; }
    modes[pin] = m;
    if (m == IN) pinMode(pin, INPUT);
    else if (m == IN_PULLUP) pinMode(pin, INPUT_PULLUP);
    else if (m == OUT || m == PWM) { pinMode(pin, OUTPUT); writePin(pin, 0); }
    lastValue[pin] = m == ANALOG || m == IN || m == IN_PULLUP ? readPin(pin) : 0;
  } else if (!strcmp(cmd, "SET")) {
    if (modes[pin] != OUT && modes[pin] != PWM) { send("ERR,not an output"); return; }
    writePin(pin, atoi(b));
  } else {
    send("ERR,unknown command");
  }
}

// Read what the host sent; every whole line with a good checksum goes to handle().
void readHost() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c != '\n') {
      if (len < sizeof(line) - 1) line[len++] = c;
      continue;
    }
    line[len] = 0;
    len = 0;
    char *star = strrchr(line, '*');
    if (line[0] != '$' || !star) continue;
    *star = 0;
    if (strtol(star + 1, NULL, 16) != checksum(line + 1)) continue;  // noise: dropped
    lastHost = millis();
    hostSeen = true;
    handle(line + 1);
  }
}

void setup() {
  Serial.begin(115200);
  for (uint8_t p = 0; p < MAX_PINS; p++) modes[p] = NONE;
}

// One pass: host lines, the host-silence check, then every configured input.
void loop() {
  readHost();
  unsigned long now = millis();
  if (hostSeen && now - lastHost > HOST_SILENCE_MS) { allOutputsOff(); hostSeen = false; }
  bool report = now - lastReport >= REPORT_MS;
  if (report) lastReport = now;
  for (uint8_t p = 0; p < MAX_PINS; p++) {
    Mode m = modes[p];
    if (m != IN && m != IN_PULLUP && m != ANALOG) continue;
    int v = readPin(p);
    // An analog input counts as changed only when it moved more than 1 % of its full
    // scale: the ADC's noise would otherwise flood the cable. A digital one, on any change.
    bool changed = m == ANALOG ? abs(v - lastValue[p]) > ANALOG_MAX / 100 : v != lastValue[p];
    if (changed && now - changedAt[p] >= DEBOUNCE_MS) {
      changedAt[p] = now;
      lastValue[p] = v;
      sendIn(p, v);
    } else if (report) {
      sendIn(p, lastValue[p]);
    }
  }
}
