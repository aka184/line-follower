#include <EEPROM.h>   // STM32duino flash emulation

//-------- IR pins (left -> right) --------
const uint32_t irPin[9] = {PA0, PA6, PA1, PA7, PA2, PB0, PA3, PB1, PA4};

//-------- Motor pins --------
#define ml1 PB7
#define ml2 PB6
#define mr1 PB9
#define mr2 PB8

HardwareSerial BTSerial(PA10, PA9);   // HC-05 (RX, TX)

// Your original steering showed motor_drive()'s first argument acts on the
// physical RIGHT side. Send "k": the robot must spin RIGHT. If not, set false.
const bool SWAP_MOTORS = true;

//-------- Settings (saved to flash) --------
struct Settings {
  uint32_t magic;
  float Kp, Ki, Kd;
  int base_speed, min_speed, max_speed, turn_speed;
  int advanceMs;     // sensor bar -> wheel axle travel time
  int gapMs;         // longest gap in a dashed line
  int finishMs;      // wide black longer than this = finish box
  uint8_t mode;      // 0 line follow, 1 maze explore, 2 maze replay
  uint8_t rightHand; // 0 = left-hand rule (LSRB), 1 = right-hand (RSLB)
  uint8_t lineColor; // 0 black line, 1 white line, 2 auto
  int calMin[9], calMax[9];
  char path[100];
  int pathLen;
};
Settings cfg;
const uint32_t MAGIC = 0x4C465202;

//-------- State --------
const float sensorPos[9] = {-60, -45, -30, -15, 0, 15, 30, 45, 60};
int raw[9], val[9];          // val: 0 = background, 1000 = line
bool on[9];
int onCount = 0, clusters = 0;
float pos = 0, lastPos = 0, previousError = 0, I = 0;
bool running = false, inverted = false, telemetry = false;
int replayIndex = 0;
uint8_t junctionHits = 0, lostHits = 0, forkHits = 0, invertHits = 0;
String btBuffer = "";

void handleBluetooth();

//================ MOTORS ================
void motor_drive(int left, int right) {
  left = constrain(left, -255, 255);
  right = constrain(right, -255, 255);
  analogWrite(ml2, left > 0 ? left : 0);
  analogWrite(ml1, left < 0 ? -left : 0);
  analogWrite(mr2, right > 0 ? right : 0);
  analogWrite(mr1, right < 0 ? -right : 0);
}

// left/right here mean the PHYSICAL wheels
void drive(int left, int right) {
  if (SWAP_MOTORS) motor_drive(right, left);
  else motor_drive(left, right);
}

// both inputs HIGH = short brake
void brake() {
  analogWrite(ml1, 255); analogWrite(ml2, 255);
  analogWrite(mr1, 255); analogWrite(mr2, 255);
}

void stopRobot(const char *why) {
  running = false;
  brake();
  BTSerial.println(why);
}

//================ SENSORS ================
void readRaw() {
  for (int i = 0; i < 9; i++) raw[i] = analogRead(irPin[i]);
}

void readSensors() {
  readRaw();
  for (int i = 0; i < 9; i++) {
    int range = max(cfg.calMax[i] - cfg.calMin[i], 1);
    // black reads LOW on your sensors, so darkness = 1000
    int dark = constrain((long)(cfg.calMax[i] - raw[i]) * 1000 / range, 0L, 1000L);
    bool white = cfg.lineColor == 1 || (cfg.lineColor == 2 && inverted);
    val[i] = white ? 1000 - dark : dark;
  }

  float sum = 0, total = 0;
  onCount = 0;
  clusters = 0;
  for (int i = 0; i < 9; i++) {
    on[i] = val[i] > 500;
    if (on[i]) {
      onCount++;
      if (i == 0 || !on[i - 1]) clusters++;
    }
    if (val[i] > 200) {
      sum += val[i] * sensorPos[i];
      total += val[i];
    }
  }
  if (onCount > 0 && total > 0) pos = sum / total;   // + means line is right
}

// Auto black/white: both edges "line" with a thin gap inside = colours swapped
void checkInversion() {
  if (cfg.lineColor != 2) return;
  bool swapped = on[0] && on[8] && clusters == 2 && onCount >= 6;
  invertHits = swapped ? invertHits + 1 : 0;
  if (invertHits >= 10) {
    inverted = !inverted;
    invertHits = 0;
    readSensors();
  }
}

bool centreOnLine() { return on[3] || on[4] || on[5]; }
bool leftBranch()   { return on[0] && on[1]; }
bool rightBranch()  { return on[7] && on[8]; }

// Wait while still listening for "h". Returns false if stopped.
bool hold(int ms) {
  uint32_t t = millis();
  while (millis() - t < (uint32_t)ms) {
    handleBluetooth();
    if (!running) return false;
  }
  return true;
}

//================ CALIBRATION ================
void calibrate() {
  int lo[9], hi[9];
  for (int i = 0; i < 9; i++) { lo[i] = 4095; hi[i] = 0; }
  running = true;
  BTSerial.println("Calibrating...");

  const int dir[3] = {1, -1, 1};
  const int dur[3] = {200, 400, 200};
  for (int step = 0; step < 3 && running; step++) {
    drive(dir[step] * cfg.turn_speed, -dir[step] * cfg.turn_speed);
    uint32_t t = millis();
    while (running && millis() - t < (uint32_t)dur[step]) {
      readRaw();
      for (int i = 0; i < 9; i++) {
        lo[i] = min(lo[i], raw[i]);
        hi[i] = max(hi[i], raw[i]);
      }
      handleBluetooth();
    }
  }
  if (!running) return;
  stopRobot("Calibration finished");

  for (int i = 0; i < 9; i++) {
    if (hi[i] - lo[i] < 300) {
      BTSerial.print("Weak sensor "); BTSerial.print(i + 1);
      BTSerial.println(" - calibration rejected");
      return;
    }
  }
  for (int i = 0; i < 9; i++) { cfg.calMin[i] = lo[i]; cfg.calMax[i] = hi[i]; }
  BTSerial.println("OK. Send v to save.");
}

//================ PATH (maze) ================
int angleOf(char c) { return c == 'R' ? 90 : c == 'B' ? 180 : c == 'L' ? 270 : 0; }

void addToPath(char move) {
  if (cfg.pathLen >= 99) { stopRobot("Path memory full"); return; }
  cfg.path[cfg.pathLen++] = move;
  // Replace every "x B y" with the single equivalent turn
  while (cfg.pathLen >= 3 && cfg.path[cfg.pathLen - 2] == 'B') {
    int a = 0;
    for (int i = 1; i <= 3; i++) a += angleOf(cfg.path[cfg.pathLen - i]);
    a %= 360;
    cfg.pathLen -= 2;
    cfg.path[cfg.pathLen - 1] = a == 90 ? 'R' : a == 180 ? 'B' : a == 270 ? 'L' : 'S';
  }
  cfg.path[cfg.pathLen] = '\0';
}

char chooseTurn(bool L, bool S, bool R) {
  int options = L + S + R;
  if (options == 1) return L ? 'L' : S ? 'S' : 'R';   // plain corner

  if (cfg.mode == 2 && replayIndex < cfg.pathLen) return cfg.path[replayIndex++];

  char move;
  if (cfg.mode == 0) move = S ? 'S' : (cfg.rightHand ? (R ? 'R' : 'L') : (L ? 'L' : 'R'));
  else if (cfg.rightHand) move = R ? 'R' : S ? 'S' : 'L';
  else move = L ? 'L' : S ? 'S' : 'R';

  if (cfg.mode == 1) addToPath(move);
  return move;
}

//================ TURNS ================
void pivot(int dir, int blankMs) {       // dir: +1 right, -1 left
  brake();
  if (!hold(30)) return;
  drive(dir * cfg.turn_speed, -dir * cfg.turn_speed);
  if (!hold(blankMs)) return;            // leave the old line first
  uint32_t t = millis();
  while (running) {
    readSensors();
    if (dir > 0 ? (on[4] || on[5]) : (on[3] || on[4])) break;
    if (millis() - t > 2500) { stopRobot("Turn timeout"); return; }
    handleBluetooth();
  }
  if (running) brake();
  previousError = 0;
  I = 0;
  lastPos = 0;
}

void handleJunction() {
  bool L = leftBranch(), R = rightBranch();   // keep what triggered us
  uint32_t t = millis();
  drive(cfg.base_speed, cfg.base_speed);

  // Roll across the junction and remember which sides had a branch
  do {
    readSensors();
    L |= leftBranch();
    R |= rightBranch();
    if (millis() - t > (uint32_t)cfg.finishMs) {
      if (leftBranch() && rightBranch()) { stopRobot("FINISH reached"); return; }
      break;
    }
    handleBluetooth();
    if (!running) return;
  } while (leftBranch() || rightBranch());

  if (!hold(20)) return;
  readSensors();
  bool S = centreOnLine();
  if (!L && !R) return;

  const char *name = (L && R) ? (S ? "Cross" : "T") :
                     L ? (S ? "Left+Straight" : "Left 90") :
                         (S ? "Right+Straight" : "Right 90");
  char move = chooseTurn(L, S, R);
  BTSerial.print(name); BTSerial.print(" -> "); BTSerial.println(move);
  if (!running || move == 'S') return;

  if (!hold(cfg.advanceMs)) return;      // put wheels on the junction
  pivot(move == 'L' ? -1 : 1, move == 'B' ? 250 : 120);
}

// Y fork: two separate lines ahead
void handleFork() {
  char move = chooseTurn(true, false, true);
  BTSerial.print("Fork -> "); BTSerial.println(move);
  if (!running) return;
  int dir = (move == 'R') ? 1 : -1;
  drive(cfg.base_speed + dir * 45, cfg.base_speed - dir * 45);
  hold(180);
  lastPos = dir * 20;
}

// Sharp/acute turn, dashed-line gap, or dead end
void handleLineLost() {
  if (abs(lastPos) > 20) {
    pivot(lastPos > 0 ? 1 : -1, 0);
    return;
  }
  drive(cfg.base_speed, cfg.base_speed);
  uint32_t t = millis();
  while (millis() - t < (uint32_t)cfg.gapMs) {
    readSensors();
    if (onCount > 0) return;             // it was only a gap
    handleBluetooth();
    if (!running) return;
  }
  BTSerial.println("Dead end -> U-turn");
  brake();                               // back up to where the line ended
  if (!hold(30)) return;
  drive(-cfg.base_speed, -cfg.base_speed);
  if (!hold(cfg.gapMs)) return;
  if (cfg.mode == 1) addToPath('B');
  if (running) pivot(1, 200);
}

//================ PID ================
void followLine() {
  float error = pos;
  I = constrain(I + error, -3000.0f, 3000.0f);   // anti-windup
  float D = error - previousError;
  previousError = error;
  float turn = (cfg.Kp * error + cfg.Ki * I / 10.0f + cfg.Kd * D) / 10.0f;

  // faster when centred, slower in curves
  int speed = cfg.base_speed;
  if (abs(error) < 8) speed = cfg.base_speed * 1.25;
  else if (abs(error) > 30) speed = cfg.base_speed * 0.8;

  int l = constrain((int)(speed + turn), -cfg.max_speed, cfg.max_speed);
  int r = constrain((int)(speed - turn), -cfg.max_speed, cfg.max_speed);
  if (l > 0 && l < cfg.min_speed) l = cfg.min_speed;
  if (r > 0 && r < cfg.min_speed) r = cfg.min_speed;
  drive(l, r);
  lastPos = pos;
}

//================ FLASH ================
void defaults() {
  memset(&cfg, 0, sizeof(cfg));
  cfg.magic = MAGIC;
  cfg.Kp = 14; cfg.Ki = 0; cfg.Kd = 80;
  cfg.base_speed = 80; cfg.min_speed = 50; cfg.max_speed = 255; cfg.turn_speed = 90;
  cfg.advanceMs = 60; cfg.gapMs = 120; cfg.finishMs = 150;
  cfg.lineColor = 0;
  for (int i = 0; i < 9; i++) { cfg.calMin[i] = 500; cfg.calMax[i] = 4095; }
}

void saveSettings() {
  uint8_t *p = (uint8_t *)&cfg;
  eeprom_buffer_fill();
  for (size_t i = 0; i < sizeof(cfg); i++) eeprom_buffered_write_byte(i, p[i]);
  eeprom_buffer_flush();                  // one flash write only
  BTSerial.println("Saved");
}

void loadSettings() {
  uint8_t *p = (uint8_t *)&cfg;
  eeprom_buffer_fill();
  for (size_t i = 0; i < sizeof(cfg); i++) p[i] = eeprom_buffered_read_byte(i);
  if (cfg.magic != MAGIC) defaults();
}

//================ BLUETOOTH ================
void printParams() {
  BTSerial.print("Kp="); BTSerial.print(cfg.Kp);
  BTSerial.print(" Ki="); BTSerial.print(cfg.Ki);
  BTSerial.print(" Kd="); BTSerial.print(cfg.Kd);
  BTSerial.print(" s="); BTSerial.print(cfg.base_speed);
  BTSerial.print(" n="); BTSerial.print(cfg.min_speed);
  BTSerial.print(" x="); BTSerial.print(cfg.max_speed);
  BTSerial.print(" u="); BTSerial.print(cfg.turn_speed);
  BTSerial.print(" a="); BTSerial.print(cfg.advanceMs);
  BTSerial.print(" t="); BTSerial.print(cfg.gapMs);
  BTSerial.print(" f="); BTSerial.print(cfg.finishMs);
  BTSerial.print(" mode="); BTSerial.print(cfg.mode);
  BTSerial.print(" hand="); BTSerial.print(cfg.rightHand);
  BTSerial.print(" colour="); BTSerial.println(cfg.lineColor);
}

void processCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;
  char type = tolower(cmd.charAt(0));
  float v = cmd.substring(1).toFloat();

  if (type == 'h') { stopRobot("Halted"); return; }
  // while running only live tuning is allowed
  if (running && strchr("gcvzkm", type)) { BTSerial.println("Send h first"); return; }

  switch (type) {
    case 'g':
      running = true; replayIndex = 0;
      I = 0; previousError = 0; lastPos = 0; inverted = false;
      if (cfg.mode == 1) { cfg.pathLen = 0; cfg.path[0] = '\0'; }
      BTSerial.println("GO");
      break;
    case 'c': calibrate(); break;
    case 'v': saveSettings(); break;
    case 'z': defaults(); BTSerial.println("Defaults restored"); break;
    case 'k':
      drive(cfg.turn_speed, -cfg.turn_speed); delay(300); drive(0, 0);
      break;
    case 'p': cfg.Kp = v; break;
    case 'i': cfg.Ki = v; I = 0; break;
    case 'd': cfg.Kd = v; break;
    case 's': cfg.base_speed = constrain((int)v, 0, 255); break;
    case 'n': cfg.min_speed = constrain((int)v, 0, 255); break;
    case 'x': cfg.max_speed = constrain((int)v, 0, 255); break;
    case 'u': cfg.turn_speed = constrain((int)v, 0, 255); break;
    case 'a': cfg.advanceMs = constrain((int)v, 0, 1000); break;
    case 't': cfg.gapMs = constrain((int)v, 0, 1000); break;
    case 'f': cfg.finishMs = constrain((int)v, 0, 1000); break;
    case 'm': cfg.mode = constrain((int)v, 0, 2); break;
    case 'r': cfg.rightHand = v != 0; break;
    case 'w': cfg.lineColor = constrain((int)v, 0, 2); inverted = false; break;
    case 'q': BTSerial.print("Path: "); BTSerial.println(cfg.path); break;
    case 'y': telemetry = !telemetry; break;
    case '?': printParams(); break;
    default: BTSerial.println("Unknown command"); return;
  }
  if (strchr("pidsnxuatfmrw", type)) {
    if (running) BTSerial.println("OK");  // a long reply would stall the loop
    else printParams();
  }
}

void handleBluetooth() {
  while (BTSerial.available()) {
    char c = BTSerial.read();
    if (c == '\n' || c == '\r') {
      String cmd = btBuffer;
      btBuffer = "";
      processCommand(cmd);
    } else if (btBuffer.length() < 20) {
      btBuffer += c;
    }
  }
}

void sendTelemetry() {
  static uint32_t last = 0;
  if (!telemetry || millis() - last < 300) return;
  last = millis();
  for (int i = 0; i < 9; i++) { BTSerial.print(val[i]); BTSerial.print(' '); }
  BTSerial.print("pos="); BTSerial.println(pos);
}

//================ MAIN ================
void setup() {
  pinMode(ml1, OUTPUT); pinMode(ml2, OUTPUT);
  pinMode(mr1, OUTPUT); pinMode(mr2, OUTPUT);
  analogReadResolution(12);
  analogWriteFrequency(20000);
  for (int i = 0; i < 9; i++) pinMode(irPin[i], INPUT_ANALOG);
  drive(0, 0);
  BTSerial.begin(9600);
  loadSettings();
  BTSerial.println("Ready. c=calibrate g=go h=halt ?=settings");
}

void loop() {
  handleBluetooth();

  static uint32_t lastRun = 0;
  if (micros() - lastRun < 2000) return;   // fixed 500 Hz loop
  lastRun = micros();

  readSensors();
  sendTelemetry();
  if (!running) return;
  checkInversion();

  junctionHits = (leftBranch() || rightBranch()) ? junctionHits + 1 : 0;
  lostHits = (onCount == 0) ? lostHits + 1 : 0;
  forkHits = (clusters == 2 && onCount >= 2 && !on[4]) ? forkHits + 1 : 0;

  // while inversion is being confirmed, do not treat it as a junction
  if (junctionHits >= 3 && invertHits == 0) { junctionHits = 0; handleJunction(); }
  else if (lostHits >= 5) { lostHits = 0; handleLineLost(); }
  else if (forkHits >= 8 && invertHits == 0) { forkHits = 0; handleFork(); }
  else if (onCount > 0) followLine();
}
