// SPDX-License-Identifier: GPL-3.0-or-later
/*
Moves one servo slowly and weakly, to check it after it was built into the hand. Several servos may be
connected: only the chosen one moves, STOP switches off all of them.
Works before the servo has its ID. Controlled over Wi-Fi (see remote.h) with the dashboard or
tools/hand_monitor.py.

Nothing moves until a command arrives. While a servo moves, ANY input stops it. It also
stops by itself when it is blocked, draws too much current, does not answer or when the
link to the computer is lost. After every movement the torque is switched off.

Remove the spool and the tendon first: the program does not know the limits of a finger.
*/
#include <SCServo.h>
#include "remote.h"

#define S_RXD 18
#define S_TXD 19

const int BROADCAST_ID = 0xFE;
const int ID_MAX = 20;                // IDs searched by SCAN
const int HAND_ID_MAX = 6;            // IDs that the ID command may assign
const int MIN_SPEED = 5;              // deg/s; slower looks like a blocked servo
const int MAX_SPEED = 180;
const int MIN_ACCELERATION = 10;      // x 100 steps/s^2
const int DEFAULT_STEP_DEG = 10;
const int MAX_STEP_DEG = 45;
const int MAX_SWEEP_DEG = 120;  // a finger needs about 205 deg in total
const int MIN_FORCE = 5;              // percent of the full torque
const int MAX_FORCE = 30;
const int POS_MIN = 20;               // stay away from the jump between 4095 and 0
const int POS_MAX = 4075;
const int POS_CENTER = 2048;
const int POS_TOLERANCE = 8;
const int CURRENT_LIMIT = 77;         // x 6.5 mA = 500 mA
const unsigned long STALL_MS = 400;   // blocked = less than STALL_STEPS in this time
const int STALL_STEPS = 10;

SMS_STS st;
Remote remote;
int servoId = -1;             // the chosen servo
bool present[ID_MAX + 1];     // answered the last search
int forcePercent = 10;
int speedDeg = 10;    // deg/s
bool logData = Remote::LOG_AT_START;
int peakCurrent = 0;  // of the last movement, x 6.5 mA

int degToSteps(int deg) {
  return deg * 4096 / 360;
}

/// Present position, up to 3 tries; -1 if the servo does not answer.
int readPosition(int id) {
  for (int tries = 0; tries < 3; tries++) {
    int pos = st.ReadPos(id);
    if (pos >= 0) return pos;
  }
  return -1;
}

int readPosition() {
  return readPosition(servoId);
}

/// Torque off, read back. The gearbox still holds the servo in place.
bool release(int id) {
  for (int tries = 0; tries < 5; tries++) {
    st.EnableTorque(id, 0);
    if (st.readByte(id, SMS_STS_TORQUE_ENABLE) == 0) return true;
  }
  remote.printf("!! Could not switch off the torque of servo %d: PULL THE 12 V PLUG\n", id);
  return false;
}

bool release() {
  return release(servoId);
}

/// Torque off for every servo: first one message to all, then each known one is checked.
void releaseAll() {
  st.EnableTorque(BROADCAST_ID, 0);
  int count = 0;
  bool ok = true;
  for (int id = 0; id <= ID_MAX; id++) {
    if (!present[id]) continue;
    count++;
    ok = release(id) && ok;
  }
  if (count == 0) remote.println("Torque off sent, but no servo is known: use SCAN");
  else if (ok) remote.printf("OK, torque off (%d servos)\n", count);
}

/// For programs: the servos that answer.
void printPresent() {
  char text[80] = "SERVOS";
  for (int id = 0; id <= ID_MAX; id++)
    if (present[id]) snprintf(text + strlen(text), sizeof(text) - strlen(text), " %d", id);
  remote.println(text);
}

/// Searches the bus. Chooses the servo if there is exactly one, otherwise keeps the choice.
int scan() {
  int count = 0;
  int found = -1;
  for (int id = 0; id <= ID_MAX; id++) {
    present[id] = st.Ping(id) == id || st.Ping(id) == id;
    if (!present[id]) continue;
    remote.printf("Found servo with ID %d\n", id);
    found = id;
    count++;
  }
  if (count == 1) servoId = found;
  else if (servoId >= 0 && !present[servoId]) servoId = -1;
  if (count == 0) remote.println("No servo found: check the cable and the 12 V supply");
  if (count > 1 && servoId < 0) remote.println("More than one servo: choose with SERVO <id>");
  printPresent();
  return count;
}

bool servoReady() {
  if (servoId >= 0 && st.Ping(servoId) == servoId) return true;
  int before = servoId;
  scan();
  if (before >= 0 && servoId >= 0) {  // never move another servo than the one that was chosen
    remote.printf("Servo %d does not answer, now servo %d is chosen. Send the command again.\n", before, servoId);
    return false;
  }
  return servoId >= 0;
}

int toMilliamps(int current) {
  return current * 13 / 2;
}

/// LOG ON: one line every 100 ms during a movement, slower at rest.
void logValues(int id, int pos, int current, bool moving) {
  remote.printf("DATA id=%d pos=%d mA=%d load=%d C=%d V=%.1f force=%d speed=%d moving=%d chosen=%d\n", id, pos, toMilliamps(current),
                abs(st.ReadLoad(id)), st.ReadTemper(id), st.ReadVoltage(id) / 10.0, forcePercent, speedDeg, moving,
                id == servoId);
}

/// Why a running movement has to stop now, nullptr if everything is fine.
const char *stopReason(int pos) {
  if (remote.available()) return "STOPPED by you";
  if (!remote.hasClient()) return "STOPPED: link lost";
  if (pos < 0) return "STOPPED: servo does not answer";
  int current = abs(st.ReadCurrent(servoId));
  peakCurrent = max(peakCurrent, current);
  static unsigned long lastLog = 0;
  if (logData && millis() - lastLog >= 100) {
    lastLog = millis();
    logValues(servoId, pos, current, true);
  }
  if (current >= CURRENT_LIMIT) return "STOPPED: too much current";
  return nullptr;
}

/// Moves to a position and watches the servo. Returns true if it got there. Torque is off afterwards.
bool moveTo(int target) {
  if (target < POS_MIN || target > POS_MAX) {
    remote.println("Too close to the end of the position range: go the other way, or send CENTER to put the middle here");
    return false;
  }
  // The limit is lost when the servo loses power, so it is written and checked before every movement.
  const int limit = forcePercent * 10;
  st.writeWord(servoId, SMS_STS_TORQUE_LIMIT_L, limit);
  if (st.readWord(servoId, SMS_STS_TORQUE_LIMIT_L) != limit) {
    remote.println("Not moved: could not set the force limit");
    return false;
  }

  peakCurrent = 0;
  int checkPos = readPosition();
  const char *reason = stopReason(checkPos);
  if (!reason) {
    const int speed = degToSteps(speedDeg);
    const int acceleration = max(MIN_ACCELERATION, speed / 25);  // full speed after about 0.25 s
    st.WritePosEx(servoId, target, speed, acceleration);
    unsigned long checkTime = millis();
    while (true) {
      delay(10);
      int pos = readPosition();
      reason = stopReason(pos);
      if (reason || abs(pos - target) <= POS_TOLERANCE) break;
      if (millis() - checkTime >= STALL_MS) {
        if (abs(pos - checkPos) < STALL_STEPS) {
          reason = "STOPPED: BLOCKED or too little force";
          break;
        }
        checkPos = pos;
        checkTime = millis();
      }
    }
  }
  release();
  remote.printf("Highest current %d mA\n", toMilliamps(peakCurrent));
  if (reason) {
    remote.println(reason);
    releaseAll();
    remote.dropInput();
  }
  return !reason;
}

void printState() {
  int pos = readPosition();
  if (pos < 0) {
    remote.println("Servo does not answer");
    return;
  }
  remote.printf("Servo %d: position %d (%d deg from the middle), %d C, %.1f V, force %d %%\n", servoId, pos,
                  (pos - POS_CENTER) * 360 / 4096, st.ReadTemper(servoId), st.ReadVoltage(servoId) / 10.0, forcePercent);
}

void step(int deg) {
  int pos = readPosition();
  if (pos < 0) {
    remote.println("Servo does not answer");
    return;
  }
  remote.printf("Moving %+d deg, any input stops\n", deg);
  moveTo(pos + degToSteps(deg));
  printState();
}

/// Slowly to one side, to the other side and back to the start.
void sweep(int deg) {
  int start = readPosition();
  int width = degToSteps(deg);
  if (start < 0 || start - width < POS_MIN || start + width > POS_MAX) {
    remote.println("Not enough position range here: send CENTER first");
    return;
  }
  remote.printf("Moving %d deg to both sides, any input stops\n", deg);
  if (moveTo(start + width) && moveTo(start - width) && moveTo(start)) remote.println("OK, moved freely");
  printState();
}

/// Makes the present position the middle (2048) of the range. Does not move the servo.
void setCenter() {
  if (!release()) return;
  st.CalibrationOfs(servoId);
  delay(500);
  release();  // the old goal must not be followed
  int pos = readPosition();
  bool ok = pos >= 0 && abs(pos - POS_CENTER) <= POS_TOLERANCE;
  remote.println(ok ? "OK, this position is now the middle" : "FAILED to set the middle");
}

void setId(int newId) {
  if (scan() != 1) {
    remote.println("FAILED: connect only the servo that gets the ID");
    return;
  }
  if (newId == servoId) {
    remote.println("The servo already has this ID");
    return;
  }
  st.unLockEprom(servoId);
  st.writeByte(servoId, SMS_STS_ID, newId);
  st.LockEprom(newId);
  delay(100);
  if (st.Ping(newId) == newId) {
    present[servoId] = false;
    present[newId] = true;
    servoId = newId;
    remote.printf("OK, the servo now has ID %d\n", newId);
    printPresent();
  } else {
    remote.println("FAILED to set the ID");
    servoId = -1;
  }
}

void printHelp() {
  remote.println("+ or -        move 10 deg (+20, -5: other angles up to 45)");
  remote.println("SWEEP 30      30 deg to both sides and back (up to 120)");
  remote.println("FORCE 10      force in percent, 5 to 30");
  remote.println("SPEED 10      speed in degrees per second, 5 to 180");
  remote.println("INFO          position, temperature, voltage");
  remote.println("CENTER        make this position the middle, does not move");
  remote.println("ID 6          give the servo a new ID, 1 to 6");
  remote.println("SCAN, SERVO 3 search, choose a servo");
  remote.println("LOG ON        measured values, also at rest (LOG OFF)");
  remote.println("STOP          torque off, all servos. While one moves, ANY input stops it.");
}

/// Reads the number after a command. False, with a message, if it is not in the range.
bool parseNumber(const String &text, int minValue, int maxValue, int &value) {
  String digits = text;
  digits.trim();
  bool valid = digits.length() > 0 && digits.length() <= 3;
  for (unsigned int i = 0; i < digits.length(); i++) valid = valid && isDigit(digits[i]);
  value = digits.toInt();
  if (valid && value >= minValue && value <= maxValue) return true;
  remote.printf("Enter a number from %d to %d\n", minValue, maxValue);
  return false;
}

void processCommand(const String &cmd) {
  int value;
  if (cmd == "STOP") {
    releaseAll();
  } else if (cmd == "LOG ON" || cmd == "LOG OFF") {
    logData = cmd == "LOG ON";
    remote.println(logData ? "OK, log on" : "OK, log off");
  } else if (cmd == "SCAN") {
    scan();
  } else if (cmd.startsWith("SERVO ")) {
    if (!parseNumber(cmd.substring(6), 0, ID_MAX, value)) return;
    bool found = st.Ping(value) == value;
    if (found) {
      present[value] = true;
      servoId = value;
    }
    remote.printf(found ? "OK, servo %d\n" : "No servo with ID %d\n", value);
  } else if (cmd.startsWith("FORCE ")) {
    if (!parseNumber(cmd.substring(6), MIN_FORCE, MAX_FORCE, value)) return;
    forcePercent = value;
    remote.printf("OK, force %d %%\n", forcePercent);
  } else if (cmd.startsWith("SPEED ")) {
    if (!parseNumber(cmd.substring(6), MIN_SPEED, MAX_SPEED, value)) return;
    speedDeg = value;
    remote.printf("OK, speed %d deg/s\n", speedDeg);
  } else if (cmd.startsWith("ID ")) {
    if (parseNumber(cmd.substring(3), 1, HAND_ID_MAX, value)) setId(value);
  } else if (cmd == "CENTER") {
    if (servoReady()) setCenter();
  } else if (cmd == "INFO") {
    if (servoReady()) printState();
  } else if (cmd.startsWith("SWEEP ")) {
    if (parseNumber(cmd.substring(6), 1, MAX_SWEEP_DEG, value) && servoReady()) sweep(value);
  } else if (cmd.startsWith("+") || cmd.startsWith("-")) {
    value = DEFAULT_STEP_DEG;
    if (cmd.length() > 1 && !parseNumber(cmd.substring(1), 1, MAX_STEP_DEG, value)) return;
    if (servoReady()) step(cmd[0] == '+' ? value : -value);
  } else {
    printHelp();
  }
}

void setup() {
  Serial1.begin(1000000, SERIAL_8N1, S_RXD, S_TXD);
  st.pSerial = &Serial1;
  st.IOTimeOut = 10;
  remote.begin();
}

/// Values at rest, one servo after the other. Only reads.
void logAtRest() {
  static int id = 0;
  static unsigned long last = 0;
  if (!logData || !remote.connected() || millis() - last < 50) return;
  last = millis();
  for (int i = 0; i <= ID_MAX; i++) {
    id = (id + 1) % (ID_MAX + 1);
    if (present[id]) break;
  }
  if (!present[id]) return;
  int pos = readPosition(id);
  if (pos >= 0) {
    logValues(id, pos, abs(st.ReadCurrent(id)), false);
    return;
  }
  remote.printf("Servo %d does not answer any more\n", id);
  present[id] = false;
  if (id == servoId) servoId = -1;
  printPresent();
}

void loop() {
  if (!remote.available()) {
    logAtRest();
    delay(20);
    return;
  }
  String cmd = remote.readLine();
  cmd.trim();
  cmd.toUpperCase();
  processCommand(cmd);
  remote.println("READY");
}
