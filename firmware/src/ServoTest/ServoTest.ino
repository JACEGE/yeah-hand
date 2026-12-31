// SPDX-License-Identifier: GPL-3.0-or-later
/*
Moves one servo slowly and weakly, to check it after it was built into the hand.
Works before the servo has its ID. Controlled over Bluetooth ("YeahHand-Test").

Nothing moves until a command arrives. While a servo moves, ANY input stops it. It also
stops by itself when it is blocked, draws too much current, does not answer or when the
Bluetooth link is lost. After every movement the torque is switched off.

Remove the spool and the tendon first: the program does not know the limits of a finger.
*/
#include <SCServo.h>
#include "BluetoothSerial.h"

#define S_RXD 18
#define S_TXD 19

const int ID_MAX = 20;                // IDs searched by SCAN
const int HAND_ID_MAX = 6;            // IDs that the ID command may assign
const int SPEED = 150;                // steps/s, about 13 deg/s
const int ACCELERATION = 10;          // x 100 steps/s^2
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
BluetoothSerial SerialBT;
int servoId = -1;
int forcePercent = 10;
bool logData = false;
int peakCurrent = 0;  // of the last movement, x 6.5 mA

int degToSteps(int deg) {
  return deg * 4096 / 360;
}

/// Present position, up to 3 tries; -1 if the servo does not answer.
int readPosition() {
  for (int tries = 0; tries < 3; tries++) {
    int pos = st.ReadPos(servoId);
    if (pos >= 0) return pos;
  }
  return -1;
}

/// Torque off, read back. The gearbox still holds the servo in place.
bool release() {
  for (int tries = 0; tries < 5; tries++) {
    st.EnableTorque(servoId, 0);
    if (st.readByte(servoId, SMS_STS_TORQUE_ENABLE) == 0) return true;
  }
  SerialBT.println("!! Could not switch the torque off: PULL THE 12 V PLUG");
  return false;
}

/// Searches the bus and selects the servo if there is exactly one.
int scan() {
  int count = 0;
  int found = -1;
  for (int id = 0; id <= ID_MAX; id++) {
    if (st.Ping(id) != id) continue;
    SerialBT.printf("Found servo with ID %d\n", id);
    found = id;
    count++;
  }
  servoId = count == 1 ? found : -1;
  if (count == 0) SerialBT.println("No servo found: check the cable and the 12 V supply");
  if (count > 1) SerialBT.println("More than one servo: connect only one, or choose with SERVO <id>");
  return count;
}

bool servoReady() {
  if (servoId >= 0 && st.Ping(servoId) == servoId) return true;
  return scan() == 1;
}

int toMilliamps(int current) {
  return current * 13 / 2;
}

/// LOG ON: one line every 100 ms during a movement, for a program on the computer.
void logMovement(int pos, int current) {
  static unsigned long last = 0;
  if (!logData || millis() - last < 100) return;
  last = millis();
  SerialBT.printf("DATA id=%d pos=%d mA=%d load=%d C=%d V=%.1f\n", servoId, pos, toMilliamps(current),
                  abs(st.ReadLoad(servoId)), st.ReadTemper(servoId), st.ReadVoltage(servoId) / 10.0);
}

/// Why a running movement has to stop now, nullptr if everything is fine.
const char *stopReason(int pos) {
  if (SerialBT.available()) return "STOPPED by you";
  if (!SerialBT.hasClient()) return "STOPPED: Bluetooth link lost";
  if (pos < 0) return "STOPPED: servo does not answer";
  int current = abs(st.ReadCurrent(servoId));
  peakCurrent = max(peakCurrent, current);
  logMovement(pos, current);
  if (current >= CURRENT_LIMIT) return "STOPPED: too much current";
  return nullptr;
}

void dropInput() {
  delay(50);  // rest of the line
  while (SerialBT.available()) SerialBT.read();
}

/// Moves to a position and watches the servo. Returns true if it got there. Torque is off afterwards.
bool moveTo(int target) {
  if (target < POS_MIN || target > POS_MAX) {
    SerialBT.println("Too close to the end of the position range: go the other way, or send CENTER to put the middle here");
    return false;
  }
  // The limit is lost when the servo loses power, so it is written and checked before every movement.
  const int limit = forcePercent * 10;
  st.writeWord(servoId, SMS_STS_TORQUE_LIMIT_L, limit);
  if (st.readWord(servoId, SMS_STS_TORQUE_LIMIT_L) != limit) {
    SerialBT.println("Not moved: could not set the force limit");
    return false;
  }

  peakCurrent = 0;
  int checkPos = readPosition();
  const char *reason = stopReason(checkPos);
  if (!reason) {
    st.WritePosEx(servoId, target, SPEED, ACCELERATION);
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
  SerialBT.printf("Highest current %d mA\n", toMilliamps(peakCurrent));
  if (reason) {
    SerialBT.println(reason);
    dropInput();
  }
  return !reason;
}

void printState() {
  int pos = readPosition();
  if (pos < 0) {
    SerialBT.println("Servo does not answer");
    return;
  }
  SerialBT.printf("Servo %d: position %d (%d deg from the middle), %d C, %.1f V, force %d %%\n", servoId, pos,
                  (pos - POS_CENTER) * 360 / 4096, st.ReadTemper(servoId), st.ReadVoltage(servoId) / 10.0, forcePercent);
}

void step(int deg) {
  int pos = readPosition();
  if (pos < 0) {
    SerialBT.println("Servo does not answer");
    return;
  }
  SerialBT.printf("Moving %+d deg, any input stops\n", deg);
  moveTo(pos + degToSteps(deg));
  printState();
}

/// Slowly to one side, to the other side and back to the start.
void sweep(int deg) {
  int start = readPosition();
  int width = degToSteps(deg);
  if (start < 0 || start - width < POS_MIN || start + width > POS_MAX) {
    SerialBT.println("Not enough position range here: send CENTER first");
    return;
  }
  SerialBT.printf("Moving %d deg to both sides, any input stops\n", deg);
  if (moveTo(start + width) && moveTo(start - width) && moveTo(start)) SerialBT.println("OK, moved freely");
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
  SerialBT.println(ok ? "OK, this position is now the middle" : "FAILED to set the middle");
}

void setId(int newId) {
  if (scan() != 1) return;
  if (newId == servoId) {
    SerialBT.println("The servo already has this ID");
    return;
  }
  st.unLockEprom(servoId);
  st.writeByte(servoId, SMS_STS_ID, newId);
  st.LockEprom(newId);
  delay(100);
  if (st.Ping(newId) == newId) {
    servoId = newId;
    SerialBT.printf("OK, the servo now has ID %d\n", newId);
  } else {
    SerialBT.println("FAILED to set the ID");
    servoId = -1;
  }
}

void printHelp() {
  SerialBT.println("+ or -        move 10 deg (+20, -5: other angles up to 45)");
  SerialBT.println("SWEEP 30      30 deg to both sides and back (up to 120)");
  SerialBT.println("FORCE 10      force in percent, 5 to 30");
  SerialBT.println("INFO          position, temperature, voltage");
  SerialBT.println("CENTER        make this position the middle, does not move");
  SerialBT.println("ID 6          give the servo a new ID, 1 to 6");
  SerialBT.println("SCAN, SERVO 3 search, choose a servo");
  SerialBT.println("LOG ON        measured values during a movement (LOG OFF)");
  SerialBT.println("While it moves, ANY input stops it.");
}

/// Reads the number after a command. False, with a message, if it is not in the range.
bool parseNumber(const String &text, int minValue, int maxValue, int &value) {
  String digits = text;
  digits.trim();
  bool valid = digits.length() > 0 && digits.length() <= 3;
  for (unsigned int i = 0; i < digits.length(); i++) valid = valid && isDigit(digits[i]);
  value = digits.toInt();
  if (valid && value >= minValue && value <= maxValue) return true;
  SerialBT.printf("Enter a number from %d to %d\n", minValue, maxValue);
  return false;
}

void processCommand(const String &cmd) {
  int value;
  if (cmd == "STOP") {
    if (servoId >= 0 && release()) SerialBT.println("OK, torque off");
  } else if (cmd == "LOG ON" || cmd == "LOG OFF") {
    logData = cmd == "LOG ON";
    SerialBT.println(logData ? "OK, log on" : "OK, log off");
  } else if (cmd == "SCAN") {
    scan();
  } else if (cmd.startsWith("SERVO ")) {
    if (!parseNumber(cmd.substring(6), 0, ID_MAX, value)) return;
    bool found = st.Ping(value) == value;
    if (found) servoId = value;
    SerialBT.printf(found ? "OK, servo %d\n" : "No servo with ID %d\n", value);
  } else if (cmd.startsWith("FORCE ")) {
    if (!parseNumber(cmd.substring(6), MIN_FORCE, MAX_FORCE, value)) return;
    forcePercent = value;
    SerialBT.printf("OK, force %d %%\n", forcePercent);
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
  SerialBT.begin("YeahHand-Test");
  SerialBT.setTimeout(50);
}

void loop() {
  if (!SerialBT.available()) {
    delay(10);
    return;
  }
  String cmd = SerialBT.readStringUntil('\n');
  cmd.trim();
  cmd.toUpperCase();
  processCommand(cmd);
  SerialBT.println("READY");
}
