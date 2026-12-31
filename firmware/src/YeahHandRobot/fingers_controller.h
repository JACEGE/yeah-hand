
/*
Rebelia-Hand-Firmware is the control software for the Rebelia Hand, an Active Prosthetic Hand device (see https://www.robotgarage.org).

The Copyright Notice
Copyright (C)  2023 Vittorio Lumare

The License Notices
    This file is part of Rebelia-Hand-Firmware.

    Rebelia-Hand-Firmware is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.

    Rebelia-Hand-Firmware is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.

    You should have received a copy of the GNU General Public License along with Rebelia-Hand-Firmware. If not, see <https://www.gnu.org/licenses/>. 
*/

#include <stdexcept>
#include <SCServo.h>
#include "BluetoothSerial.h"
#include "hand_config.h"

#include <vector>
#include <functional>
using namespace std::placeholders;

// the uart used to control servos.
// GPIO 18 - S_RXD, GPIO 19 - S_TXD, as default.
#define S_RXD 18
#define S_TXD 19

static const bool DEBUG = false;

static int limit(const int val, const int a, const int b) {

  if (a <= b) {
    return constrain(val, a, b);
  } else
    return constrain(val, b, a);
}

/// Values as text, each one after a space (" 1 2 3"), for the replies with one value per servo.
template<typename T>
static String joinValues(const T values[], int count) {
  String text;
  for (int i = 0; i < count; i++) {
    text += ' ';
    text += (int)values[i];
  }
  return text;
}

static bool isClose(int value, int target, int tolerance) {
  return abs(value - target) <= tolerance;
}

struct SafetyLimits {
  int MAX_LOAD;
  int TF_MAX_LOAD;  // thumb flexion
  int OVER_CURRENT;
  int OVER_LOAD;
  int OVER_TEMP;
  int HOLD_LOAD;  // torque limit once a movement is finished (holding phase), limits heat
};

class FingersController {
public:
  constexpr static int MAX_SERVOS = 6;                    // size of the constant tables, the first SERVOS_SIZE entries are used
  constexpr static int SERVOS_SIZE = HAND_SERVO_COUNT;    // servos of this hand, IDs 1..SERVOS_SIZE
  constexpr static int FLEXION_SIZE = SERVOS_SIZE - 1;    // all but the thumb rotation
  constexpr static bool HAS_LITTLE_SERVO = SERVOS_SIZE == 6;
  constexpr static int ANY_MATRIX_COLS = 7;  //[INDEX, MIDDLE, RING, THUMB, THUMB_ROT, LITTLE, FACTOR]

  enum VectorIdx {
    Index = 0,
    Middle = 1,
    Ring = 2,
    Thumb = 3,
    ThumbRot = 4,
    Little = 5,  // six-servo hand only, last so that index + 1 = servo ID for every joint
    Factor = 6
  };

  enum GraspType {
    POWER = 0,
    BAR,
    MONKEY,
    PINCH1,
    PINCH2,
    _MAX
  };

  enum ClosingRotDir : int {
    CW = 1,
    CCW = -1
  };

  enum HandSide {
    LeftSide = 0,
    RightSide = 1
  };

public:
  /// Grasp named by the start of a command line ("POWER", "BAR", ...); _MAX if none. The caller also checks the exact name.
  static GraspType getGraspTypeByString(const String& cmd);
  /// Command name of a grasp ("POWER", ...).
  static String getGraspStringByType(FingersController::GraspType type);

  /// Opens the servo bus (Serial1, 1 Mbit/s, GPIO 18/19). @param output channel for messages.
  FingersController(Stream* output);

  /// Stream that receives messages (the channel of the command being executed).
  void setOutput(Stream* output) { SerialBT = output; }
  ~FingersController();

  // Setup
  /// INSTALL: working torque at the preset caps, all servos to the tendon installation position, torque kept (no hold).
  void tendonInstallation();
  /// SETCENTER: stores the servo's current position as the centre of its range (servo EEPROM offset).
  void setCenterOfRange(int motor_id);
  //void updateCenterOfRange(IDN, IDXs, RANGE_MIN);
  /// CALIBRATE: drives every finger to its mechanical end stops with low torque limits and stores MOTORS_POS_RANGE (open = RANGE_MIN, closed = RANGE_MAX). Then sets the preset working torque. Blocking, a few seconds.
  /// Returns false, after naming the servo, if a servo does not answer or hardly moves between its end stops.
  bool calibrateHand();
  /// Pings every servo and names the missing ones. True if all answer.
  bool allServosAnswer();
  /// Writes a new bus ID into a servo's EEPROM (assembly only, no command calls it).
  void changeID(const int currentId, const int newId);
  /// Stores the current positions as range end (RANGE_MIN or RANGE_MAX) of several fingers. False if a servo does not answer.
  bool setRangeByCurrentPos(u8 IDN, u8 IDs[], u8 rangeIndex);
  /// Stores the current position as range end of one finger. False if the servo does not answer.
  bool setRangeByCurrentPos(VectorIdx IDX, u8 rangeIndex);
  /// SETPINCH: shifts the thumb flexion of PINCH1/PINCH2 by -40..40 (until restart).
  void setPinchOffset(int offset);

  // Serial
  void waitKeyPress(String message) {

    SerialBT->printf("Press any key to continue.. (%s)\n", message.c_str());

    // Clear the serial buffer
    while (SerialBT->available())
      SerialBT->read();
    // Wait for user input
    while (!SerialBT->available())
      ;
  }

  // Conversion
  /// Factor 0..100 (0 open, 100 closed) to servo position, inside the calibrated range.
  int getPosFromFactor(int finger_idx, int factor);
  /// Servo position to factor 0..100; 0 if not calibrated.
  int getFactorFromPos(int finger_idx, s16 pos);
  /// Copies one frame of a grasp matrix: one factor per VectorIdx + the grasp factor of that frame; -1s if out of range.
  void getDataFromTrajectory(GraspType grasp_type, int frame, int data[ANY_MATRIX_COLS]);
  /// Number of frames of a grasp matrix.
  int getTrajectorySize(GraspType grasp_type);
  /// VectorIdx to servo bus ID (index + 1).
  int getMotorIdByVectorIndex(const VectorIdx idx);
  /// Servo bus ID to VectorIdx (ID - 1); -1 if invalid.
  int getVectorIndexByMotorID(const int motor_id);
  /// Bus IDs of all servos, in VectorIdx order.
  static void getAllIds(u8 ids[SERVOS_SIZE]);
  /// Bus IDs of the flexion servos: index, middle, ring, thumb and, on a six-servo hand, little.
  static void getFlexionIds(u8 ids[FLEXION_SIZE]);


  // High Level
  /// Closure command of a grasp (same as grasp()).
  void action(const FingersController::GraspType grasp_type, const int factor);
  /// Moves all fingers to frame 0 of the grasp (start pose) and waits until they stop.
  void prepareGrasp(GraspType grasp_type);
  /// Closure 0..100 of a grasp: interpolates between the two frames around the factor and starts the movement (non-blocking, move()).
  void grasp(const GraspType grasp_type, const int gesture_factor);

  // Info
  /// Servo "moving" flag.
  bool isMoving(const u8 ID);
  /// Present load (0.1 % units, signed).
  int readLoad(const u8 ID);
  /// Present position (0..4095, 0.088 deg per step).
  int readPos(const u8 ID);
  /// Present position, up to 3 tries. False, after naming the servo, if it does not answer.
  bool readPosChecked(const u8 ID, int &pos);
  /// Internal temperature, deg C (raw, unfiltered).
  int readTemper(const u8 ID);
  /// Present current (6.5 mA units).
  int readCurrent(const u8 ID);
  /// Pings a servo and prints the result (debug).
  void pingTest(const u8 ID);
  /// SWEEP diagnosis: raw goal write (no hold logic, no verification).
  void rawGoals(u8 IDN, u8 IDs[], s16 Pos[], u16 Speed[], u8 Acc[]) {
    if (!stopped) st.SyncWritePosEx(IDs, IDN, Pos, Speed, Acc);
  }
  /// Forget the commanded goals (the next move() writes every servo).
  void forgetGoals() {
    for (int i = 0; i < SERVOS_SIZE; i++) cmdGoal[i] = -1;
  }
  /// One register byte of a servo (REGS diagnosis); -1 on error.
  int readRegByte(const u8 ID, const u8 addr) { return st.readByte(ID, addr); }
  /// Torque limit register (48) of a servo, 0..1000; -1 on error.
  int readMaxTorque(const u8 ID);
  // ROS feedback
  /// Factors 0..100 of all servos (one sync read), for ROSPOS.
  void readFactors(u8 factors[SERVOS_SIZE]);
  void readFeedback(u8 IDN, u8 IDs[], s16 load[], u8 voltage[],
                    u8 temperature[], s16 current[]);
  void readFeedback(s16 load[SERVOS_SIZE], u8 voltage[SERVOS_SIZE],
                    u8 temperature[SERVOS_SIZE], s16 current[SERVOS_SIZE]);

  // Print
  /// INFO: prints position, load, voltage, temperature, moving, current and torque limit of one servo.
  void printFeedback(const int id);
  /// Prints the load of all servos (debug).
  void printLoad();


  // Motion
  /// Declared but not implemented (legacy).
  int moveFingerSync(const int factor, VectorIdx idx);
  int moveFingerSync(const u8 ID, const s16 pos, const u16 speed, const u8 accel);
  void moveFingerAsync(const int factor, VectorIdx idx, u16 speed, u8 acc);
  void moveFingerAsync(const s16 pos, const u8 ID, const u16 speed, const u8 accel);
  void moveAllFingersToMiddlePosition();
  /// Torque on/off of one servo (used by the safety cut).
  void enableTorque(u8 ID, bool enable);
  /// Working torque limit of one servo, capped by the preset (MAX_LOAD, TF_MAX_LOAD for the thumb). Written live, torque stays on.
  void setMaxTorque(const u8 ID, const u16 maxTorque);
  /// Working torque limits of several servos (one sync write), capped by the preset.
  void setMaxTorque(const u8 IDN, u8 IDs[], const u16 MaxTorque[]);

  // Load Limit Motion
  /// Positions of several servos (one sync read).
  void readPositions(u8 IDN, u8 IDs[], s16 positions[]);
  /// True if every servo is within 100 steps of its target.
  bool posMatch(u8 IDN, u8 IDs[], s16 target_pos[]);
  bool posMatch(u8 IDN, u8 pos1[], u8 pos2[], u8 thr);
  bool posMatchWait(u8 IDN, u8 IDs[], s16 target_pos[], const unsigned long timeout);  // Returns false if timed out
  /// Goal = present position, so the servos stop pushing.
  void setCurPosAsTarget(u8 IDN, u8 IDs[]);
  /// True when no servo of the list reports "moving".
  bool stalled(u8 IDN, u8 IDs[]);
  /// Blocking move: restores the working torque, sends the goals, waits until all listed servos stop (target reached or torque limit hit, max 6 s), then goal = present position and hold torque on those servos. Used by FI..RT, MOVE, CALIBRATE, INSTALL, prepareGrasp.
  void moveUntilLoadLimitHit(u8 IDN, u8 IDs[], s16 Pos[], u16 Speed[], u8 Acc[]);
  void moveUntilLoadLimitHit(u8 ID, s16 pos, u16 speed, u8 acc);
  void moveUntilLoadLimitHit(VectorIdx idx, const int factor, u16 speed, u8 acc);
  void moveUntilLoadLimitHit(u8 IDN, VectorIdx IDXs[], const u8 Factor[], u16 Speed[], u8 Acc[]);
  /// Non-blocking move: servos whose goal equals the last commanded goal are left untouched (a repeated command does not raise the torque again); the others get the working torque, the new goal and the holding check (holdUpdate()). Used by grasp(), ROS, KTEST.
  void move(u8 IDN, u8 IDs[], s16 Pos[], u16 Speed[], u8 Acc[]);
  void move(u8 IDN, VectorIdx IDXs[], const u8 Factor[], u16 Speed[], u8 Acc[]);


public:
  // Motors
  static const u8 INDEX_ID = 1;
  static const u8 MIDDLE_ID = 2;
  static const u8 RING_ID = 3;
  static const u8 THUMB_ID = 4;
  static const u8 THUMB_R_ID = 5;
  static const u8 LITTLE_ID = 6;  // six-servo hand only

public:
  const int RANGE_MIN = 0;
  const int RANGE_MAX = 1;
  int MOTORS_POS_RANGE[MAX_SERVOS][2] = { { 2048, 2048 }, { 2048, 2048 }, { 2048, 2048 }, { 2048, 2048 }, { 2048, 2048 }, { 2048, 2048 } };
  int LS_MOTORS_POS_TENDON_INSTALLATION[MAX_SERVOS] = { 512, 512, 512, 512, 1679, 512 };
  int RS_MOTORS_POS_TENDON_INSTALLATION[MAX_SERVOS] = { 3583, 3583, 3583, 3583, 2417, 3583 };

  // Positions
  // Factor convention: 0:Open 100:Closed
  // Columns: see ANY_MATRIX_COLS. LITTLE is ignored on a five-servo hand.

  int POWER_FRAMES = 3;
  int POWER_MATRIX[3][ANY_MATRIX_COLS] = {
    { 0, 0, 0, 0, 90, 0, 0 },
    { 0, 0, 0, 60, 90, 0, 30 },
    { 100, 100, 100, 100, 90, 100, 100 }
  };

  int BAR_FRAMES = 3;
  int BAR_MATRIX[3][ANY_MATRIX_COLS] = {
    { 0, 0, 0, 0, 50, 0, 0 },
    { 100, 100, 100, 0, 50, 100, 50 },
    { 100, 100, 100, 100, 50, 100, 100 }
  };

  int MONKEY_FRAMES = 4;  // rows of MONKEY_MATRIX (was 7: frames 4..6 read past the array)
  int MONKEY_MATRIX[4][ANY_MATRIX_COLS] = {
    { 0, 0, 0, 0, 0, 0, 0 },
    { 50, 50, 50, 50, 0, 50, 50 },
    { 100, 100, 100, 50, 0, 100, 75 },
    { 100, 100, 100, 100, 0, 100, 100 }
  };

  int PINCH_GRASP_THUMB_ROTATION = 80;
  int PINCH_GRASP_THUMB_FLEXION = 45;
  int PINCH1_FRAMES = 5;
  int PINCH1_MATRIX[7][ANY_MATRIX_COLS] = {
    { 0, 90, 90, PINCH_GRASP_THUMB_FLEXION, PINCH_GRASP_THUMB_ROTATION, 90, 0 },  //60 safepinch
    { 45, 90, 90, PINCH_GRASP_THUMB_FLEXION, PINCH_GRASP_THUMB_ROTATION, 90, 25 },
    { 50, 90, 90, PINCH_GRASP_THUMB_FLEXION, PINCH_GRASP_THUMB_ROTATION, 90, 50 },
    { 55, 90, 90, PINCH_GRASP_THUMB_FLEXION, PINCH_GRASP_THUMB_ROTATION, 90, 75 },
    { 60, 90, 90, PINCH_GRASP_THUMB_FLEXION, PINCH_GRASP_THUMB_ROTATION, 90, 100 }
  };

  int PINCH2_FRAMES = 5;
  int PINCH2_MATRIX[7][ANY_MATRIX_COLS] = {
    { 0, 0, 0, PINCH_GRASP_THUMB_FLEXION, PINCH_GRASP_THUMB_ROTATION, 0, 0 },  //60 safepinch
    { 45, 0, 0, PINCH_GRASP_THUMB_FLEXION, PINCH_GRASP_THUMB_ROTATION, 0, 25 },
    { 50, 0, 0, PINCH_GRASP_THUMB_FLEXION, PINCH_GRASP_THUMB_ROTATION, 0, 50 },
    { 55, 0, 0, PINCH_GRASP_THUMB_FLEXION, PINCH_GRASP_THUMB_ROTATION, 0, 75 },
    { 60, 0, 0, PINCH_GRASP_THUMB_FLEXION, PINCH_GRASP_THUMB_ROTATION, 0, 100 }
  };

  const bool DEBUG_LOG = true;

  // Safety
private:
  SafetyLimits limits{
    // Defaults = preset 5A (setPowerPreset() overwrites them at start-up)
    .MAX_LOAD = 330,      // * 0.02 kg·cm * 330 = 6.6 kg·cm
    .TF_MAX_LOAD = 300,   // * 0.02 kg·cm * 300 = 6 kg·cm (thumb flexion)
    .OVER_CURRENT = 150,  // * 6.5 mA * 150 = 975 mA
    .OVER_LOAD = 600,     // * 0.02 kg·cm * 600 = 12 kg·cm
    .OVER_TEMP = 60,      // * 1 °C * 60 = 60 °C
    .HOLD_LOAD = 80       // * 0.02 kg·cm * 80 = 1.6 kg·cm (holding phase, Nov 2026 thermal tests)
  };

  int lastValidTemp[SERVOS_SIZE];  // index = servo id - 1, -1 = none yet (set by the constructor)
  // Median filter of the temperature readings (5 s window, one reading per second per servo)
  static const int TEMP_WIN = 5;
  int tempWin[SERVOS_SIZE][TEMP_WIN] = {};
  int tempWinPos[SERVOS_SIZE] = {};
  int tempWinCount[SERVOS_SIZE] = {};
  bool safetyTripped[SERVOS_SIZE] = {};
  bool hotWarned[SERVOS_SIZE] = {};
  // Last valid telemetry per servo (index = id - 1), returned when a sync read is missed
  s16 fbLoad[SERVOS_SIZE] = {};
  u8 fbVolt[SERVOS_SIZE] = {};
  u8 fbTemp[SERVOS_SIZE] = {};
  s16 fbCurrent[SERVOS_SIZE] = {};
  s16 fbPos[SERVOS_SIZE];  // last valid position (readPositions), 2048 until the first reading (set by the constructor)

public:
  /// Early warning: WARN_TEMP_MARGIN degrees below OVER_TEMP the hand sends "WARN HOT"
  /// (once, with 3 C hysteresis) and refuses new closing commands ("ERR HOT"), so the
  /// robot can put the object down before the OVER_TEMP torque cut.
  static const int WARN_TEMP_MARGIN = 5;  // 55 C with OVER_TEMP 60; restart at 52 C
  int warnTemp() const { return limits.OVER_TEMP - WARN_TEMP_MARGIN; }
  /// Id of the hottest servo at or above warnTemp(), 0 if none; its temperature in *temp.
  int hotServo(int *temp) const;
  /// Last valid temperature of a servo read by safetyFeature(), -1 if none yet.
  int lastTemp(int id) const { return (id >= 1 && id <= SERVOS_SIZE) ? lastValidTemp[id - 1] : -1; }
  /// Called every second: reads current, load and temperature of each servo; WARN HOT / INFO COOL on the median temperature; cuts the torque on OVER_CURRENT, OVER_LOAD or OVER_TEMP and re-enables it when the fault is gone.
  void safetyFeature();

  // ---------- Emergency stop ----------
  /// Torque off on every servo until resetEmergencyStop(). Nothing moves in the meantime.
  void emergencyStop(const char *reason);
  bool emergencyStopped() const { return stopped; }
  /// Ends the emergency stop: every servo holds its present position. False if one does not answer.
  bool resetEmergencyStop();
  /// Function called while a movement blocks the main loop; returns true to request an emergency stop.
  void setWhileMoving(bool (*function)()) { while_moving = function; }
  /// Stops the hand on a request of setWhileMoving() or if a servo reaches OVER_CURRENT or OVER_LOAD in
  /// PEAK_SAMPLES readings in a row, PEAK_PERIOD_MS apart. Called during every movement and by
  /// holdUpdate(). Returns true if the hand is stopped.
  bool watch();

  /// Holding phase, per servo: after an asynchronous movement (move()), each servo drops to
  /// HOLD_LOAD as soon as IT has finished (target reached or stopped by the torque limit),
  /// independently of the other fingers; the working torque is restored before its next
  /// movement. With stopOnLoadHit the goal is also moved to the reached position. Call
  /// holdUpdate() from the main loop.
  void holdUpdate();
  /// True if at least one servo is in the holding phase.
  bool holding() const {
    for (int i = 0; i < SERVOS_SIZE; i++)
      if (holdActive[i]) return true;
    return false;
  }
  /// Start the holding check of every servo now.
  void requestHold() {
    for (int i = 0; i < SERVOS_SIZE; i++) {
      holdPending[i] = true;
      holdCheckAt[i] = millis();
      holdStable[i] = 0;
    }
  }
  /// stopOnLoadHit true: when a servo enters the holding phase its goal becomes the reached
  /// position, so it stays still if the object is removed. False (default): it keeps pushing
  /// towards the commanded goal with HOLD_LOAD and closes further if the object is removed.
  void setStopOnLoadHit(bool on) { stop_on_load_hit = on; }
  /// HOLDLOG ON|OFF (service, until restart): print every move, restore and hold per servo.
  void setHoldLog(bool on) { hold_log = on; }
  /// LEAD <steps> (service, until restart): carrot distance ahead of the finger, 0 = off.
  void setCarrotLead(int steps) { carrot_lead = steps; }
  int carrotLead() const { return carrot_lead; }
  bool stopOnLoadHit() const { return stop_on_load_hit; }
  bool anySafetyTripped() const {
    if (stopped) return true;
    for (int i = 0; i < SERVOS_SIZE; i++)
      if (safetyTripped[i]) return true;
    return false;
  }

private:
  static const int PEAK_PERIOD_MS = 20;
  static const int PEAK_SAMPLES = 3;
  bool stopped = false;
  bool (*while_moving)() = nullptr;
  unsigned long next_peak_check = 0;
  int peakCount[SERVOS_SIZE] = {};
  SMS_STS st;
  Stream* SerialBT;  // current output channel (Bluetooth or USB)

public:
  /// Power presets: torque limits that keep the hand's supply current within a budget.
  /// Each preset is validated by measurement before it is added (see technical file).
  struct PowerPreset {
    const char *name;     // nominal max supply current at 12 V
    SafetyLimits limits;  // every limit is set by the preset
  };
  // Fields: MAX_LOAD, TF_MAX_LOAD (thumb flexion), OVER_CURRENT, OVER_LOAD, OVER_TEMP, HOLD_LOAD
  // Units: load 0.02 kg·cm, current 6.5 mA, temperature 1 °C
  static constexpr PowerPreset POWER_PRESETS[] = {
    { "5A", { 330, 300, 150, 600, 60, 80 } },   // standard, factory default; hold 80: test H 05/11/2026 (all covers, about 45 C)
    { "1A", { 200, 200, 150, 250, 60, 80 } },  // supplies limited to about 1 A (e.g. 0.9 A tool outputs)
    { "TEST", { 600, 600, 250, 900, 60, 80 } },  // manufacturer/research tests only (limits up to 600 on every finger, OVER_CURRENT 1625 mA), never for delivery
  };
  static constexpr int POWER_PRESETS_COUNT = sizeof(POWER_PRESETS) / sizeof(POWER_PRESETS[0]);
  static const PowerPreset *findPowerPreset(const String &name);
  /// Applies the limits of a preset (call before calibrateHand()). False if the name is unknown.
  bool setPowerPreset(const String &name);
  const char *powerPresetName() const { return power_preset_name; }
  const SafetyLimits &safetyLimits() const { return limits; }
  /// Test only (service mode): change HOLD_LOAD until restart, not saved.
  void setHoldLoad(int value) { limits.HOLD_LOAD = value; }

  /// Set from the model stored at provisioning, before calibrateHand().
  void setHandSide(HandSide side) { hand_side = side; }

private:
  HandSide hand_side = HandSide::LeftSide;
  const char *power_preset_name = "5A";
  /// Torque capped by the preset: TF_MAX_LOAD for the thumb flexion, MAX_LOAD for the others.
  u16 respectTorqueLimits(u8 ID, u16 torque) const;

  // Holding phase state
  /// Working torque per servo id, set by setMaxTorque(); starts at the preset caps (setPowerPreset()).
  u16 work_torque[SERVOS_SIZE + 1] = {};  // index = servo id
  bool holdPending[SERVOS_SIZE] = {};  // moving, hold when it stops (index = id - 1)
  bool holdActive[SERVOS_SIZE] = {};   // hold torque applied
  unsigned long holdCheckAt[SERVOS_SIZE] = {};             // first check (300 ms after the start)
  uint8_t holdStable[SERVOS_SIZE] = {};                    // consecutive checks without movement
  s16 holdLastPos[SERVOS_SIZE] = {};
  bool carrying[SERVOS_SIZE] = {};  // carrot running (goal ahead of the finger)
  s16 carrotGoal[SERVOS_SIZE] = {};
  u16 carrySpeed[SERVOS_SIZE] = {};
  u8 carryAcc[SERVOS_SIZE] = {};
  int carrot_lead = 250;  // steps ahead of the finger (LEAD command, 0 = off)
  bool following[SERVOS_SIZE] = {};  // OFF: holding short of the goal, follow if it moves on
  s16 followFrom[SERVOS_SIZE] = {};                       // position when the hold started
  bool resyncPending[SERVOS_SIZE] = {};  // goal to write again when moving = 0
  s16 resyncGoal[SERVOS_SIZE] = {};
  unsigned long resyncAt[SERVOS_SIZE] = {};
  s16 cmdGoal[SERVOS_SIZE];                      // last commanded goal (not the reached position), -1 = none (set by the constructor)
  unsigned long hold_next_check = 0;
  bool stop_on_load_hit = false;
  bool hold_log = false;
  /// Before a move: records start position, direction and time of each servo (hold check).
  void noteMoveStart(u8 IDN, u8 IDs[], s16 Pos[]);
  int8_t pushDir[SERVOS_SIZE] = {};
  s16 moveStartPos[SERVOS_SIZE] = {};          // position when the last move started
  unsigned long moveStartMs[SERVOS_SIZE] = {};  // direction of the last move per servo (+1, -1, 0)
  /// Reads a 2-byte register back and writes it again to that servo if it differs (max 3 times).
  void verifyWord(u8 id, u8 addr, u16 value);
  /// Goal positions by sync write, each one read back and written again if lost.
  void writeGoals(u8 IDN, u8 IDs[], s16 Pos[], u16 Speed[], u8 Acc[]);
  /// Raw sync write of torque limit registers (read back and rewritten if lost), no preset cap, torque stays on.
  void writeTorqueLimits(u8 IDN, u8 IDs[], const u16 torque[]);  // no torque off/on
  /// Smallest travel between the end stops that calibrateHand() accepts (about 18 deg).
  static const int MIN_CALIBRATED_TRAVEL = 200;
  /// True if the servo travelled far enough in the closing direction (+1 or -1); otherwise names it.
  bool rangeIsValid(u8 ID, int closingDir);
  /// Working torque of one servo at the caps of the preset.
  u16 presetTorque(u8 ID) const;
  /// Working torque of every servo at the caps of the preset.
  void setPresetTorque();
  /// Before a movement: writes back work_torque to the listed servos that are in the holding phase.
  void restoreWorkTorque(u8 IDN, u8 IDs[]);
  /// Lowers the listed servos to HOLD_LOAD (never above their working torque) and marks them holding.
  void applyHoldTorque(u8 IDN, u8 IDs[]);
};
