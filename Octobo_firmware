#include <AccelStepper.h>
#include <MultiStepper.h>

#include <AccelStepper.h>
#include <MultiStepper.h>

#include <AccelStepper.h>
#include <MultiStepper.h>

#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>

// === Wi-Fi credentials ===
const char* WIFI_SSID = "Wifi_Name";// enter your wifi name
const char* WIFI_PASS = "Wifi_Pass";// enter your wifi password

WebServer       httpServer(80);
WebSocketsServer wsServer(81);
/*
 * Cable-Driven Soft Robotic Arm — Motor + Load Cell Integration
 * --------------------------------------------------------------
 * ESP32 firmware merging 3-axis AccelStepper cable motors with a 3-axis
 * HX711 load-cell array for stiffness profiling and over-tension safety.
 *
 * Libraries (Arduino Library Manager):
 *   - AccelStepper by Mike McCauley
 *   - HX711 by Bogdan Necula (bogde/HX711)
 *
 * Motor drivers: STEP/DIR interface, 800 steps/rev
 * Load cells:    5 kg straight-bar cells on each cable (tension in grams)
 */

#include <Arduino.h>
#include <AccelStepper.h>
#include <Preferences.h>
#include <HX711.h>

// =============================================================================
// Motor pin map (STEP / DIR)
// =============================================================================

// Motor A (0°)
static const uint8_t MOTOR_A_STEP = 32;
static const uint8_t MOTOR_A_DIR  = 33;

// Motor B (120°)
static const uint8_t MOTOR_B_STEP = 25;
static const uint8_t MOTOR_B_DIR  = 26;

// Motor C (240°)
static const uint8_t MOTOR_C_STEP = 27;
static const uint8_t MOTOR_C_DIR  = 14;

// =============================================================================
// Load cell pin map and calibration (grams per raw ADC unit after offset)
// =============================================================================

static const uint8_t LOADCELL_COUNT = 3;

static const uint8_t LOADCELL_A_DT  = 18;
static const uint8_t LOADCELL_A_SCK = 19;
static const float   LOADCELL_A_CAL = 413.5973f;

static const uint8_t LOADCELL_B_DT  = 21;
static const uint8_t LOADCELL_B_SCK = 22;
static const float   LOADCELL_B_CAL = 425.3313f;

static const uint8_t LOADCELL_C_DT  = 23;
static const uint8_t LOADCELL_C_SCK = 5;
static const float   LOADCELL_C_CAL = 429.0335f;

// Over-tension kill-switch threshold (grams). Cable tension above this triggers
// an immediate emergency motor hold.
static const float MAX_TENSION_G = 500.0f;

// Stiffness-profile telemetry interval (milliseconds).
static const unsigned long TELEMETRY_INTERVAL_MS = 250;

// Samples averaged during tare (startup and manual 't' command).
static const uint8_t TARE_SAMPLE_COUNT = 20;

// =============================================================================
// Application state
// =============================================================================

enum State { IDLE, MOVING, DEMO };

enum PoseIndex : uint8_t {
  POSE_HOME = 0,
  POSE_FRONT,
  POSE_FRONT_RIGHT,
  POSE_RIGHT,
  POSE_BACK_RIGHT,
  POSE_BACK,
  POSE_BACK_LEFT,
  POSE_LEFT,
  POSE_FRONT_LEFT,
  POSE_COUNT
};

enum DemoPhase : uint8_t {
  DEMO_PHASE_GO_POSE,
  DEMO_PHASE_PAUSE_POSE,
  DEMO_PHASE_GO_HOME,
  DEMO_PHASE_PAUSE_HOME
};

static const long DEFAULT_POSE_TARGETS[POSE_COUNT][3] = {
  {    0,    0,    0 },  // HOME
  {-3608, 1618,  -10 },  // FRONT
  {-3008, -1104, 4104 },  // FRONT_RIGHT
  { -188, -3397, 2091 },  // RIGHT
  { 1608, -3904,  104 },  // BACK_RIGHT
  { 2943, -2693, -2193 }, // BACK
  { 1608, 1104, -3904 },  // BACK_LEFT
  { -400, 2247, -3647 },  // LEFT
  {-2331, 3004, -2304 }   // FRONT_LEFT
};

static const char *const POSE_NAMES[POSE_COUNT] = {
  "HOME",
  "FRONT",
  "FRONT_RIGHT",
  "RIGHT",
  "BACK_RIGHT",
  "BACK",
  "BACK_LEFT",
  "LEFT",
  "FRONT_LEFT"
};

static const PoseIndex DEMO_SEQUENCE[8] = {
  POSE_FRONT,
  POSE_FRONT_RIGHT,
  POSE_RIGHT,
  POSE_BACK_RIGHT,
  POSE_BACK,
  POSE_BACK_LEFT,
  POSE_LEFT,
  POSE_FRONT_LEFT
};

static const char DEMO_COMMANDS[8] = {
  'f', 'g', 'r', 'i', 'b', 'j', 'l', 'u'
};

static const float MAX_MOTOR_SPEED    = 900.0f;
static const float MOTOR_ACCELERATION = 470.0f;
static const unsigned long DEMO_PAUSE_MS = 750;

static const char *const PREFS_NAMESPACE = "softarm";
static const char *const PREFS_KEY_MAGIC   = "magic";
static const char *const PREFS_KEY_VERSION = "version";
static const char *const PREFS_KEY_POSES   = "poses";
static const uint32_t PREFS_MAGIC  = 0xCAB10001UL;
static const uint8_t PREFS_VERSION = 1;

// =============================================================================
// LoadCellSystem — manages all HX711 channels without cluttering globals
// =============================================================================

struct LoadCellChannel {
  HX711 scale;
  uint8_t dtPin;
  uint8_t sckPin;
  float calFactor;
  float tensionG;           // Latest reading (grams), held if scale not ready
  const char *label;

  // Non-blocking tare accumulation state (per channel).
  bool tareActive;
  uint8_t tareSamplesCollected;
  long tareReadingSum;
};

struct LoadCellSystem {
  LoadCellChannel channels[LOADCELL_COUNT];
  unsigned long lastTelemetryMs;
  bool tareAllRequested;
  bool overTensionLatched;  // Prevents repeated e-stop spam while still over limit

  void configureChannel(uint8_t index,
                        uint8_t dt,
                        uint8_t sck,
                        float cal,
                        const char *name) {
    LoadCellChannel &ch = channels[index];
    ch.dtPin = dt;
    ch.sckPin = sck;
    ch.calFactor = cal;
    ch.tensionG = 0.0f;
    ch.label = name;
    ch.tareActive = false;
    ch.tareSamplesCollected = 0;
    ch.tareReadingSum = 0;
  }

  // Call once from setup(). Waits (with timeout) for each HX711, applies cal
  // factor, then performs an initial tare while cables are relaxed.
  bool begin() {
    lastTelemetryMs = millis();
    tareAllRequested = false;
    overTensionLatched = false;

    configureChannel(0, LOADCELL_A_DT, LOADCELL_A_SCK, LOADCELL_A_CAL, "A");
    configureChannel(1, LOADCELL_B_DT, LOADCELL_B_SCK, LOADCELL_B_CAL, "B");
    configureChannel(2, LOADCELL_C_DT, LOADCELL_C_SCK, LOADCELL_C_CAL, "C");

    for (uint8_t i = 0; i < LOADCELL_COUNT; ++i) {
      LoadCellChannel &ch = channels[i];
      ch.scale.begin(ch.dtPin, ch.sckPin);
      ch.scale.set_scale(ch.calFactor);

      Serial.print(F("Load cell "));
      Serial.print(ch.label);
      Serial.print(F(": waiting for HX711 on DT="));
      Serial.print(ch.dtPin);
      Serial.print(F(" SCK="));
      Serial.println(ch.sckPin);

      const unsigned long waitStartMs = millis();
      while (!ch.scale.is_ready()) {
        if (millis() - waitStartMs > 5000UL) {
          Serial.print(F("[ERROR] HX711 channel "));
          Serial.print(ch.label);
          Serial.println(F(" not responding. Check wiring."));
          return false;
        }
      }
    }

    Serial.println(F("Taring all load cells — keep cables relaxed (zero tension)..."));
    if (!tareAllBlocking()) {
      return false;
    }

    Serial.println(F("Load cell tare complete."));
    return true;
  }

  // Blocking tare used only during setup (motors are not running yet).
  bool tareAllBlocking() {
    for (uint8_t i = 0; i < LOADCELL_COUNT; ++i) {
      LoadCellChannel &ch = channels[i];

      const unsigned long waitStartMs = millis();
      while (!ch.scale.is_ready()) {
        if (millis() - waitStartMs > 5000UL) {
          Serial.print(F("[ERROR] Tare timeout on channel "));
          Serial.println(ch.label);
          return false;
        }
      }

      ch.scale.tare(TARE_SAMPLE_COUNT);
      ch.tensionG = 0.0f;
      ch.tareActive = false;
      ch.tareSamplesCollected = 0;
      ch.tareReadingSum = 0;
    }
    return true;
  }

  // Queue a non-blocking tare for all channels (serial command 't').
  void requestTareAll() {
    for (uint8_t i = 0; i < LOADCELL_COUNT; ++i) {
      LoadCellChannel &ch = channels[i];
      ch.tareActive = true;
      ch.tareSamplesCollected = 0;
      ch.tareReadingSum = 0;
    }
    tareAllRequested = true;
    overTensionLatched = false;
    Serial.println(F("Taring all load cells (non-blocking)..."));
  }

  // Poll each HX711 when ready. Never blocks the main loop.
  void updateReadings() {
    for (uint8_t i = 0; i < LOADCELL_COUNT; ++i) {
      LoadCellChannel &ch = channels[i];

      if (!ch.scale.is_ready()) {
        continue;
      }

      if (ch.tareActive) {
        // Accumulate raw offset-subtracted readings for running average tare.
        ch.tareReadingSum += ch.scale.read();
        ch.tareSamplesCollected++;

        if (ch.tareSamplesCollected >= TARE_SAMPLE_COUNT) {
          const long newOffset = ch.tareReadingSum / static_cast<long>(TARE_SAMPLE_COUNT);
          ch.scale.set_offset(newOffset);
          ch.tensionG = 0.0f;
          ch.tareActive = false;
          ch.tareSamplesCollected = 0;
          ch.tareReadingSum = 0;

          Serial.print(F("Tare complete — channel "));
          Serial.println(ch.label);
        }
        continue;
      }

      // is_ready() was true; get_units(1) performs a single conversion read.
      ch.tensionG = ch.scale.get_units(1);
    }

    if (tareAllRequested) {
      bool anyActive = false;
      for (uint8_t i = 0; i < LOADCELL_COUNT; ++i) {
        if (channels[i].tareActive) {
          anyActive = true;
          break;
        }
      }
      if (!anyActive) {
        tareAllRequested = false;
        Serial.println(F("All load cells tared."));
      }
    }
  }

  // Returns true if any channel exceeds MAX_TENSION_G (uses absolute value so
  // inverted wiring still triggers safety).
  bool anyOverTension() const {
    for (uint8_t i = 0; i < LOADCELL_COUNT; ++i) {
      if (fabsf(channels[i].tensionG) > MAX_TENSION_G) {
        return true;
      }
    }
    return false;
  }

  // Print stiffness-profile CSV line: positions + tensions on one row.
  void printTelemetry(long posA, long posB, long posC) {
  char buf[128];
  snprintf(buf, sizeof(buf),
    "TELEMETRY: %ld, %ld, %ld, %.2f, %.2f, %.2f",
    posA, posB, posC,
    channels[0].tensionG, channels[1].tensionG, channels[2].tensionG);
  Serial.println(buf);                          // existing behaviour
  wsServer.broadcastTXT(buf);                   // <- new: send to all dashboard clients
}

  void serviceTelemetry(long posA, long posB, long posC) {
    const unsigned long nowMs = millis();
    if (nowMs - lastTelemetryMs < TELEMETRY_INTERVAL_MS) {
      return;
    }
    lastTelemetryMs = nowMs;
    printTelemetry(posA, posB, posC);
  }
};

// =============================================================================
// Motor globals
// =============================================================================

Preferences preferences;

AccelStepper motorA(AccelStepper::DRIVER, MOTOR_A_STEP, MOTOR_A_DIR);
AccelStepper motorB(AccelStepper::DRIVER, MOTOR_B_STEP, MOTOR_B_DIR);
AccelStepper motorC(AccelStepper::DRIVER, MOTOR_C_STEP, MOTOR_C_DIR);

LoadCellSystem loadCells;

long poseTargets[POSE_COUNT][3];

State currentState = IDLE;
char lastCommandedPose = 'h';
long currentJogSize = 50;
bool movingToHome = false;
bool pendingPrefsSave = false;
PoseIndex pendingSavePose = POSE_HOME;

uint8_t demoIndex = 0;
DemoPhase demoPhase = DEMO_PHASE_GO_POSE;
unsigned long demoPauseStartMs = 0;

// =============================================================================
// Pose / NVS helpers
// =============================================================================

static void forceHomeTargetsZero() {
  poseTargets[POSE_HOME][0] = 0;
  poseTargets[POSE_HOME][1] = 0;
  poseTargets[POSE_HOME][2] = 0;
}

static void loadDefaultPoses() {
  for (uint8_t pose = 0; pose < POSE_COUNT; ++pose) {
    for (uint8_t motor = 0; motor < 3; ++motor) {
      poseTargets[pose][motor] = DEFAULT_POSE_TARGETS[pose][motor];
    }
  }
}

static bool loadPosesFromPreferences() {
  if (!preferences.begin(PREFS_NAMESPACE, true)) {
    return false;
  }

  const uint32_t magic = preferences.getUInt(PREFS_KEY_MAGIC, 0);
  const uint8_t version = preferences.getUChar(PREFS_KEY_VERSION, 0);
  const size_t storedLength = preferences.getBytesLength(PREFS_KEY_POSES);
  preferences.end();

  if (magic != PREFS_MAGIC || version != PREFS_VERSION) {
    return false;
  }

  if (storedLength != sizeof(poseTargets)) {
    return false;
  }

  if (!preferences.begin(PREFS_NAMESPACE, true)) {
    return false;
  }

  const size_t readLength = preferences.getBytes(
    PREFS_KEY_POSES,
    poseTargets,
    sizeof(poseTargets)
  );
  preferences.end();

  if (readLength != sizeof(poseTargets)) {
    return false;
  }

  forceHomeTargetsZero();
  return true;
}

static void writePosesToPreferences() {
  forceHomeTargetsZero();

  if (!preferences.begin(PREFS_NAMESPACE, false)) {
    Serial.println(F("NVS open failed — poses not saved."));
    return;
  }

  preferences.putUInt(PREFS_KEY_MAGIC, PREFS_MAGIC);
  preferences.putUChar(PREFS_KEY_VERSION, PREFS_VERSION);
  preferences.putBytes(PREFS_KEY_POSES, poseTargets, sizeof(poseTargets));
  preferences.end();
}

// =============================================================================
// Motor control helpers
// =============================================================================

static void configureMotor(AccelStepper &motor) {
  motor.setMaxSpeed(MAX_MOTOR_SPEED);
  motor.setAcceleration(MOTOR_ACCELERATION);
  motor.setCurrentPosition(0);
}

static bool motorsAreIdle() {
  return motorA.distanceToGo() == 0
      && motorB.distanceToGo() == 0
      && motorC.distanceToGo() == 0;
}

static void applyMotorTargets(long targetA, long targetB, long targetC) {
  motorA.moveTo(targetA);
  motorB.moveTo(targetB);
  motorC.moveTo(targetC);
}

static bool charToPoseIndex(char command, PoseIndex &pose) {
  switch (command) {
    case 'h': pose = POSE_HOME;        return true;
    case 'f': pose = POSE_FRONT;       return true;
    case 'g': pose = POSE_FRONT_RIGHT; return true;
    case 'r': pose = POSE_RIGHT;       return true;
    case 'i': pose = POSE_BACK_RIGHT;  return true;
    case 'b': pose = POSE_BACK;        return true;
    case 'j': pose = POSE_BACK_LEFT;   return true;
    case 'l': pose = POSE_LEFT;        return true;
    case 'u': pose = POSE_FRONT_LEFT;  return true;
    default:  return false;
  }
}

static void lockMotorsAtHome() {
  motorA.setCurrentPosition(0);
  motorB.setCurrentPosition(0);
  motorC.setCurrentPosition(0);
  applyMotorTargets(0, 0, 0);
}

static void runAllMotors() {
  motorA.run();
  motorB.run();
  motorC.run();
}

static void resetDemoState() {
  demoIndex = 0;
  demoPhase = DEMO_PHASE_GO_POSE;
  demoPauseStartMs = 0;
}

static void cancelDemo(bool announce) {
  if (currentState == DEMO && announce) {
    Serial.println(F("DEMO cancelled."));
  }

  resetDemoState();

  if (currentState == DEMO) {
    currentState = IDLE;
    movingToHome = false;
  }
}

static void printWelcomeMenu() {
  Serial.println();
  Serial.println(F("=== Cable-Driven Soft Arm — Motor + Load Cells (ESP32) ==="));
  Serial.println(F("800 steps/rev | AccelStepper (independent axes)"));
  Serial.print(F("Max speed: "));
  Serial.print(MAX_MOTOR_SPEED, 0);
  Serial.print(F(" steps/sec | Acceleration: "));
  Serial.print(MOTOR_ACCELERATION, 0);
  Serial.println(F(" steps/sec^2"));
  Serial.print(F("Over-tension limit: "));
  Serial.print(MAX_TENSION_G, 0);
  Serial.println(F(" g (auto e-stop)"));
  Serial.println();
  Serial.println(F("Pose commands:"));
  Serial.println(F("  h = HOME          (0, 0, 0)"));
  Serial.println(F("  f = FRONT"));
  Serial.println(F("  g = FRONT_RIGHT"));
  Serial.println(F("  r = RIGHT"));
  Serial.println(F("  i = BACK_RIGHT"));
  Serial.println(F("  b = BACK"));
  Serial.println(F("  j = BACK_LEFT"));
  Serial.println(F("  l = LEFT"));
  Serial.println(F("  u = FRONT_LEFT"));
  Serial.println(F("  8 = DEMONSTRATION (cycle all 8 directions)"));
  Serial.println();
  Serial.println(F("Jog (individual motor, non-blocking):"));
  Serial.print(F("  Q/A = Motor A +/- "));
  Serial.print(currentJogSize);
  Serial.println(F(" steps"));
  Serial.print(F("  W/S = Motor B +/- "));
  Serial.print(currentJogSize);
  Serial.println(F(" steps"));
  Serial.print(F("  E/D = Motor C +/- "));
  Serial.print(currentJogSize);
  Serial.println(F(" steps"));
  Serial.println(F("  1/2/3/4 = Jog step size 20 / 50 / 100 / 200"));
  Serial.println();
  Serial.println(F("Utility:"));
  Serial.println(F("  Z = SET ZERO / TARE (current position -> 0, 0, 0)"));
  Serial.println(F("  M = MEMORIZE last commanded pose to NVS"));
  Serial.println(F("  t = TARE all load cells (zero cable tension reference)"));
  Serial.println(F("  s = EMERGENCY STOP (hold current position)"));
  Serial.println(F("  p = PRINT positions"));
  Serial.println();
  Serial.println(F("Telemetry (every 250 ms):"));
  Serial.println(F("  TELEMETRY: PosA, PosB, PosC, TenA, TenB, TenC"));
  Serial.println();
  Serial.println(F("Ready."));
}

static void printPositions() {
  Serial.print(F("Position [A, B, C]: "));
  Serial.print(motorA.currentPosition());
  Serial.print(F(", "));
  Serial.print(motorB.currentPosition());
  Serial.print(F(", "));
  Serial.println(motorC.currentPosition());
}

static void setJogSize(long size) {
  currentJogSize = size;
  Serial.print(F("Jog step size set to "));
  Serial.println(currentJogSize);
}

static void getPoseTargets(PoseIndex pose, long &targetA, long &targetB, long &targetC) {
  if (pose == POSE_HOME) {
    forceHomeTargetsZero();
    targetA = 0;
    targetB = 0;
    targetC = 0;
    return;
  }

  targetA = poseTargets[pose][0];
  targetB = poseTargets[pose][1];
  targetC = poseTargets[pose][2];
}

static void haltMotorsSmoothly() {
  cancelDemo(true);
  motorA.moveTo(motorA.currentPosition());
  motorB.moveTo(motorB.currentPosition());
  motorC.moveTo(motorC.currentPosition());
  currentState = IDLE;
  movingToHome = false;
}

static void startMoveToPose(char command, PoseIndex pose) {
  if (pose >= POSE_COUNT) {
    return;
  }

  cancelDemo(true);

  lastCommandedPose = command;
  movingToHome = (pose == POSE_HOME);

  long targetA;
  long targetB;
  long targetC;
  getPoseTargets(pose, targetA, targetB, targetC);

  applyMotorTargets(targetA, targetB, targetC);
  currentState = MOVING;

  Serial.print(F("Moving to "));
  Serial.print(POSE_NAMES[pose]);
  Serial.print(F(" -> ["));
  Serial.print(targetA);
  Serial.print(F(", "));
  Serial.print(targetB);
  Serial.print(F(", "));
  Serial.print(targetC);
  Serial.println(F("]"));
}

static void beginDemoMoveToCurrentPose() {
  const PoseIndex pose = DEMO_SEQUENCE[demoIndex];
  lastCommandedPose = DEMO_COMMANDS[demoIndex];
  movingToHome = false;

  long targetA;
  long targetB;
  long targetC;
  getPoseTargets(pose, targetA, targetB, targetC);
  applyMotorTargets(targetA, targetB, targetC);

  Serial.print(F("DEMO: moving to "));
  Serial.print(POSE_NAMES[pose]);
  Serial.print(F(" -> ["));
  Serial.print(targetA);
  Serial.print(F(", "));
  Serial.print(targetB);
  Serial.print(F(", "));
  Serial.print(targetC);
  Serial.println(F("]"));
}

static void startDemo() {
  cancelDemo(false);
  resetDemoState();
  currentState = DEMO;
  demoPhase = DEMO_PHASE_GO_POSE;
  Serial.println(F("DEMO: starting 8-direction sequence..."));
  beginDemoMoveToCurrentPose();
}

static void processDemoSequence() {
  if (demoPhase == DEMO_PHASE_PAUSE_POSE || demoPhase == DEMO_PHASE_PAUSE_HOME) {
    if (millis() - demoPauseStartMs < DEMO_PAUSE_MS) {
      return;
    }

    if (demoPhase == DEMO_PHASE_PAUSE_POSE) {
      movingToHome = true;
      forceHomeTargetsZero();
      applyMotorTargets(0, 0, 0);
      demoPhase = DEMO_PHASE_GO_HOME;
      Serial.println(F("DEMO: returning to HOME..."));
    } else {
      demoIndex++;

      if (demoIndex >= 8) {
        currentState = IDLE;
        movingToHome = false;
        resetDemoState();
        Serial.println(F("DEMO: sequence complete."));
        printPositions();
        return;
      }

      demoPhase = DEMO_PHASE_GO_POSE;
      beginDemoMoveToCurrentPose();
    }

    return;
  }

  if (!motorsAreIdle()) {
    return;
  }

  if (demoPhase == DEMO_PHASE_GO_POSE) {
    Serial.print(F("DEMO: holding at "));
    Serial.println(POSE_NAMES[DEMO_SEQUENCE[demoIndex]]);
    demoPauseStartMs = millis();
    demoPhase = DEMO_PHASE_PAUSE_POSE;
  } else if (demoPhase == DEMO_PHASE_GO_HOME) {
    lockMotorsAtHome();
    movingToHome = false;
    Serial.println(F("DEMO: holding at HOME"));
    demoPauseStartMs = millis();
    demoPhase = DEMO_PHASE_PAUSE_HOME;
  }
}

static void jogMotor(AccelStepper &motor, long delta) {
  cancelDemo(true);
  motorA.moveTo(motorA.currentPosition());
  motorB.moveTo(motorB.currentPosition());
  motorC.moveTo(motorC.currentPosition());
  currentState = IDLE;
  movingToHome = false;
  motor.moveTo(motor.currentPosition() + delta);
}

static void setZeroTare() {
  cancelDemo(true);

  motorA.setCurrentPosition(0);
  motorB.setCurrentPosition(0);
  motorC.setCurrentPosition(0);
  forceHomeTargetsZero();
  applyMotorTargets(0, 0, 0);
  currentState = IDLE;
  movingToHome = false;

  Serial.println(F("ZERO set — current position is now [0, 0, 0]."));
  printPositions();
}

static void emergencyStop() {
  const long posA = motorA.currentPosition();
  const long posB = motorB.currentPosition();
  const long posC = motorC.currentPosition();

  cancelDemo(true);

  motorA.setCurrentPosition(posA);
  motorB.setCurrentPosition(posB);
  motorC.setCurrentPosition(posC);
  applyMotorTargets(posA, posB, posC);

  currentState = IDLE;
  movingToHome = false;

  Serial.println(F("EMERGENCY STOP — holding position."));
  printPositions();
}

static void printSavedConfirmation(PoseIndex pose) {
  Serial.print(F("Saved new targets for "));
  Serial.print(POSE_NAMES[pose]);
  Serial.print(F(": A="));
  Serial.print(poseTargets[pose][0]);
  Serial.print(F(", B="));
  Serial.print(poseTargets[pose][1]);
  Serial.print(F(", C="));
  Serial.println(poseTargets[pose][2]);
}

static void memorizeLastPose() {
  PoseIndex pose;

  if (!charToPoseIndex(lastCommandedPose, pose)) {
    Serial.println(F("No valid pose commanded yet — send f/g/r/i/b/j/l/u or h first."));
    return;
  }

  if (pose == POSE_HOME) {
    Serial.println(F("HOME is fixed at [0, 0, 0] and cannot be memorized."));
    return;
  }

  poseTargets[pose][0] = motorA.currentPosition();
  poseTargets[pose][1] = motorB.currentPosition();
  poseTargets[pose][2] = motorC.currentPosition();

  if (currentState == MOVING || currentState == DEMO || !motorsAreIdle()) {
    pendingSavePose = pose;
    pendingPrefsSave = true;
    Serial.println(F("NVS write queued until motors stop."));
    return;
  }

  writePosesToPreferences();
  printSavedConfirmation(pose);
}

static void processPendingPrefsSave() {
  if (!pendingPrefsSave || !motorsAreIdle()) {
    return;
  }

  if (currentState == MOVING || currentState == DEMO) {
    return;
  }

  writePosesToPreferences();
  printSavedConfirmation(pendingSavePose);
  pendingPrefsSave = false;
}

// =============================================================================
// Load cell safety + telemetry (called from loop after motor.run())
// =============================================================================

static void checkOverTensionSafety() {
  if (!loadCells.anyOverTension()) {
    loadCells.overTensionLatched = false;
    return;
  }

  // Latch so we e-stop once per over-tension event, not every loop iteration.
  if (loadCells.overTensionLatched) {
    return;
  }

  loadCells.overTensionLatched = true;

  Serial.println(F("[CRITICAL] Over-tension!"));
  Serial.print(F("  TenA="));
  Serial.print(loadCells.channels[0].tensionG, 2);
  Serial.print(F(" g  TenB="));
  Serial.print(loadCells.channels[1].tensionG, 2);
  Serial.print(F(" g  TenC="));
  Serial.print(loadCells.channels[2].tensionG, 2);
  Serial.println(F(" g"));

  emergencyStop();
}

// =============================================================================
// Serial command handler
// =============================================================================
static void handleCommandChar(char command) {
  switch (command) {
    case 'f': startMoveToPose('f', POSE_FRONT); break;
    case 'g': startMoveToPose('g', POSE_FRONT_RIGHT); break;
    case 'r': startMoveToPose('r', POSE_RIGHT); break;
    case 'i': startMoveToPose('i', POSE_BACK_RIGHT); break;
    case 'b': startMoveToPose('b', POSE_BACK); break;
    case 'j': startMoveToPose('j', POSE_BACK_LEFT); break;
    case 'l': startMoveToPose('l', POSE_LEFT); break;
    case 'u': startMoveToPose('u', POSE_FRONT_LEFT); break;
    case 'h': startMoveToPose('h', POSE_HOME); break;
    case '8': startDemo(); break;
    case '1': setJogSize(20); break;
    case '2': setJogSize(50); break;
    case '3': setJogSize(100); break;
    case '4': setJogSize(200); break;
    case 'Q': jogMotor(motorA,  currentJogSize); break;
    case 'A': jogMotor(motorA, -currentJogSize); break;
    case 'W': jogMotor(motorB,  currentJogSize); break;
    case 'S': jogMotor(motorB, -currentJogSize); break;
    case 'E': jogMotor(motorC,  currentJogSize); break;
    case 'D': jogMotor(motorC, -currentJogSize); break;
    case 'M': memorizeLastPose(); break;
    case 'Z': setZeroTare(); break;
    case 't': loadCells.requestTareAll(); break;
    case 's': emergencyStop(); break;
    case 'p': printPositions(); break;
    default: break;
  }
}


static void readSerial() {
  while (Serial.available() > 0) {
    const char command = static_cast<char>(Serial.read());

    switch (command) {
      case 'f': startMoveToPose('f', POSE_FRONT);       break;
      case 'g': startMoveToPose('g', POSE_FRONT_RIGHT); break;
      case 'r': startMoveToPose('r', POSE_RIGHT);       break;
      case 'i': startMoveToPose('i', POSE_BACK_RIGHT);  break;
      case 'b': startMoveToPose('b', POSE_BACK);        break;
      case 'j': startMoveToPose('j', POSE_BACK_LEFT);   break;
      case 'l': startMoveToPose('l', POSE_LEFT);        break;
      case 'u': startMoveToPose('u', POSE_FRONT_LEFT);  break;
      case 'h': startMoveToPose('h', POSE_HOME);        break;
      case '8': startDemo();                            break;
      case '1': setJogSize(20);                         break;
      case '2': setJogSize(50);                         break;
      case '3': setJogSize(100);                        break;
      case '4': setJogSize(200);                        break;
      case 'Q': jogMotor(motorA,  currentJogSize);      break;
      case 'A': jogMotor(motorA, -currentJogSize);      break;
      case 'W': jogMotor(motorB,  currentJogSize);      break;
      case 'S': jogMotor(motorB, -currentJogSize);      break;
      case 'E': jogMotor(motorC,  currentJogSize);      break;
      case 'D': jogMotor(motorC, -currentJogSize);      break;
      case 'M': memorizeLastPose();                     break;
      case 'Z': setZeroTare();                          break;
      case 't': loadCells.requestTareAll();             break;
      case 's': emergencyStop();                        break;
      case 'p': printPositions();                       break;
      case '\n':
      case '\r':
        break;
      default:
        Serial.print(F("Unknown command: '"));
        Serial.print(command);
        Serial.println(F("'"));
        break;
    }
  }
}

// =============================================================================
// Arduino entry points
// =============================================================================

void setup() {
  Serial.begin(115200);
  
  WiFi.mode(WIFI_STA);
WiFi.begin(WIFI_SSID, WIFI_PASS);
Serial.print("Connecting to Wi-Fi");
while (WiFi.status() != WL_CONNECTED) { delay(300); Serial.print("."); }
Serial.print("\nESP32 IP: ");
Serial.println(WiFi.localIP());   // <- WRITE THIS DOWN, you'll paste it in the dashboard

// HTTP endpoint: /cmd?c=<char>
httpServer.on("/cmd", [](){
  if (!httpServer.hasArg("c")) { httpServer.send(400, "text/plain", "missing c"); return; }
  String c = httpServer.arg("c");
  if (c.length() < 1)         { httpServer.send(400, "text/plain", "empty c");   return; }
  // CORS so the browser can call us from anywhere
  httpServer.sendHeader("Access-Control-Allow-Origin", "*");
  // Feed the character into your existing serial handler (same switch in readSerial)
  // Easiest: just inject it into the Serial RX path — or copy your switch into a helper.
  handleCommandChar(c.charAt(0));      // <- see helper below
  httpServer.send(200, "text/plain", "ok");
});
httpServer.begin();

wsServer.begin();


  configureMotor(motorA);
  configureMotor(motorB);
  configureMotor(motorC);

  loadDefaultPoses();
  forceHomeTargetsZero();

  if (loadPosesFromPreferences()) {
    Serial.println(F("Loaded calibrated poses from NVS."));
  } else {
    Serial.println(F("Using default hardcoded poses."));
  }

  if (!loadCells.begin()) {
    Serial.println(F("[WARN] Load cell init incomplete — check wiring."));
  }

  printWelcomeMenu();
}

void loop() {
  // ── Priority 1: keep steppers serviced as fast as possible ───────────────
  runAllMotors();

  httpServer.handleClient();
  wsServer.loop();
 
  // ── Priority 2: serial commands ──────────────────────────────────────────
  readSerial();

  // ── Priority 3: non-blocking HX711 polling (is_ready gate inside) ────────
  loadCells.updateReadings();

  // ── Priority 4: over-tension kill switch ─────────────────────────────────
  checkOverTensionSafety();

  // ── Priority 5: demo / move state machine ────────────────────────────────
  if (currentState == DEMO) {
    processDemoSequence();
  } else if (currentState == MOVING && motorsAreIdle()) {
    currentState = IDLE;

    if (movingToHome) {
      lockMotorsAtHome();
      movingToHome = false;
      Serial.println(F("HOME complete — locked at [0, 0, 0]."));
    } else {
      Serial.println(F("Move complete."));
    }

    printPositions();
  }

  processPendingPrefsSave();

  // ── Priority 6: stiffness-profile telemetry (250 ms CSV) ─────────────────
  loadCells.serviceTelemetry(
    motorA.currentPosition(),
    motorB.currentPosition(),
    motorC.currentPosition()
  );
}
