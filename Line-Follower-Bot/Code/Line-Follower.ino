/*
  ============================================================
  ESP32 DISCRETE RULE-BASED LINE FOLLOWER
  ============================================================
  Sensor Order : FL L C R FR
  1 = Black Line, 0 = White Surface

  Motor Driver Pins:
    LEFT  MOTOR : IN1=14, IN2=27, ENA=13 (PWM)
    RIGHT MOTOR : IN3=25, IN4=26, ENB=33 (PWM)

  Sensor Pins:
    FL=18  L=15  C=16  R=17  FR=19
  ============================================================
*/

// ================= PIN DEFINITIONS =================
#define PIN_FL 18
#define PIN_L  15
#define PIN_C  16
#define PIN_R  17
#define PIN_FR 19

#define IN1 14
#define IN2 27
#define ENA 13   // Left motor PWM

#define IN3 25
#define IN4 26
#define ENB 33   // Right motor PWM

// ================= STATUS LED PINS (NEW) =================
#define GREEN_LED 4   // Robot active - heartbeat animation
#define RED_LED   2   // Finish celebration

// ================= PWM CONFIG (ESP32 LEDC - Core 3.x API) =================
// NOTE: In ESP32 Arduino Core 3.x, ledcSetup()/ledcAttachPin() were removed.
// The new API attaches PWM directly to a GPIO pin with ledcAttach(pin, freq, resBits),
// and ledcWrite() is now called with the PIN instead of a channel number.
#define PWM_FREQ       5000
#define PWM_RESOLUTION 8      // 0-255

// ================= SPEED CONSTANTS =================
const int BASE_SPEED   = 160;  // Straight line speed
const int TURN_SPEED   = 150;  // Moderate turn speed (outer wheel)
const int SLOW_SPEED   = 90;   // Inner wheel speed during soft turns
const int SHARP_SPEED  = 200;  // Aggressive turn speed
const int SEARCH_SPEED = 140;  // Rotation speed while searching for line

// ================= BEHAVIOR CONFIG =================
const bool STOP_AT_CROSS   = false;  // Cross junction (11111) behavior (brief crossing)
const unsigned long SEARCH_TIMEOUT_MS = 1500; // Max time to search for lost line

// Zigzag/acute-turn debounce (NEW): on sharp zigzag corners the line can
// briefly disappear from all sensors while the robot is still rotating
// through the corner. Instead of instantly treating 00000 as a dead end,
// we hold the last valid turning direction for this many ms first.
const unsigned long LINE_LOST_DEBOUNCE_MS = 120;

// Finish-box detection: a normal crossroad shows 11111 only briefly as the
// robot passes over it. The finish box is a large solid black square, so the
// 11111 pattern stays continuously true for much longer. We use that dwell
// time to tell the two apart.
const unsigned long FINISH_HOLD_MS = 500; // 11111 must persist this long to count as the finish box

// ================= DIRECTION ENUM =================
enum Direction {
  DIR_NONE = 0,
  DIR_LEFT,
  DIR_RIGHT,
  DIR_STRAIGHT
};

// ================= GLOBAL STATE =================
Direction lastDirection = DIR_STRAIGHT; // Last known valid movement direction
byte currentPattern = 0b00100;          // Last valid sensor pattern (default: straight)
unsigned long searchStartTime = 0;      // Timestamp when line search began
bool isSearching = false;               // Whether robot is currently searching for line

// Zigzag/acute-turn debounce state (NEW)
bool lineLostDebounceActive = false;    // true while a 00000 streak is within the debounce window
unsigned long lineLostStartTime = 0;    // when the current 00000 streak started

// Finish-box / crossroad timing state
bool crossTimerActive = false;    // true while pattern has been continuously 11111
unsigned long crossStartTime = 0; // when the current 11111 streak started
bool robotFinished = false;       // latched true once the finish box is confirmed

// ================= STATUS LED STATE (NEW) =================
int greenHeartbeatState = 0;            // Current stage of the green heartbeat animation
unsigned long greenHeartbeatTimer = 0;  // Timestamp of last green LED state change
bool finishSequenceDone = false;        // Ensures finishRedSequence() runs only once

// ================= SETUP =================
void setup() {
  Serial.begin(115200);

  // Sensor pins
  pinMode(PIN_FL, INPUT);
  pinMode(PIN_L,  INPUT);
  pinMode(PIN_C,  INPUT);
  pinMode(PIN_R,  INPUT);
  pinMode(PIN_FR, INPUT);

  // Motor direction pins
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  // Status LED pins (NEW)
  pinMode(GREEN_LED, OUTPUT);
  pinMode(RED_LED, OUTPUT);
  digitalWrite(GREEN_LED, LOW);
  digitalWrite(RED_LED, LOW);

  // Boot self-test (NEW): flashes both LEDs once so a wiring/pin problem
  // is obvious immediately, before the heartbeat/line-following logic
  // even starts. Safe to block here since the robot has not moved yet.
  digitalWrite(GREEN_LED, HIGH);
  digitalWrite(RED_LED, HIGH);
  delay(300);
  digitalWrite(GREEN_LED, LOW);
  digitalWrite(RED_LED, LOW);
  delay(300);

  greenHeartbeatTimer = millis();

  // PWM setup (ESP32 Core 3.x LEDC API - attach PWM directly to the pin)
  ledcAttach(ENA, PWM_FREQ, PWM_RESOLUTION);
  ledcAttach(ENB, PWM_FREQ, PWM_RESOLUTION);

  stopRobot();
  Serial.println("ESP32 Line Follower Initialized.");
}

// ================= MAIN LOOP =================
void loop() {
  // Once the finish box has been confirmed, stay stopped forever
  // (only a hardware reset of the ESP32 clears this).
  if (robotFinished) {
    stopRobot();
    if (!finishSequenceDone) {           // NEW: run celebration once
      finishRedSequence();
      finishSequenceDone = true;
    }
    return;
  }

  updateGreenHeartbeat();  // NEW: non-blocking green heartbeat while robot is active

  byte pattern = readSensors();
  executePattern(pattern);
  delay(5); // Small loop delay for stability
}

// ============================================================
// SENSOR READING
// ============================================================

// Reads all 5 sensors and returns them as a single value for logging
byte readSensors() {
  return getPattern();
}

// Builds a 5-bit pattern: bit4=FL, bit3=L, bit2=C, bit1=R, bit0=FR
byte getPattern() {
  byte fl = digitalRead(PIN_FL);
  byte l  = digitalRead(PIN_L);
  byte c  = digitalRead(PIN_C);
  byte r  = digitalRead(PIN_R);
  byte fr = digitalRead(PIN_FR);

  byte pattern = (fl << 4) | (l << 3) | (c << 2) | (r << 1) | fr;
  return pattern;
}

// Utility: print pattern as a 5-char binary string
String patternToString(byte pattern) {
  String s = "";
  for (int i = 4; i >= 0; i--) {
    s += ((pattern >> i) & 0x01) ? "1" : "0";
  }
  return s;
}

// ============================================================
// MOTOR PRIMITIVES
// ============================================================

void setLeftMotor(int speed, bool forwardDir) {
  speed = constrain(speed, 0, 255);
  digitalWrite(IN1, forwardDir ? HIGH : LOW);
  digitalWrite(IN2, forwardDir ? LOW  : HIGH);
  ledcWrite(ENA, speed); // Core 3.x: ledcWrite() takes the pin, not a channel
}

void setRightMotor(int speed, bool forwardDir) {
  speed = constrain(speed, 0, 255);
  digitalWrite(IN3, forwardDir ? HIGH : LOW);
  digitalWrite(IN4, forwardDir ? LOW  : HIGH);
  ledcWrite(ENB, speed); // Core 3.x: ledcWrite() takes the pin, not a channel
}

// ============================================================
// MOVEMENT FUNCTIONS
// ============================================================

// Drive straight at base speed
void forward() {
  setLeftMotor(BASE_SPEED, true);
  setRightMotor(BASE_SPEED, true);
  logAction("Straight", BASE_SPEED, BASE_SPEED);
}

// Slight left correction: slow down left motor
void softLeft() {
  setLeftMotor(SLOW_SPEED, true);
  setRightMotor(BASE_SPEED, true);
  logAction("Slight Left", SLOW_SPEED, BASE_SPEED);
  lastDirection = DIR_LEFT;
}

// Slight right correction: slow down right motor
void softRight() {
  setLeftMotor(BASE_SPEED, true);
  setRightMotor(SLOW_SPEED, true);
  logAction("Slight Right", BASE_SPEED, SLOW_SPEED);
  lastDirection = DIR_RIGHT;
}

// Moderate left turn
void left() {
  setLeftMotor(SLOW_SPEED / 2, true);
  setRightMotor(TURN_SPEED, true);
  logAction("Left", SLOW_SPEED / 2, TURN_SPEED);
  lastDirection = DIR_LEFT;
}

// Moderate right turn
void right() {
  setLeftMotor(TURN_SPEED, true);
  setRightMotor(SLOW_SPEED / 2, true);
  logAction("Right", TURN_SPEED, SLOW_SPEED / 2);
  lastDirection = DIR_RIGHT;
}

// Sharp/aggressive left turn (90 degree style, one wheel reversed slightly for pivot feel)
void sharpLeft() {
  setLeftMotor(SHARP_SPEED, false);
  setRightMotor(SHARP_SPEED, true);
  logAction("Sharp Left / 90 Left", -SHARP_SPEED, SHARP_SPEED);
  lastDirection = DIR_LEFT;
}

// Sharp/aggressive right turn (90 degree style)
void sharpRight() {
  setLeftMotor(SHARP_SPEED, true);
  setRightMotor(SHARP_SPEED, false);
  logAction("Sharp Right / 90 Right", SHARP_SPEED, -SHARP_SPEED);
  lastDirection = DIR_RIGHT;
}

// In-place rotation left (used for 90 deg turns / acute turns / searching)
void rotateLeft() {
  setLeftMotor(SEARCH_SPEED, false);
  setRightMotor(SEARCH_SPEED, true);
  logAction("Rotate Left", -SEARCH_SPEED, SEARCH_SPEED);
}

// In-place rotation right (used for 90 deg turns / acute turns / searching)
void rotateRight() {
  setLeftMotor(SEARCH_SPEED, true);
  setRightMotor(SEARCH_SPEED, false);
  logAction("Rotate Right", SEARCH_SPEED, -SEARCH_SPEED);
}

// Stop both motors
void stopRobot() {
  setLeftMotor(0, true);
  setRightMotor(0, true);
  logAction("Stop", 0, 0);
}

// ============================================================
// LINE SEARCH (LOST LINE HANDLING)
// ============================================================
// Rotates in the direction of lastDirection until center sensor
// detects the line again, or until timeout is reached.
void searchLine() {
  if (!isSearching) {
    isSearching = true;
    searchStartTime = millis();
    Serial.println("Action  : Lost Line -> Searching...");
  }

  // Timeout check
  if (millis() - searchStartTime > SEARCH_TIMEOUT_MS) {
    stopRobot();
    Serial.println("Action  : Search Timeout -> Stopped");
    return;
  }

  // Rotate based on last known direction
  if (lastDirection == DIR_LEFT) {
    rotateLeft();
  } else if (lastDirection == DIR_RIGHT) {
    rotateRight();
  } else {
    // No prior direction known: default sweep right
    rotateRight();
  }
}

// ============================================================
// PATTERN EXECUTION (CORE DECISION LOGIC)
// ============================================================
void executePattern(byte pattern) {
  Serial.print("Pattern : ");
  Serial.println(patternToString(pattern));

  // If center sensor sees the line again, exit search mode
  if (isSearching && ((pattern >> 2) & 0x01)) {
    isSearching = false;
  }

  // Track how long the sensors have continuously read all-black (11111).
  // A normal crossroad only shows this pattern briefly while the robot
  // rolls over it; only a large solid finish-box square holds it for
  // longer than FINISH_HOLD_MS.
  if (pattern != 0b11111) {
    crossTimerActive = false;
  }

  // Zigzag debounce reset (NEW): as soon as any sensor sees the line again,
  // cancel the pending dead-end debounce so normal following resumes
  // immediately on the next matching pattern.
  if (pattern != 0b00000) {
    lineLostDebounceActive = false;
  }

  switch (pattern) {

    case 0b00100: // Straight
      forward();
      lastDirection = DIR_STRAIGHT;
      break;

    case 0b00010: // Right
      right();
      break;

    case 0b00001: // Extreme Right
      rotateRight();
      logAction("Extreme Right", SEARCH_SPEED, -SEARCH_SPEED);
      lastDirection = DIR_RIGHT;
      break;

    case 0b00011: // Sharp Right / 90 Right
      sharpRight();
      break;

    case 0b00110: // Slight Right
      softRight();
      break;

    case 0b00111: // Acute Right - keep turning until center reacquires line
      sharpRight();
      logAction("Acute Right", SHARP_SPEED, -SHARP_SPEED);
      lastDirection = DIR_RIGHT;
      break;

    case 0b01000: // Left
      left();
      break;

    case 0b10000: // Extreme Left
      rotateLeft();
      logAction("Extreme Left", -SEARCH_SPEED, SEARCH_SPEED);
      lastDirection = DIR_LEFT;
      break;

    case 0b11000: // Sharp Left / 90 Left
      sharpLeft();
      break;

    case 0b01100: // Slight Left
      softLeft();
      break;

    case 0b11100: // Acute Left - keep turning until center reacquires line
      sharpLeft();
      logAction("Acute Left", -SHARP_SPEED, SHARP_SPEED);
      lastDirection = DIR_LEFT;
      break;

    case 0b01110: // Straight on Wide Line
      forward();
      lastDirection = DIR_STRAIGHT;
      break;

    case 0b01111: // T Junction Right -> RIGHT-HAND RULE: a right branch exists here, so take it
      right();
      logAction("T Junction Right (Turning Right - Right Rule)", TURN_SPEED, SLOW_SPEED / 2);
      break;

    case 0b11110: // T Junction Left -> RIGHT-HAND RULE: no right branch here, so continue straight
      forward();
      logAction("T Junction Left (Straight - No Right Branch)", BASE_SPEED, BASE_SPEED);
      lastDirection = DIR_STRAIGHT;
      break;

    case 0b11111: // Cross Junction OR Finish Box - disambiguated by dwell time
      if (!crossTimerActive) {
        crossTimerActive = true;
        crossStartTime = millis();
      }

      if (millis() - crossStartTime >= FINISH_HOLD_MS) {
        // All-black pattern has persisted long enough to be the finish box,
        // not a normal crossroad. Stop permanently.
        robotFinished = true;
        stopRobot();
        logAction("FINISH BOX REACHED - Permanent Stop", 0, 0);
      } else if (STOP_AT_CROSS) {
        stopRobot();
        logAction("Cross Junction (Stop)", 0, 0);
      } else {
        forward();
        logAction("Cross Junction (Straight)", BASE_SPEED, BASE_SPEED);
      }
      lastDirection = DIR_STRAIGHT;
      break;

    case 0b00000: // Lost Line
      // --- ZIGZAG DEBOUNCE (NEW) ---
      // Acute zigzag corners can make the line briefly vanish from every
      // sensor while the robot is still rotating through the corner. Rather
      // than immediately calling searchLine() (dead-end/search behavior),
      // hold the last valid turning direction for LINE_LOST_DEBOUNCE_MS
      // first. If the line reappears within that window, the reset above
      // clears lineLostDebounceActive and normal following resumes on the
      // very next loop. Only if 00000 persists for the full debounce
      // window do we fall through to the existing, unmodified searchLine().
      if (!lineLostDebounceActive) {
        lineLostDebounceActive = true;
        lineLostStartTime = millis();
      }

      if (millis() - lineLostStartTime < LINE_LOST_DEBOUNCE_MS) {
        // Still within debounce window: keep steering in the last known
        // direction instead of declaring a dead end.
        switch (lastDirection) {
          case DIR_LEFT:
            left();
            break;
          case DIR_RIGHT:
            right();
            break;
          case DIR_STRAIGHT:
          default:
            forward();
            break;
        }
      } else {
        // Debounce window elapsed with sensors still all-white: fall back
        // to the existing, unmodified dead-end/search logic.
        searchLine();
      }
      break;

    default:
      // Invalid / noisy pattern -> fall back to lastDirection
      handleInvalidPattern(pattern);
      break;
  }

  currentPattern = pattern;

  Serial.print("Direction: ");
  Serial.println(directionToString(lastDirection));
  Serial.println("--------------------------------------");
}

// ============================================================
// INVALID / NOISY PATTERN HANDLER
// ============================================================
// Maps any physically-invalid combination to the nearest valid
// action based on lastDirection, keeping the robot stable.
void handleInvalidPattern(byte pattern) {
  Serial.print("Action  : Invalid Pattern (");
  Serial.print(patternToString(pattern));
  Serial.println(") -> Using lastDirection");

  switch (lastDirection) {
    case DIR_LEFT:
      left();
      break;
    case DIR_RIGHT:
      right();
      break;
    case DIR_STRAIGHT:
    default:
      forward();
      break;
  }
}

// ============================================================
// STATUS LED FUNCTIONS (NEW)
// ============================================================

// Non-blocking green "heartbeat" animation for GREEN_LED, driven by millis().
// Pattern: ON 120ms -> OFF 120ms -> ON 120ms -> OFF 900ms -> repeat.
// Must be called every loop() iteration while the robot is active so it
// never blocks or delays the line-following logic.
void updateGreenHeartbeat() {
  unsigned long now = millis();

  switch (greenHeartbeatState) {
    case 0: // ON 120 ms
      digitalWrite(GREEN_LED, HIGH);
      if (now - greenHeartbeatTimer >= 120) {
        greenHeartbeatState = 1;
        greenHeartbeatTimer = now;
      }
      break;

    case 1: // OFF 120 ms
      digitalWrite(GREEN_LED, LOW);
      if (now - greenHeartbeatTimer >= 120) {
        greenHeartbeatState = 2;
        greenHeartbeatTimer = now;
      }
      break;

    case 2: // ON 120 ms
      digitalWrite(GREEN_LED, HIGH);
      if (now - greenHeartbeatTimer >= 120) {
        greenHeartbeatState = 3;
        greenHeartbeatTimer = now;
      }
      break;

    case 3: // OFF 900 ms
      digitalWrite(GREEN_LED, LOW);
      if (now - greenHeartbeatTimer >= 900) {
        greenHeartbeatState = 0;
        greenHeartbeatTimer = now;
      }
      break;
  }
}

// Finish-box celebration sequence for RED_LED. Called exactly once, only
// after robotFinished has been latched and stopRobot() has already run,
// so blocking with delay() here does not affect line following or motors.
void finishRedSequence() {
  digitalWrite(GREEN_LED, LOW); // Green LED OFF permanently

  // Three quick flashes
  for (int i = 0; i < 3; i++) {
    digitalWrite(RED_LED, HIGH);
    delay(100);
    digitalWrite(RED_LED, LOW);
    delay(100);
  }

  delay(300); // Pause between quick flashes and slow flashes

  // Two slow flashes
  for (int i = 0; i < 2; i++) {
    digitalWrite(RED_LED, HIGH);
    delay(400);
    digitalWrite(RED_LED, LOW);
    delay(400);
  }

  // Solid ON for 2000 ms
  digitalWrite(RED_LED, HIGH);
  delay(2000);

  // Heartbeat ending: ON 150ms -> OFF 150ms -> ON 150ms -> OFF permanently
  digitalWrite(RED_LED, HIGH);
  delay(150);
  digitalWrite(RED_LED, LOW);
  delay(150);
  digitalWrite(RED_LED, HIGH);
  delay(150);
  digitalWrite(RED_LED, LOW); // Both LEDs OFF forever from this point on
}

// ============================================================
// DEBUG LOGGING HELPERS
// ============================================================
void logAction(const char* action, int leftPWM, int rightPWM) {
  Serial.print("Action  : ");
  Serial.println(action);
  Serial.print("Left PWM: ");
  Serial.println(leftPWM);
  Serial.print("Right PWM: ");
  Serial.println(rightPWM);
}

String directionToString(Direction d) {
  switch (d) {
    case DIR_LEFT:     return "LEFT";
    case DIR_RIGHT:    return "RIGHT";
    case DIR_STRAIGHT: return "STRAIGHT";
    default:           return "NONE";
  }
}
