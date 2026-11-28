#include <Arduino.h>

// Dual TMC2208 stepper control for ESP32-C3
// Both drivers share EN. MS1 and MS2 are wired directly to VIO (no GPIO control).
//
// Microstepping is NOT set by the pins in practice: measured travel matches 1/4
// microstepping (800 steps = 51 mm of carriage travel), so the code uses 4.
// Keep GPIO 10 disconnected from the MS lines. The TMC2208 still interpolates
// to 256 microsteps internally, so motion is smooth.

// ---------- Pin definitions ----------
const int PIN_EN   = 3;   // shared enable, ACTIVE LOW

const int carriage_STEP  = 1;
const int carriage_DIR   = 0;

const int spindle_STEP  = 6;
const int spindle_DIR   = 5;

const int farLimitSwitch_Pin = 10;
const int closeLimitSwitch_Pin = 4;

// ---------- Motor config ----------
const int   FULL_STEPS_PER_REV = 200;   // 1.8 deg motor. Use 400 for 0.9 deg motors.
const int   microsteps         = 4;     // empirical, see header comment
const int   stepsPerRev        = microsteps * FULL_STEPS_PER_REV;   // 800
const float anglePerStep       = 1.8f / (float) microsteps;         // 0.45 deg

// Measured: 800 steps moved 51 mm, so one "revolution" of 800 steps = 51.1 mm.
const float MM_PER_REV   = 51.075f;
const float STEPS_PER_MM = (float) stepsPerRev / MM_PER_REV;        // ~15.66

const long  min_pulse = 50;      // minimum half-period in microseconds
const float max_rpm   = 90.0f;
const float max_mmps  = 50.0f;

// Max carriage speed in steps/s, computed once at startup.
const long MAX_CARRIAGE_STEPS_PER_SEC = (long)(max_mmps * STEPS_PER_MM);

// ---------- Direction conventions ----------
// driveSteps() sets DIR = HIGH when forward == true.
// The original code passed !forward for both motors, so that behavior is kept here.
// Flip either constant if a motor moves the wrong way.
const bool CARRIAGE_INVERT = true;
const bool SPINDLE_INVERT  = true;

// ---------- Motor trackers (SIGNED leftover fractions of a step) ----------
float spindle_motor_remainder  = 0.0f;
float carriage_motor_remainder = 0.0f;

// ---------- Carriage Homing -----------
const float carriageSlowHomingSpeed = 15.0f; // mm/s
const float carriageFastHomingSpeed = 75.0f; // mm/s

const int stepDelay = 50;

const long endBuffer = 5; // Steps on either end to have as buffer

bool carriageHomingComplete = false;

// ----------- Physical State --------------
// Carriage position in steps from the motor side. "forward" in moveCarriage()
// means AWAY from the motor-side (close) limit switch, so forward = positive.
long stepsFromMotorSide = 0;
long carriageMaxSteps   = 0;     // usable track length in steps, set by homing
float spindleAngle = 0.0f;  // This is always assumed to start at 0

// ---------- Helpers ----------
void enableDrivers(bool on) {
  digitalWrite(PIN_EN, on ? LOW : HIGH);  // active low
}

// Integer-only stepping loop. Blocking.
// halfPeriodUs: delay between step pin edges, in microseconds.
void driveStepsUs(int stepPin, int dirPin, long steps, bool forward, unsigned long halfPeriodUs) {
  if (steps <= 0) return;
  if (halfPeriodUs < (unsigned long) min_pulse) halfPeriodUs = min_pulse;

  digitalWrite(dirPin, forward ? HIGH : LOW);
  delayMicroseconds(5);  // dir setup time

  for (long i = 0; i < steps; i++) {
    digitalWrite(stepPin, HIGH);
    delayMicroseconds(halfPeriodUs);
    digitalWrite(stepPin, LOW);
    delayMicroseconds(halfPeriodUs);
  }
}

// Float wrapper, kept so the homing and spindle code still works unchanged.
// stepsPerSec: step rate in Hz (microstep pulses per second)
void driveSteps(int stepPin, int dirPin, long steps, bool forward, float stepsPerSec) {
  if (steps <= 0 || stepsPerSec <= 0) return;
  driveStepsUs(stepPin, dirPin, steps, forward, (unsigned long)(500000.0f / stepsPerSec));
}

// ---------- Per-motor drive functions ----------

void rotateSpindleMotor(float angle, float rpm, bool clockwise) {
  if (rpm > max_rpm) rpm = max_rpm;

  float stpPerSec = (float) stepsPerRev * (rpm / 60.0f);

  // Signed target so forward/back moves cancel their rounding error.
  float exact = (clockwise ? angle : -angle) / anglePerStep + spindle_motor_remainder;
  long steps = lround(exact);
  spindle_motor_remainder = exact - (float) steps;

  if (steps == 0) return;

  bool forward = (steps > 0);
  driveSteps(spindle_STEP, spindle_DIR, labs(steps), SPINDLE_INVERT ? !forward : forward, stpPerSec);
  spindleAngle += clockwise ? angle : -angle;
}

// Moves the carriage by mm (forward = away from the motor side).
// Returns the signed number of steps actually driven.
// After homing, the move is clamped to the track [0, carriageMaxSteps].
long moveCarriage(float mm, bool forward, float mmps) {
  if (mmps <= 0.0f) return 0;            // would not move, so don't touch the trackers
  if (mmps > max_mmps) mmps = max_mmps;

  float stpPerSec = mmps * STEPS_PER_MM;

  // Signed target so forward/back moves cancel their rounding error.
  float exact = (forward ? mm : -mm) * STEPS_PER_MM + carriage_motor_remainder;
  long steps = lround(exact);
  carriage_motor_remainder = exact - (float) steps;   // also correct when steps == 0

  if (steps == 0) return 0;

  // Soft limits (only meaningful once the track has been measured).
  if (carriageHomingComplete) {
    long target = stepsFromMotorSide + steps;
    if (target < 0) {
      steps = -stepsFromMotorSide;
    } else if (target > carriageMaxSteps) {
      steps = carriageMaxSteps - stepsFromMotorSide;
    }
    if (steps == 0) return 0;
  }

  bool fwd = (steps > 0);
  driveSteps(carriage_STEP, carriage_DIR, labs(steps), CARRIAGE_INVERT ? !fwd : fwd, stpPerSec);

  if (carriageHomingComplete) {
    stepsFromMotorSide += steps;
  }
  return steps;
}

// Pure integer. Absolute move in steps from the motor side. Requires homing first.
// Does not touch carriage_motor_remainder.
void moveCarriageToSteps(long targetSteps, long stepsPerSec) {
  if (!carriageHomingComplete || stepsPerSec <= 0) return;
  if (stepsPerSec > MAX_CARRIAGE_STEPS_PER_SEC) stepsPerSec = MAX_CARRIAGE_STEPS_PER_SEC;

  if (targetSteps < 0) targetSteps = 0;
  if (targetSteps > carriageMaxSteps) targetSteps = carriageMaxSteps;

  long delta = targetSteps - stepsFromMotorSide;
  if (delta == 0) return;

  bool fwd = (delta > 0);
  driveStepsUs(carriage_STEP, carriage_DIR, labs(delta),
               CARRIAGE_INVERT ? !fwd : fwd,
               500000UL / (unsigned long) stepsPerSec);

  stepsFromMotorSide = targetSteps;
}

// mm wrapper: one multiply for position, one for speed, then all integer.
void moveCarriageToMM(float mm_position, float mmps) {
  moveCarriageToSteps(lround(mm_position * STEPS_PER_MM),
                      lround(mmps * STEPS_PER_MM));
}

// ---------- Calibration Functions --------------

void carriageHomingSequence() {

  carriageHomingComplete = false;
  float stpPerSecFast = carriageFastHomingSpeed * STEPS_PER_MM;
  float stpPerSecSlow = carriageSlowHomingSpeed * STEPS_PER_MM;

  // ------------------ Moves towards the limit switch finding it then moving off until it no longer triggers it ---------------

  while (digitalRead(closeLimitSwitch_Pin)) {
    driveSteps(carriage_STEP, carriage_DIR, 1, CARRIAGE_INVERT, stpPerSecFast);
  }

  moveCarriage(5, true, carriageSlowHomingSpeed);

  while (digitalRead(closeLimitSwitch_Pin)) {
    driveSteps(carriage_STEP, carriage_DIR, 1, CARRIAGE_INVERT, stpPerSecSlow);
  }

  while (!digitalRead(closeLimitSwitch_Pin)) {
    driveSteps(carriage_STEP, carriage_DIR, 1, !CARRIAGE_INVERT, stpPerSecSlow);
  }

  delay(500);

  long stepcount = 0;   // signed on purpose (was unsigned)

  while (digitalRead(farLimitSwitch_Pin)) {
    driveSteps(carriage_STEP, carriage_DIR, 1, !CARRIAGE_INVERT, stpPerSecSlow);
    stepcount += 1;
  }

  while (!digitalRead(farLimitSwitch_Pin)) {
    driveSteps(carriage_STEP, carriage_DIR, 1, CARRIAGE_INVERT, stpPerSecSlow);
    stepcount -= 1;
  }

  driveSteps(carriage_STEP, carriage_DIR, endBuffer, CARRIAGE_INVERT, stpPerSecSlow); // Moves the carriage inside the buffer zone

  stepsFromMotorSide = stepcount - (2 * endBuffer); // This sets the in tracking step count to be in the range of the buffer
  carriageMaxSteps   = stepsFromMotorSide;          // current position is the far end of the usable range
  carriage_motor_remainder = 0.0f;                  // position zero was redefined, old fraction is meaningless

  carriageHomingComplete = true;
}

// ---------- Calibration helper ----------
// Drives an exact number of 800-step revolutions with no mm math involved.
// revs can be fractional. rps = revolutions per second.
// Bypasses the soft limit and the position tracker, so keep revs small.
void driveRevolutions(int stepPin, int dirPin, float revs, bool forward, float rps) {
  long steps = lround(revs * (float) stepsPerRev);
  float stepsPerSec = rps * (float) stepsPerRev;

  Serial.print("Revs: ");          Serial.println(revs);
  Serial.print("Microsteps: ");    Serial.println(microsteps);
  Serial.print("Steps: ");         Serial.println(steps);
  Serial.print("Step rate Hz: ");  Serial.println(stepsPerSec);

  driveSteps(stepPin, dirPin, steps, forward, stepsPerSec);
}

// ---------- Arduino ----------
void setup() {
  Serial.begin(115200);
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 3000) { delay(10); }  // wait up to 3 s for the monitor

  pinMode(PIN_EN, OUTPUT);
  pinMode(carriage_STEP, OUTPUT);
  pinMode(carriage_DIR, OUTPUT);
  pinMode(spindle_STEP, OUTPUT);
  pinMode(spindle_DIR, OUTPUT);

  pinMode(closeLimitSwitch_Pin, INPUT_PULLUP);
  pinMode(farLimitSwitch_Pin, INPUT_PULLUP);

  enableDrivers(false);
  delay(10);
  enableDrivers(true);

  Serial.print("Microsteps: ");
  Serial.println(microsteps);
}

void loop() {
  // Intentionally empty: the calibration run happens once in setup().

  Serial.print("Distance between 0 and end (including end buffers): ");
  Serial.print((float) carriageMaxSteps / STEPS_PER_MM);
  Serial.print(" mm\n");

  while (1);
}