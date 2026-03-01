/*
 * Autonomous Rover with Obstacle Avoidance
 *
 * Drives forward until an obstacle is detected within 20cm.
 * Then looks left and right for a clear path (>40cm).
 * If neither side is clear, reverses and tries again.
 *
 * Hardware:
 *   Motors A-D via PWM on pin 13
 *   Ultrasonic HC-SR04: TRIG=17, ECHO=16
 *   Buzzer: 25 (short beep on direction change)
 */

#include <Arduino.h>

// --- Motor Pins ---
#define MotorPWM 13

#define MotorA1 15  // Forward
#define MotorA2 23  // Backward

#define MotorB1 32  // Forward
#define MotorB2 33  // Backward

#define MotorC1 4   // Forward
#define MotorC2 5   // Backward

#define MotorD1 14  // Forward
#define MotorD2 27  // Backward

// --- Ultrasonic Pins ---
#define TRIG_PIN 17
#define ECHO_PIN 16

// --- Buzzer ---
#define BUZZER_PIN 25

// --- Thresholds ---
#define OBSTACLE_CM    40.0   // Stop when this close
#define CLEARANCE_CM   60.0   // Need this much space to commit to a direction
#define TURN_TIME_MS   250    // Time for a ~90° turn
#define REVERSE_TIME_MS 1000  // Time to back up when stuck
#define MOTOR_SPEED_FAST 255  // Full speed when >50cm or out of range
#define MOTOR_SPEED_SLOW 150  // Slower speed when <50cm
#define SLOWDOWN_CM    60.0   // Distance at which to slow down

// =========================================================
//  Ultrasonic helper
// =========================================================

// Returns distance in cm, or -1 if out of range / no echo
float readDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 30000);  // ~5m max
  if (duration == 0) return -1;

  return duration * 0.0343 / 2.0;
}

// =========================================================
//  Motor helpers (same as rover.ino)
// =========================================================

void driveForward(int speed) {
  analogWrite(MotorPWM, speed);
  digitalWrite(MotorA1, HIGH); digitalWrite(MotorA2, LOW);
  digitalWrite(MotorB1, HIGH); digitalWrite(MotorB2, LOW);
  digitalWrite(MotorC1, HIGH); digitalWrite(MotorC2, LOW);
  digitalWrite(MotorD1, HIGH); digitalWrite(MotorD2, LOW);
}

void driveReverse() {
  analogWrite(MotorPWM, MOTOR_SPEED_FAST);
  digitalWrite(MotorA1, LOW); digitalWrite(MotorA2, HIGH);
  digitalWrite(MotorB1, LOW); digitalWrite(MotorB2, HIGH);
  digitalWrite(MotorC1, LOW); digitalWrite(MotorC2, HIGH);
  digitalWrite(MotorD1, LOW); digitalWrite(MotorD2, HIGH);
}

void spinLeft() {
  analogWrite(MotorPWM, MOTOR_SPEED_FAST);
  digitalWrite(MotorA1, HIGH); digitalWrite(MotorA2, LOW);
  digitalWrite(MotorB1, HIGH); digitalWrite(MotorB2, LOW);
  digitalWrite(MotorC1, LOW);  digitalWrite(MotorC2, HIGH);
  digitalWrite(MotorD1, LOW);  digitalWrite(MotorD2, HIGH);
}

void spinRight() {
  analogWrite(MotorPWM, MOTOR_SPEED_FAST);
  digitalWrite(MotorA1, LOW);  digitalWrite(MotorA2, HIGH);
  digitalWrite(MotorB1, LOW);  digitalWrite(MotorB2, HIGH);
  digitalWrite(MotorC1, HIGH); digitalWrite(MotorC2, LOW);
  digitalWrite(MotorD1, HIGH); digitalWrite(MotorD2, LOW);
}

void stopMotors() {
  digitalWrite(MotorPWM, LOW);
  digitalWrite(MotorA1, LOW); digitalWrite(MotorA2, LOW);
  digitalWrite(MotorB1, LOW); digitalWrite(MotorB2, LOW);
  digitalWrite(MotorC1, LOW); digitalWrite(MotorC2, LOW);
  digitalWrite(MotorD1, LOW); digitalWrite(MotorD2, LOW);
}

// =========================================================
//  Small buzzer beep to indicate a manoeuvre
// =========================================================

void beep(int ms) {
  digitalWrite(BUZZER_PIN, HIGH);
  delay(ms);
  digitalWrite(BUZZER_PIN, LOW);
}

// =========================================================
//  Scan helpers – turn, measure, and log
// =========================================================

// Spins left for TURN_TIME_MS, reads distance, and logs it.
// Returns distance in cm, or -1 if out of range.
float scanLeft() {
  Serial.println("Checking left...");
  spinLeft();
  delay(TURN_TIME_MS);
  stopMotors();
  delay(100);  // let sensor settle

  float dist = readDistanceCm();
  Serial.print("Left distance: ");
  if (dist < 0) Serial.println("clear (out of range)");
  else { Serial.print(dist, 1); Serial.println(" cm"); }
  return dist;
}

// Spins right for the given duration, reads distance, and logs it.
// Returns distance in cm, or -1 if out of range.
float scanRight(int turnMs) {
  Serial.println("Checking right...");
  spinRight();
  delay(turnMs);
  stopMotors();
  delay(100);  // let sensor settle

  float dist = readDistanceCm();
  Serial.print("Right distance: ");
  if (dist < 0) Serial.println("clear (out of range)");
  else { Serial.print(dist, 1); Serial.println(" cm"); }
  return dist;
}

// Returns true if the distance is considered clear
bool isClear(float dist) {
  return dist < 0 || dist > CLEARANCE_CM;
}

// =========================================================
//  Setup
// =========================================================

void setup() {
  Serial.begin(115200);

  // Motor pins
  pinMode(MotorPWM, OUTPUT);
  pinMode(MotorA1, OUTPUT); pinMode(MotorA2, OUTPUT);
  pinMode(MotorB1, OUTPUT); pinMode(MotorB2, OUTPUT);
  pinMode(MotorC1, OUTPUT); pinMode(MotorC2, OUTPUT);
  pinMode(MotorD1, OUTPUT); pinMode(MotorD2, OUTPUT);

  // Ultrasonic pins
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  // Buzzer
  pinMode(BUZZER_PIN, OUTPUT);

  delay(10000); // Wait 10s to start rover
  Serial.println("=== Autonomous Rover Starting ===");
  beep(200);
}

// =========================================================
//  Main loop – obstacle avoidance state machine
// =========================================================

void loop() {
  float dist = readDistanceCm();
  Serial.print("Distance: ");
  if (dist < 0) Serial.println("out of range");
  else { Serial.print(dist, 1); Serial.println(" cm"); }

  // ---- No obstacle (or sensor out of range) → drive forward ----
  if (dist < 0 || dist > OBSTACLE_CM) {
    if (dist > 0 && dist <= SLOWDOWN_CM) {
      // Close to an obstacle – slow down and check more often
      driveForward(MOTOR_SPEED_SLOW);
      delay(10);
    } else {
      // Clear ahead – full speed, longer between checks
      driveForward(MOTOR_SPEED_FAST);
      delay(20);
    }
    return;
  }

  // ---- Obstacle detected within 20cm ----
  Serial.println("Obstacle detected! Stopping.");
  stopMotors();
  beep(100);

  // --- 1. Look LEFT ---
  float leftDist = scanLeft();
  if (isClear(leftDist)) {
    Serial.println("Going left!");
    beep(50);
    return;  // already facing left, next loop iteration drives forward
  }

  // --- 2. Look RIGHT (undo left + 90° right) ---
  Serial.println("Left blocked.");
  float rightDist = scanRight(TURN_TIME_MS * 2);
  if (isClear(rightDist)) {
    Serial.println("Going right!");
    beep(50);
    return;  // already facing right, next loop iteration drives forward
  }

  // --- 3. Both sides blocked → straighten out, reverse, then re-scan ---
  Serial.println("Both sides blocked! Reversing...");
  // Straighten: turn left 250ms to undo the extra right turn
  spinLeft();
  delay(TURN_TIME_MS);
  stopMotors();

  beep(100);
  delay(50);
  beep(100);  // double beep = reversing

  driveReverse();
  delay(REVERSE_TIME_MS);
  stopMotors();
  delay(100);

  // --- 4. After reversing, look LEFT again ---
  Serial.println("Reverse done.");
  float revLeftDist = scanLeft();
  if (isClear(revLeftDist)) {
    Serial.println("Going left after reverse!");
    beep(50);
    return;
  }

  // --- 5. Look RIGHT ---
  Serial.println("Left still blocked.");
  float revRightDist = scanRight(TURN_TIME_MS * 2);
  if (isClear(revRightDist)) {
    Serial.println("Going right after reverse!");
    beep(50);
    return;
  }

  // --- 6. Still stuck → straighten and try the whole thing again ---
  Serial.println("Still stuck! Attempting to turn around and restart...");
  scanRight(TURN_TIME_MS);
  stopMotors();

  beep(100);
  delay(50);
  beep(100);  // double beep = fully stuck, retrying
}
