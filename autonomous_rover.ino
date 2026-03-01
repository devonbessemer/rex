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
//  Motor helpers (same as rover.ino)
// =========================================================

void driveForward(int speed, int delayMs = 0) {
  analogWrite(MotorPWM, speed);
  digitalWrite(MotorA1, HIGH); digitalWrite(MotorA2, LOW);
  digitalWrite(MotorB1, HIGH); digitalWrite(MotorB2, LOW);
  digitalWrite(MotorC1, HIGH); digitalWrite(MotorC2, LOW);
  digitalWrite(MotorD1, HIGH); digitalWrite(MotorD2, LOW);
  if (delayMs > 0) {
    delay(delayMs);
  }
}

void driveReverse(int speed, int delayMs = 0) {
  analogWrite(MotorPWM, speed);
  digitalWrite(MotorA1, LOW); digitalWrite(MotorA2, HIGH);
  digitalWrite(MotorB1, LOW); digitalWrite(MotorB2, HIGH);
  digitalWrite(MotorC1, LOW); digitalWrite(MotorC2, HIGH);
  digitalWrite(MotorD1, LOW); digitalWrite(MotorD2, HIGH);
  if (delayMs > 0) {
    delay(delayMs);
  }
}

void spinLeft(int speed, int delayMs = 0) {
  analogWrite(MotorPWM, speed);
  digitalWrite(MotorA1, HIGH); digitalWrite(MotorA2, LOW);
  digitalWrite(MotorB1, HIGH); digitalWrite(MotorB2, LOW);
  digitalWrite(MotorC1, LOW);  digitalWrite(MotorC2, HIGH);
  digitalWrite(MotorD1, LOW);  digitalWrite(MotorD2, HIGH);
  if (delayMs > 0) {
    delay(delayMs);
  }
}

void spinRight(int speed, int delayMs = 0) {
  analogWrite(MotorPWM, speed);
  digitalWrite(MotorA1, LOW);  digitalWrite(MotorA2, HIGH);
  digitalWrite(MotorB1, LOW);  digitalWrite(MotorB2, HIGH);
  digitalWrite(MotorC1, HIGH); digitalWrite(MotorC2, LOW);
  digitalWrite(MotorD1, HIGH); digitalWrite(MotorD2, LOW);
  if (delayMs > 0) {
    delay(delayMs);
  }
}

void stopMotors() {
  digitalWrite(MotorPWM, LOW);
  digitalWrite(MotorA1, LOW); digitalWrite(MotorA2, LOW);
  digitalWrite(MotorB1, LOW); digitalWrite(MotorB2, LOW);
  digitalWrite(MotorC1, LOW); digitalWrite(MotorC2, LOW);
  digitalWrite(MotorD1, LOW); digitalWrite(MotorD2, LOW);
}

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

// Will attempt to move and recalculate distance to avoid out of range issues
// Return range: 0-999
float scanAndReadDistanceCm() {
  int dist = readDistanceCm();
  for (int i = 0; i < 5 && dist < 0; i++, dist = readDistanceCm()) {
    driveForward(MOTOR_SPEED_FAST);
    delay(10);
  }

  return dist >= 0 ? dist : 999;
}

// =========================================================
//  Small buzzer beep to indicate a maneuver
// =========================================================

void beep(int ms, int count = 1) {
  for (int i = 0; i < count; i++) {
    digitalWrite(BUZZER_PIN, HIGH);
    delay(ms);
    digitalWrite(BUZZER_PIN, LOW);
    if (i + 1 < count) {
      delay(ms);
    }
  }
}

// =========================================================
//  Scan helpers – turn, measure, and log
// =========================================================

// Spins left for TURN_TIME_MS, reads distance, and logs it.
// Returns distance in cm, or -1 if out of range.
float scanDistanceAfterTurn() {
  stopMotors();
  delay(100);  // let sensor settle
  return scanAndReadDistanceCm();
}

// Returns true if the distance is considered clear
bool isClear(float dist) {
  return dist > CLEARANCE_CM;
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

  // If can't detect distance, detect if stuck or far away from obstacles
  while (dist < 0) {
    driveForward(MOTOR_SPEED_FAST);
    delay(10);
    // If stuck, continuing to read the distance quickly can potentially get us a value > 0 to confirm
    dist = readDistanceCm();
  }

  // ---- No obstacle (or sensor out of range) → drive forward ----
  if (dist > OBSTACLE_CM) {
    int forwardSpeed = dist > SLOWDOWN_CM ? MOTOR_SPEED_FAST : MOTOR_SPEED_SLOW;
    int forwardDelay = dist > SLOWDOWN_CM ? 20 : 10;
    driveForward(forwardSpeed);
    delay(forwardDelay);
    return;
  }

  // ---- Obstacle detected within 20cm ----
  Serial.println("Obstacle detected! Stopping.");
  stopMotors();
  beep(50);

  // --- 1. Look LEFT ---
  spinLeft(MOTOR_SPEED_FAST, TURN_TIME_MS);
  float leftDist = scanDistanceAfterTurn();
  if (isClear(leftDist)) {
    Serial.println("Going left!");
    beep(50);
    return;  // already facing left, next loop iteration drives forward
  }

  // --- 2. Look RIGHT (undo left + 90° right) ---
  Serial.println("Left blocked.");
  spinRight(MOTOR_SPEED_FAST, TURN_TIME_MS * 2);
  float rightDist = scanDistanceAfterTurn();
  if (isClear(rightDist)) {
    Serial.println("Going right!");
    beep(50);
    return;  // already facing right, next loop iteration drives forward
  }

  // --- 3. Both sides blocked → straighten out, reverse, then re-scan ---
  Serial.println("Both sides blocked! Reversing...");
  // Straighten: turn left 250ms to undo the extra right turn
  spinLeft(MOTOR_SPEED_FAST, TURN_TIME_MS);
  stopMotors();
  beep(50, 2);  // double beep = reversing

  driveReverse(MOTOR_SPEED_FAST, REVERSE_TIME_MS);
  stopMotors();
  delay(100);

  // --- 4. After reversing, look LEFT again ---
  Serial.println("Reverse done.");
  spinLeft(MOTOR_SPEED_FAST, TURN_TIME_MS);
  float revLeftDist = scanDistanceAfterTurn();
  if (isClear(revLeftDist)) {
    Serial.println("Going left after reverse!");
    beep(50);
    return;
  }

  // --- 5. Look RIGHT ---
  Serial.println("Left still blocked.");
  spinRight(MOTOR_SPEED_FAST, TURN_TIME_MS * 2);
  float revRightDist = scanDistanceAfterTurn();
  if (isClear(revRightDist)) {
    Serial.println("Going right after reverse!");
    beep(50);
    return;
  }

  // --- 6. Still stuck → straighten and try the whole thing again ---
  Serial.println("Still stuck! Attempting to turn around and restart...");
  spinRight(TURN_TIME_MS);
  stopMotors();
  beep(50, 3);  // triple beep = fully stuck, retrying
}
