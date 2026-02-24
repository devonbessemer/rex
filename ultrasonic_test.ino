/*
 * Ultrasonic Distance Sensor Test
 * 
 * Reads distance from the HC-SR04 ultrasonic sensor
 * and prints measurements to the Serial console.
 * 
 * Wiring:
 *   TRIG -> GPIO 17
 *   ECHO -> GPIO 16
 */

#include <DabbleESP32.h>
#include <Arduino.h>

#define TRIG_PIN 17
#define ECHO_PIN 16

void setup() {
  Serial.begin(115200);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  Serial.println("Ultrasonic Sensor Test");
  Serial.println("----------------------");
}

void loop() {
  // Send a 10µs trigger pulse
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // Measure the echo pulse duration (timeout after 30ms ~= 5m max)
  long duration = pulseIn(ECHO_PIN, HIGH, 30000);

  if (duration == 0) {
    Serial.println("Out of range");
  } else {
    // Speed of sound ≈ 343 m/s → 0.0343 cm/µs
    // Distance = duration * 0.0343 / 2
    float distanceCm = duration * 0.0343 / 2.0;
    Serial.print("Distance: ");
    Serial.print(distanceCm, 1);
    Serial.println(" cm");
  }

  delay(250);
}
