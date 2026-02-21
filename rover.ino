#include <DabbleESP32.h>
#include <Arduino.h>

//Define Motor Pins
#define MotorPWM 13	//Pwm

#define MotorA1 15 // Forward
#define MotorA2 23 // Backward

#define MotorB1 32 // Forward
#define MotorB2 33 // Backward

#define MotorC1 5 // Forward
#define MotorC2 4 // Backward

#define MotorD1 27 // Forward
#define MotorD2 14 // Backward

//define buzzer pin named "horn"
#define horn 25

void setup() {
  pinMode(horn, OUTPUT);

  pinMode(MotorPWM, OUTPUT);

  pinMode(MotorA1, OUTPUT);
  pinMode(MotorA2, OUTPUT);

  pinMode(MotorB1, OUTPUT);
  pinMode(MotorB2, OUTPUT);

  pinMode(MotorC1, OUTPUT);
  pinMode(MotorC2, OUTPUT);

  pinMode(MotorD1, OUTPUT);
  pinMode(MotorD2, OUTPUT);
  
  Serial.begin(115200);
  delay(1000); // Give Serial time to initialize
  Serial.println("=== REX Robot Starting ===");
  Serial.println("Initializing Bluetooth...");
  
  Dabble.begin("DEV REX");
  
  Serial.println("Bluetooth initialized. Waiting for connection...");
}

unsigned long hornExpiration = 0;

void loop() {
  Dabble.processInput();
  stopMotors();
  stopHorn();

  if (GamePad.isUpPressed()) {
    driveForward();
  }

  if (GamePad.isDownPressed()) {
    driveReverse();
  }

  if (GamePad.isLeftPressed()) {
    spinLeft();
  }

  if (GamePad.isRightPressed()) {
    spinRight();
  }

  if (GamePad.isCirclePressed()) {
     startHorn(500);
  }
}

void driveForward() {
  digitalWrite(MotorPWM, HIGH);
  digitalWrite(MotorA1, HIGH);
  digitalWrite(MotorA2, LOW);
  digitalWrite(MotorB1, HIGH);
  digitalWrite(MotorB2, LOW);
  digitalWrite(MotorC1, LOW);
  digitalWrite(MotorC2, HIGH);
  digitalWrite(MotorD1, LOW);
  digitalWrite(MotorD2, HIGH);
}

void driveReverse() {
  digitalWrite(MotorPWM, HIGH);
  digitalWrite(MotorA1, LOW);
  digitalWrite(MotorA2, HIGH);
  digitalWrite(MotorB1, LOW);
  digitalWrite(MotorB2, HIGH);
  digitalWrite(MotorC1, HIGH);
  digitalWrite(MotorC2, LOW);
  digitalWrite(MotorD1, HIGH);
  digitalWrite(MotorD2, LOW);
}

void spinLeft() {
  digitalWrite(MotorPWM, HIGH);
  digitalWrite(MotorA1, HIGH);
  digitalWrite(MotorA2, LOW);
  digitalWrite(MotorB1, HIGH);
  digitalWrite(MotorB2, LOW);
  digitalWrite(MotorC1, HIGH);
  digitalWrite(MotorC2, LOW);
  digitalWrite(MotorD1, HIGH);
  digitalWrite(MotorD2, LOW);
}

void spinRight() {
  digitalWrite(MotorPWM, HIGH);
  digitalWrite(MotorA1, LOW);
  digitalWrite(MotorA2, HIGH);
  digitalWrite(MotorB1, LOW);
  digitalWrite(MotorB2, HIGH);
  digitalWrite(MotorC1, LOW);
  digitalWrite(MotorC2, HIGH);
  digitalWrite(MotorD1, LOW);
  digitalWrite(MotorD2, HIGH);
}

void stopMotors() {
  digitalWrite(MotorPWM, LOW);
  digitalWrite(MotorA1, LOW);
  digitalWrite(MotorA2, LOW);
  digitalWrite(MotorB1, LOW);
  digitalWrite(MotorB2, LOW);
  digitalWrite(MotorC1, LOW);
  digitalWrite(MotorC2, LOW);
  digitalWrite(MotorD1, LOW);
  digitalWrite(MotorD2, LOW);
}

void startHorn(int duration) {
    digitalWrite(horn, HIGH);
    hornExpiration = millis() + duration;
}

void stopHorn() {
    if (hornExpiration != 0 && millis() >= hornExpiration) {
        digitalWrite(horn, LOW);
        hornExpiration = 0;
    }
}