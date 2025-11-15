#ifndef MOTORS_H
#define MOTORS_H

#include "Arduino.h"
#include "PID_v1.h"
#include "sensors.h"

// Motor Driver Pins (MX1508)
#define left_cw 14     // IN4
#define left_ccw 13    // IN3
#define right_cw 33    // IN2
#define right_ccw 32   // IN1

// Corrected Encoder Pins (from manual)
#define left_A 2       // Motor A encoder A
#define left_B 4       // Motor A encoder B
#define right_A 5      // Motor B encoder A
#define right_B 12     // Motor B encoder B

// Encoder protection against overflow
#define MAX_ENCODER_COUNT 32000
#define MIN_ENCODER_COUNT -32000

volatile int left_d = 0;
volatile int right_d = 0;

// PID setup (if you use it later for wall following)
double Setpoint_l, Input_l, Output_l;
double Kp_l = 0.8, Ki_l = 0, Kd_l = 0.4;
PID pid_l(&Input_l, &Output_l, &Setpoint_l, Kp_l, Ki_l, Kd_l, DIRECT);

// === Motor Control ===

void stop() {
  analogWrite(left_cw, 0);
  analogWrite(left_ccw, 0);
  analogWrite(right_cw, 0);
  analogWrite(right_ccw, 0);
}

// Fast stop function for real-time interruption
void emergencyStop() {
  analogWrite(left_cw, 0);
  analogWrite(left_ccw, 0);
  analogWrite(right_cw, 0);
  analogWrite(right_ccw, 0);
  Serial.println("EMERGENCY STOP ACTIVATED");
}

void resetEncoders() {
  left_d = 0;
  right_d = 0;
}

// Enhanced safety check for encoder values
bool encodersWithinLimits() {
  return (left_d > MIN_ENCODER_COUNT && left_d < MAX_ENCODER_COUNT &&
          right_d > MIN_ENCODER_COUNT && right_d < MAX_ENCODER_COUNT);
}

void b_front_enc(int ticks) {
  stop();
  resetEncoders();
  delay(10); // Minimal pause for stability

  // VERIFY: These motor directions should move robot forward
  analogWrite(left_cw, 130);
  analogWrite(right_cw, 130);

  unsigned long start_time = millis();
  while ((left_d < ticks) && (right_d < ticks) && encodersWithinLimits()) {
    Serial.print("Forward Encoders → L: ");
    Serial.print(left_d);
    Serial.print(" R: ");
    Serial.println(right_d);
    
    if (millis() - start_time > 5000) { // Increased timeout
      Serial.println("TIMEOUT: Forward movement taking too long!");
      break;
    }
    delay(1);
  }

  stop();
  delay(50); // Reduced delay for faster response
}

// IMPORTANT: Verify these turn directions match your robot's actual movement
void b_left(int ticks) {
  stop();
  resetEncoders();
  delay(50);

  // VERIFY: This should turn robot LEFT (counterclockwise)
  // Right wheel forward, left wheel backward
  analogWrite(right_cw, 130);   
  analogWrite(left_ccw, 130);   

  unsigned long start_time = millis();
  while ((abs(left_d) < ticks) && (abs(right_d) < ticks) && encodersWithinLimits()) {
    Serial.print("Turning Left - L: "); Serial.print(left_d);
    Serial.print(" R: "); Serial.println(right_d);
    
    if (millis() - start_time > 5000) {
      Serial.println("TIMEOUT: Left turn taking too long!");
      break;
    }
    delay(1);
  }

  stop();
  delay(50); // Reduced delay for faster response
}

void b_right(int ticks) {
  stop();
  resetEncoders();
  delay(10); // Minimal pause for stability

  // VERIFY: This should turn robot RIGHT (clockwise)  
  // Left wheel forward, right wheel backward
  analogWrite(left_cw, 130);    
  analogWrite(right_ccw, 130);  

  unsigned long start_time = millis();
  while ((abs(left_d) < ticks) && (abs(right_d) < ticks) && encodersWithinLimits()) {
    Serial.print("Turning Right - L: "); Serial.print(left_d);
    Serial.print(" R: "); Serial.println(right_d);
    
    if (millis() - start_time > 5000) {
      Serial.println("TIMEOUT: Right turn taking too long!");
      break;
    }
    delay(1);
  }

  stop();
  delay(50); // Reduced delay for faster response
}

// === Setup ===

void init_motors() {
  pinMode(left_cw, OUTPUT);
  pinMode(left_ccw, OUTPUT);
  pinMode(right_cw, OUTPUT);
  pinMode(right_ccw, OUTPUT);
  
  Serial.println("Motors initialized");
  stop();
  delay(50);
  
  pid_l.SetMode(AUTOMATIC);
  pid_l.SetOutputLimits(-255, 255);
}

// IMPORTANT: These encoder functions need verification
// Test each wheel individually to ensure correct count direction
void updateRightEncoder() {
  if (!digitalRead(right_B)) {
    right_d++;
  } else {
    right_d--;
  }
  
  // Safety check for overflow
  if (right_d > MAX_ENCODER_COUNT) right_d = MAX_ENCODER_COUNT;
  if (right_d < MIN_ENCODER_COUNT) right_d = MIN_ENCODER_COUNT;
}

void updateLeftEncoder() {
  if (!digitalRead(left_B)) {
    left_d++;
  } else {
    left_d--;
  }
  
  // Safety check for overflow
  if (left_d > MAX_ENCODER_COUNT) left_d = MAX_ENCODER_COUNT;
  if (left_d < MIN_ENCODER_COUNT) left_d = MIN_ENCODER_COUNT;
}

void init_interupts() {
  pinMode(left_A, INPUT_PULLUP);
  pinMode(left_B, INPUT_PULLUP);
  pinMode(right_A, INPUT_PULLUP);
  pinMode(right_B, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(left_A), updateLeftEncoder, RISING);
  attachInterrupt(digitalPinToInterrupt(right_A), updateRightEncoder, RISING);
  
  Serial.println("Encoder interrupts attached");
}

#endif
