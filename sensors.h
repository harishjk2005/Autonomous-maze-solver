#ifndef SENSORS_H
#define SENSORS_H

#include "Arduino.h"
#include "Adafruit_VL6180X.h"

#include <Adafruit_Sensor.h>

#include <Wire.h>
#include <Adafruit_Sensor.h>
#define left_ADDRESS 0x30
#define front_ADDRESS 0x31
#define right_ADDRESS 0x32

#define left_en 27
#define front_en 26
#define right_en 23 // NOTE: Pin 15 may cause boot issues on some ESP32 boards

// #define led 3 // This pin is wrong and conflicts with encoder on D2/D4
#define buz 19 // Corrected based on PCB image
#define LEFT_BTN 34 // Corrected based on PCB image
#define RIGHT_BTN 35 // Corrected based on PCB image

Adafruit_VL6180X front_s;
Adafruit_VL6180X right_s;
Adafruit_VL6180X left_s;

void off_sensors()
{
  pinMode(left_en, OUTPUT);
  pinMode(front_en, OUTPUT);
  pinMode(right_en, OUTPUT);

  digitalWrite(left_en, LOW);
  digitalWrite(front_en, LOW);
  digitalWrite(right_en, LOW);
  // digitalWrite(led,LOW); // Removed to avoid conflict with encoder

  delay(50);
}

void init_sensors()
{
  delay(500);

  // Initialize sensors one by one to avoid I2C conflicts
  digitalWrite(left_en, HIGH);
  digitalWrite(front_en, LOW);
  digitalWrite(right_en, LOW);

  // Initialize left sensor
  if (!left_s.begin())
  {
    Serial.println(F("Failed to boot left VL6180X"));
    while (1)
      ;
  }
  left_s.setAddress(left_ADDRESS);
  delay(10);

  // Activate and initialize front sensor
  digitalWrite(front_en, HIGH);
  delay(10);

  if (!front_s.begin())
  {
    Serial.println(F("Failed to boot front VL6180X"));
    while (1)
      ;
  }
  front_s.setAddress(front_ADDRESS);
  delay(10);

  // Activate and initialize right sensor
  digitalWrite(right_en, HIGH);
  delay(10);

  if (!right_s.begin())
  {
    Serial.println(F("Failed to boot right VL6180X"));
    while (1)
      ;
  }
  right_s.setAddress(right_ADDRESS);
  delay(10);

  Serial.println("All sensors initialized successfully");
}

uint8_t left_v = 0;
uint8_t front_v = 0;
uint8_t right_v = 0;

void update_s()
{
  // Read left sensor
  uint8_t range = left_s.readRange();
  uint8_t status = left_s.readRangeStatus();
  if (status == VL6180X_ERROR_NONE)
  {
    left_v = range;
  }
  else if (status == VL6180X_ERROR_NOCONVERGE || status == VL6180X_ERROR_RAWOFLOW)
  {
    left_v = 255; // Max value indicates error/no object detected
  }
  else
  {
    // Handle other potential errors
    left_v = 255;
    Serial.print("Left sensor error: "); Serial.println(status);
  }

  delay(5);

  // Read front sensor
  range = front_s.readRange();
  status = front_s.readRangeStatus();
  if (status == VL6180X_ERROR_NONE)
  {
    front_v = range;
  }
  else if (status == VL6180X_ERROR_NOCONVERGE || status == VL6180X_ERROR_RAWOFLOW)
  {
    front_v = 255;
  }
  else
  {
    front_v = 255;
    Serial.print("Front sensor error: "); Serial.println(status);
  }

  delay(5);

  // Read right sensor
  range = right_s.readRange();
  status = right_s.readRangeStatus();
  if (status == VL6180X_ERROR_NONE)
  {
    right_v = range;
  }
  else if (status == VL6180X_ERROR_NOCONVERGE || status == VL6180X_ERROR_RAWOFLOW)
  {
    right_v = 255;
  }
  else
  {
    right_v = 255;
    Serial.print("Right sensor error: "); Serial.println(status);
  }

  delay(5);
}

// State: 1 | L: 45 F: 120 R: 89 | Enc L: 234 R: 229
// DECISION: Right wall present → MOVE FORWARD
// STARTING: Forward movement
// INTERRUPT: Right opening detected during forward movement!
// DECISION: Right opening detected → TURN RIGHT
// STARTING: Right turn
// COMPLETED: Right turn
#endif