#include "motors.h"
#include "sensors.h"

// === Calibrated constants ===
#define TURN_90_TICKS 160
#define CELL_FORWARD_TICKS 400  // Adjust this if needed for exact 1 cell

// === Sensor thresholds (CALIBRATE THESE FOR YOUR MAZE) ===
#define FRONT_WALL_THRESHOLD 70  // Distance in mm when front wall detected
#define SIDE_WALL_THRESHOLD 100    // Distance in mm when side wall detected  
#define SIDE_OPEN_THRESHOLD 120    // Distance in mm when side is open

// === REAL-TIME STATE MACHINE ===
enum RobotState {
  DECIDING,           // Analyzing sensors and choosing action
  MOVING_FORWARD,     // Currently moving forward
  TURNING_RIGHT,      // Currently turning right
  TURNING_LEFT,       // Currently turning left
  EMERGENCY_STOP      // Emergency stop due to unexpected obstacle
};

RobotState currentState = DECIDING;
unsigned long actionStartTime = 0;
int targetTicks = 0;
int startLeftCount = 0;
int startRightCount = 0;

// === REAL-TIME SENSOR MONITORING ===
bool frontBlocked() { return front_v < FRONT_WALL_THRESHOLD; }
bool rightOpen() { return right_v > SIDE_OPEN_THRESHOLD; }
bool rightWall() { return right_v < SIDE_WALL_THRESHOLD; }

void setup() {
  Serial.begin(115200);

  init_motors();
  init_interupts();
  off_sensors();
  init_sensors();

  delay(1000);
  Serial.println("== REAL-TIME Micromouse Started ==");
  currentState = DECIDING;
}

void loop() {
  // CONTINUOUS sensor monitoring - this happens EVERY loop
  update_s();
  
  // Debug output
  Serial.print("State: "); Serial.print(currentState);
  Serial.print(" | L: "); Serial.print(left_v);
  Serial.print(" F: "); Serial.print(front_v);
  Serial.print(" R: "); Serial.print(right_v);
  Serial.print(" | Enc L: "); Serial.print(left_d);
  Serial.print(" R: "); Serial.println(right_d);

  // === REAL-TIME STATE MACHINE ===
  switch(currentState) {
    
    case DECIDING:
      decideBestAction();
      break;
      
    case MOVING_FORWARD:
      handleForwardMovement();
      break;
      
    case TURNING_RIGHT:
      handleRightTurn();
      break;
      
    case TURNING_LEFT:
      handleLeftTurn();
      break;
      
    case EMERGENCY_STOP:
      handleEmergencyStop();
      break;
  }

  delay(10); // Very short delay for real-time responsiveness
}

void decideBestAction() {
  // REAL-TIME DECISION: Right-wall following priority
  
  if (frontBlocked()) {
    if (rightOpen()) {
      Serial.println("DECISION: Front blocked, right open → TURN RIGHT");
      startTurning(TURNING_RIGHT);
    } else {
      Serial.println("DECISION: Dead end → TURN LEFT");
      startTurning(TURNING_LEFT);
    }
  } else {
    if (rightWall()) {
      Serial.println("DECISION: Right wall present → MOVE FORWARD");
      startMovingForward();
    } else {
      Serial.println("DECISION: Right opening detected → TURN RIGHT");
      startTurning(TURNING_RIGHT);
    }
  }
}

void startMovingForward() {
  currentState = MOVING_FORWARD;
  actionStartTime = millis();
  startLeftCount = left_d;
  startRightCount = right_d;
  targetTicks = CELL_FORWARD_TICKS;
  
  // Start movement
  analogWrite(left_cw, 130);
  analogWrite(right_cw, 130);
  Serial.println("STARTING: Forward movement");
}

void handleForwardMovement() {
  // REAL-TIME MONITORING during forward movement
  
  // Check if we should abort due to front obstacle
  if (frontBlocked()) {
    Serial.println("INTERRUPT: Front obstacle detected during forward movement!");
    stopCurrentAction();
    currentState = DECIDING;
    return;
  }
  
  // Check if right opening appeared (higher priority than continuing forward)
  if (rightOpen()) {
    Serial.println("INTERRUPT: Right opening detected during forward movement!");
    stopCurrentAction();
    currentState = DECIDING;
    return;
  }
  
  // Check if movement completed
  if ((abs(left_d - startLeftCount) >= targetTicks) || 
      (abs(right_d - startRightCount) >= targetTicks)) {
    Serial.println("COMPLETED: Forward movement");
    stopCurrentAction();
    currentState = DECIDING;
    return;
  }
  
  // Check timeout
  if (millis() - actionStartTime > 5000) {
    Serial.println("TIMEOUT: Forward movement took too long");
    stopCurrentAction();
    currentState = EMERGENCY_STOP;
  }
}

void startTurning(RobotState turnDirection) {
  currentState = turnDirection;
  actionStartTime = millis();
  startLeftCount = left_d;
  startRightCount = right_d;
  targetTicks = TURN_90_TICKS;
  
  if (turnDirection == TURNING_RIGHT) {
    analogWrite(left_cw, 130);    // Left wheel forward
    analogWrite(right_ccw, 130);  // Right wheel backward
    Serial.println("STARTING: Right turn");
  } else if (turnDirection == TURNING_LEFT) {
    analogWrite(right_cw, 130);   // Right wheel forward
    analogWrite(left_ccw, 130);   // Left wheel backward
    Serial.println("STARTING: Left turn");
  }
}

void handleRightTurn() {
  // REAL-TIME MONITORING during right turn
  
  // Check if turn completed
  if ((abs(left_d - startLeftCount) >= targetTicks) || 
      (abs(right_d - startRightCount) >= targetTicks)) {
    Serial.println("COMPLETED: Right turn");
    stopCurrentAction();
    currentState = DECIDING;
    return;
  }
  
  // Check timeout
  if (millis() - actionStartTime > 3000) {
    Serial.println("TIMEOUT: Right turn took too long");
    stopCurrentAction();
    currentState = EMERGENCY_STOP;
  }
}

void handleLeftTurn() {
  // REAL-TIME MONITORING during left turn
  
  // Check if turn completed
  if ((abs(left_d - startLeftCount) >= targetTicks) || 
      (abs(right_d - startRightCount) >= targetTicks)) {
    Serial.println("COMPLETED: Left turn");
    stopCurrentAction();
    currentState = DECIDING;
    return;
  }
  
  // Check timeout
  if (millis() - actionStartTime > 3000) {
    Serial.println("TIMEOUT: Left turn took too long");
    stopCurrentAction();
    currentState = EMERGENCY_STOP;
  }
}

void handleEmergencyStop() {
  stopCurrentAction();
  Serial.println("EMERGENCY STOP - Waiting 1 second before retry");
  delay(1000);
  currentState = DECIDING;
}

void stopCurrentAction() {
  // Immediately stop all motors
  analogWrite(left_cw, 0);
  analogWrite(left_ccw, 0);
  analogWrite(right_cw, 0);
  analogWrite(right_ccw, 0);
}
