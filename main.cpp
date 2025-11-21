#include <Arduino.h>
#include <Wire.h>
#include <MPU6050.h>
#include <WiFi.h>
#include <HTTPClient.h>

// ------------ WiFi Credentials -------------------
const char* ssid = "man";
const char* password = "987654321";

// ------------ Flask Server -------------------
const char* serverURL = "http://10.112.97.48:5000/update";
const char* commandURL = "http://10.112.97.48:5000/command";

int START_ROBOT = 1;  // 1 = STOPPED, 0 = RUNNING

// ------------ MOTOR PINS -------------------
const int in1 = 25;
const int in2 = 26;
const int enA = 33;
const int in3 = 32;
const int in4 = 27;
const int enB = 13;

const int base_speed = 200;
const int ground_speed = 200;

// ------------ ULTRASONIC -------------------
#define S1Trig 14
#define S1Echo 4
#define S2Trig 18
#define S2Echo 19
#define S3Trig 23
#define S3Echo 5

// ------------ IR SENSOR --------------------
#define IR_SENSOR_PIN 15
bool lastIRState = false;  
unsigned long lastIRDetectionTime = 0;
const unsigned long IR_DEBOUNCE_TIME = 1000;

// ------------ MPU --------------------------
MPU6050 mpu;
float currentAngle = 0.0;
float lastGyroZ = 0.0;
unsigned long lastMPUUpdate = 0;
const unsigned long mpuUpdateInterval = 10;

// ------------ POSITION TRACKING ------------
float currentX = 0.0;
float currentY = 0.0;

// ------------ ENCODER CODE ------------------
#define LEFT_ENCODER_PIN 35
#define RIGHT_ENCODER_PIN 34

volatile long leftEncoderCount = 0;
volatile long rightEncoderCount = 0;
long lastLeftEncoder = 0;
long lastRightEncoder = 0;

// ------------ TIMING CONSTANTS --------------
const unsigned long COMMAND_CHECK_INTERVAL = 2000;
const unsigned long SENSOR_SEND_INTERVAL = 500;
const unsigned long ULTRASONIC_TIMEOUT = 30000;

// ------------ NAVIGATION CONSTANTS ----------
const float SENSOR_ANGLE_DEG = 60.0;
const float SENSOR_ANGLE_RAD = SENSOR_ANGLE_DEG * PI / 180.0;
const float SIN_ANGLE = sin(SENSOR_ANGLE_RAD);  // ~0.866
const float COS_ANGLE = cos(SENSOR_ANGLE_RAD);  // ~0.5

const float FRONT_OBSTACLE_THRESHOLD = 20.0;    // cm
const float STRONG_CORRECTION_THRESHOLD = 20.0; // cm
const float MEDIUM_CORRECTION_THRESHOLD = 8.0;  // cm
const float SMALL_CORRECTION_THRESHOLD = 3.0;   // cm

const int FORWARD_SPEED = 180;
const int TURN_SPEED = 220;
const int TURN_SPEED_MEDIUM = 170;
const int TURN_SPEED_SMALL = 130;

const int BACKUP_DELAY = 250;
const int TURN_DELAY = 350;
const int LOOP_DELAY = 50;

// Encoder calibration (adjust based on your wheel diameter and encoder resolution)
const float DISTANCE_PER_PULSE = 0.5; // cm per encoder pulse


// ------------------------------------------------------ 
// INTERRUPT SERVICE ROUTINES
// ------------------------------------------------------
void IRAM_ATTR leftEncoderISR() {
  leftEncoderCount++;
}

void IRAM_ATTR rightEncoderISR() {
  rightEncoderCount++;
}


// ------------------------------------------------------ 
// READ ULTRASONIC SENSOR
// ------------------------------------------------------
int readUltrasonic(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW); 
  delayMicroseconds(4);
  digitalWrite(trigPin, HIGH); 
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
 
  long duration = pulseIn(echoPin, HIGH, ULTRASONIC_TIMEOUT);
  if (duration == 0) return -1;

  return duration / 58.2;  // Convert to cm
}


// ------------------------------------------------------ 
// READ IR SENSOR (returns true if mine detected)
// ------------------------------------------------------
bool readIRSensor() {
  return (digitalRead(IR_SENSOR_PIN) == LOW);
}


// ------------------------------------------------------
// UPDATE ANGLE FROM GYROSCOPE
// ------------------------------------------------------
void updateMPUAngle() {
  unsigned long currentTime = millis();
  
  if (currentTime - lastMPUUpdate >= mpuUpdateInterval) {
    int16_t gx, gy, gz;
    mpu.getRotation(&gx, &gy, &gz);

    float gyroZ = gz / 131.0;  // Convert to degrees/sec
    lastGyroZ = gyroZ;

    float dt = (currentTime - lastMPUUpdate) / 1000.0;
    currentAngle += gyroZ * dt;

    // Normalize angle to 0-360 range
    while (currentAngle >= 360.0) currentAngle -= 360.0;
    while (currentAngle < 0.0) currentAngle += 360.0;

    lastMPUUpdate = currentTime;
  }
}


// ------------------------------------------------------
// UPDATE POSITION FROM ENCODERS
// ------------------------------------------------------
void updatePosition() {
  long leftDiff = leftEncoderCount - lastLeftEncoder;
  long rightDiff = rightEncoderCount - lastRightEncoder;
  
  lastLeftEncoder = leftEncoderCount;
  lastRightEncoder = rightEncoderCount;
  
  float leftDistance = leftDiff * DISTANCE_PER_PULSE;
  float rightDistance = rightDiff * DISTANCE_PER_PULSE;
  float averageDistance = (leftDistance + rightDistance) / 2.0;
  
  float angleRad = currentAngle * PI / 180.0;
  currentX += averageDistance * cos(angleRad);
  currentY += averageDistance * sin(angleRad);
}


// ------------------------------------------------------
// MOTOR CONTROL FUNCTIONS
// ------------------------------------------------------
void moveForward(int speed) {
  digitalWrite(in1, HIGH); 
  digitalWrite(in2, LOW); 
  analogWrite(enA, speed);
  digitalWrite(in3, HIGH); 
  digitalWrite(in4, LOW); 
  analogWrite(enB, speed);
}

void moveBackward(int speed) {
  digitalWrite(in1, LOW); 
  digitalWrite(in2, HIGH); 
  analogWrite(enA, speed);
  digitalWrite(in3, LOW); 
  digitalWrite(in4, HIGH); 
  analogWrite(enB, speed);
}

void turnLeft(int turnspeed) {
  digitalWrite(in1, HIGH); 
  digitalWrite(in2, LOW);  
  analogWrite(enA, turnspeed);
  digitalWrite(in3, LOW);  
  digitalWrite(in4, HIGH); 
  analogWrite(enB, turnspeed);
}

void turnRight(int turnspeed) {
  digitalWrite(in1, LOW);  
  digitalWrite(in2, HIGH); 
  analogWrite(enA, turnspeed);
  digitalWrite(in3, HIGH); 
  digitalWrite(in4, LOW);  
  analogWrite(enB, turnspeed);
}

void stopMotors() {
  digitalWrite(in1, LOW); 
  digitalWrite(in2, LOW); 
  analogWrite(enA, 0);
  digitalWrite(in3, LOW); 
  digitalWrite(in4, LOW); 
  analogWrite(enB, 0);
}


// ------------------------------------------------------
// SEND SENSOR DATA TO FLASK SERVER
// ------------------------------------------------------
void sendSensorData(int left, int center, int right, float angle, bool irDetected) {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("WiFi disconnected, skipping data send");
    return;
  }
  
  HTTPClient http;
  http.begin(serverURL);
  http.addHeader("Content-Type", "application/json");
  http.setTimeout(2000);  // 2 second timeout
  
  String payload = "{";
  payload += "\"x\":" + String(currentX, 2) + ",";
  payload += "\"y\":" + String(currentY, 2) + ",";
  payload += "\"angle\":" + String(angle, 2) + ",";
  payload += "\"front_dist\":" + String(center) + ",";
  payload += "\"left_dist\":" + String(left) + ",";
  payload += "\"right_dist\":" + String(right) + ",";
  payload += "\"ir_detected\":" + String(irDetected ? "true" : "false") + ",";
  payload += "\"left_encoder\":" + String(leftEncoderCount) + ",";
  payload += "\"right_encoder\":" + String(rightEncoderCount);
  payload += "}";

  int httpResponseCode = http.POST(payload);
  
  if (httpResponseCode < 0) {
    Serial.printf("HTTP POST failed: %s\n", http.errorToString(httpResponseCode).c_str());
  }
  
  http.end();
}


// ------------------------------------------------------
// CHECK FOR START/STOP COMMANDS FROM FLASK
// ------------------------------------------------------
void checkCommands() {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("WiFi disconnected, skipping command check");
    return;
  }
  
  HTTPClient http;
  http.begin(commandURL); 
  http.setTimeout(2000);
  
  int httpResponseCode = http.GET();
  
  if (httpResponseCode == 200) {
    String response = http.getString();
    response.trim();
    
    if (response == "START") {
      if (START_ROBOT == 1) {
        Serial.println("Received START command");
      }
      START_ROBOT = 0;
    } else if (response == "STOP") {
      if (START_ROBOT == 0) {
        Serial.println("Received STOP command");
        stopMotors();
      }
      START_ROBOT = 1;
    }
  } else if (httpResponseCode < 0) {
    Serial.printf("HTTP GET failed: %s\n", http.errorToString(httpResponseCode).c_str());
  }
  
  http.end();
}


// ------------------------------------------------------
// SETUP
// ------------------------------------------------------
void setup() {
  Serial.begin(115200);
  Serial.println("\n\n=== Robot Navigation System ===");
  
  // Connect WiFi
  Serial.printf("Connecting to WiFi: %s", ssid);
  WiFi.begin(ssid, password);
  
  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 30) {
    delay(500);
    Serial.print(".");
    attempts++;
  }
  
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nWiFi Connected!");
    Serial.print("IP Address: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("\nWiFi Connection Failed! Operating in offline mode.");
  }

  // Motor Pins
  pinMode(in1, OUTPUT); 
  pinMode(in2, OUTPUT); 
  pinMode(enA, OUTPUT);
  pinMode(in3, OUTPUT); 
  pinMode(in4, OUTPUT); 
  pinMode(enB, OUTPUT);

  // Ultrasonic Pins
  pinMode(S1Trig, OUTPUT); 
  pinMode(S1Echo, INPUT);
  pinMode(S2Trig, OUTPUT); 
  pinMode(S2Echo, INPUT);
  pinMode(S3Trig, OUTPUT); 
  pinMode(S3Echo, INPUT);

  // IR Sensor
  pinMode(IR_SENSOR_PIN, INPUT);

  // Encoders
  pinMode(LEFT_ENCODER_PIN, INPUT_PULLUP);
  pinMode(RIGHT_ENCODER_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENCODER_PIN), leftEncoderISR, RISING);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENCODER_PIN), rightEncoderISR, RISING);

  // MPU6050
  Wire.begin();
  mpu.initialize();
  
  if (mpu.testConnection()) {
    Serial.println("MPU6050 connected successfully");
    mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_250);
  } else {
    Serial.println("MPU6050 connection failed!");
  }

  lastMPUUpdate = millis();
  stopMotors();

  Serial.println("Setup Complete! Robot is STOPPED. Send START command to begin.");
}


// ------------------------------------------------------
// MAIN LOOP
// ------------------------------------------------------
void loop() {
  static unsigned long lastCommandCheck = 0;
  static unsigned long lastSend = 0;
  
  unsigned long currentTime = millis();
  
  // Check for START/STOP commands periodically
  if (currentTime - lastCommandCheck >= COMMAND_CHECK_INTERVAL) {
    checkCommands();
    lastCommandCheck = currentTime;
  }

  // Update sensor readings
  updateMPUAngle();
  updatePosition();

  // Read ultrasonic sensors
  int leftSensor   = readUltrasonic(S1Trig, S1Echo);
  int centerSensor = readUltrasonic(S2Trig, S2Echo);
  int rightSensor  = readUltrasonic(S3Trig, S3Echo);

  // Default to max distance if sensor fails
  if (leftSensor < 0) leftSensor = 200;
  if (centerSensor < 0) centerSensor = 200;
  if (rightSensor < 0) rightSensor = 200;

  // Check IR sensor for mines
  bool irDetected = readIRSensor();
  if (irDetected && !lastIRState && (currentTime - lastIRDetectionTime > IR_DEBOUNCE_TIME)) {
    Serial.println("⚠️  WARNING: MINE DETECTED!");
    lastIRDetectionTime = currentTime;
  }
  lastIRState = irDetected;

  // Send sensor data to server periodically
  if (currentTime - lastSend >= SENSOR_SEND_INTERVAL) {
    sendSensorData(leftSensor, centerSensor, rightSensor, currentAngle, irDetected);
    lastSend = currentTime;
  }

  // If robot is stopped, don't execute navigation
  if (START_ROBOT == 1) {
    return;
  }

  // ------------------------------------------------------
  // NAVIGATION LOGIC WITH 60° ANGLED SIDE SENSORS
  // ------------------------------------------------------
  // S1 = left sensor at 60° outward
  // S2 = front sensor at 0°
  // S3 = right sensor at 60° outward
  
  float L = (float)leftSensor;
  float C = (float)centerSensor;
  float R = (float)rightSensor;

  // Calculate lateral distances (perpendicular to robot)
  float lateralLeft  = L * SIN_ANGLE;
  float lateralRight = R * SIN_ANGLE;

  // Calculate frontal projections from side sensors
  float projectedFrontFromLeft  = L * COS_ANGLE;
  float projectedFrontFromRight = R * COS_ANGLE;

  // Use most conservative front estimate
  float effectiveFront = min(C, min(projectedFrontFromLeft, projectedFrontFromRight));

  // ---- OBSTACLE AVOIDANCE: Front blocked ----
  if (effectiveFront < FRONT_OBSTACLE_THRESHOLD) {
    Serial.printf("⚠️  FRONT BLOCKED (%.1f cm) - Backing up\n", effectiveFront);
    
    stopMotors(); 
    delay(100);
    moveBackward(base_speed); 
    delay(BACKUP_DELAY);
    stopMotors(); 
    delay(80);

    // Turn toward side with more clearance
    if (lateralLeft > lateralRight) {
      Serial.println("↺ Turning LEFT (more space)");
      turnLeft(TURN_SPEED);
    } else {
      Serial.println("↻ Turning RIGHT (more space)");
      turnRight(TURN_SPEED);
    }

    delay(TURN_DELAY);
    stopMotors();
    return;
  }

  // ---- CORRIDOR CENTERING ----
  // Positive diff = left is farther (robot closer to right wall)
  float diff = lateralLeft - lateralRight;

  if (diff > STRONG_CORRECTION_THRESHOLD) {
    Serial.printf("↻ Strong RIGHT (diff: %.1f cm)\n", diff);
    turnRight(TURN_SPEED); 
    return;
  }
  else if (diff < -STRONG_CORRECTION_THRESHOLD) {
    Serial.printf("↺ Strong LEFT (diff: %.1f cm)\n", -diff);
    turnLeft(TURN_SPEED); 
    return;
  }

  if (diff > MEDIUM_CORRECTION_THRESHOLD) {
    Serial.printf("→ Medium RIGHT (diff: %.1f cm)\n", diff);
    turnRight(TURN_SPEED_MEDIUM);
    return;
  }
  else if (diff < -MEDIUM_CORRECTION_THRESHOLD) {
    Serial.printf("← Medium LEFT (diff: %.1f cm)\n", -diff);
    turnLeft(TURN_SPEED_MEDIUM);
    return;
  }

  if (diff > SMALL_CORRECTION_THRESHOLD) {
    Serial.printf("⇢ Small RIGHT (diff: %.1f cm)\n", diff);
    turnRight(TURN_SPEED_SMALL);
    return;
  }
  else if (diff < -SMALL_CORRECTION_THRESHOLD) {
    Serial.printf("⇠ Small LEFT (diff: %.1f cm)\n", -diff);
    turnLeft(TURN_SPEED_SMALL);
    return;
  }

  // ---- CENTERED: Move forward ----
  Serial.println("↑ Moving FORWARD (centered)");
  moveForward(FORWARD_SPEED);

  delay(LOOP_DELAY);
}
