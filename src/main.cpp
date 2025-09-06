/* Robot 4 wheels with 4 BTS7960 drivers, multi-eye line sensor, and 8 HC-SR04s
   - ESP32 (Arduino) sketch
   - Motor speed range: -255 .. 255 (negative = reverse)
   - Line sensor: configurable count (default 6 digital sensors)
   - Ultrasonics: 8 sensors, read sequentially to avoid crosstalk
   Author: ChatGPT (example)
   Adjust pin assignments below to match your wiring.
*/

#include <Arduino.h>

// TODO: Change the Pins of all sensor and motor

// ===== CONFIG =====
#define LINE_SENSOR_COUNT 6   
const uint8_t linePins[LINE_SENSOR_COUNT] = {34, 35, 32, 33, 25, 26};

// 4 motors: FL, FR, BL, BR (front-left, front-right, back-left, back-right)
// Each BTS7960 uses two PWM inputs (LPWM, RPWM). We'll assign LEDC channels for each.
struct MotorPins {
  uint8_t lpwm;
  uint8_t rpwm;
};
MotorPins motors[4] = {
  {14, 27}, // Motor 0 (Front-Left)  -> LPWM, RPWM
  {12, 13}, // Motor 1 (Front-Right)
  {18, 19}, // Motor 2 (Back-Left)
  {21, 22}  // Motor 3 (Back-Right)
};

// LEDC channel mapping (one channel per pin)
int ledcChannelForPin(uint8_t pin) {
  // We'll assign channels dynamically in setup
  return pin; // placeholder (we will set mapping in arrays)
}
int ledcChannel[4][2]; // [motorIndex][0]=lpwm channel, [][1]=rpwm channel

// PWM settings
const int PWM_FREQ = 20000; // 20 kHz
const int PWM_RES = 8;      // 8-bit resolution (0-255)

// Ultrasonic sensors (8)
const int US_COUNT = 8;
const uint8_t trigPins[US_COUNT] = {2, 4, 16, 17, 5, 23, 15, 34};
const uint8_t echoPins[US_COUNT] = {36, 39, 35, 32, 33, 25, 26, 19}; 

// Obstacle thresholds (cms)
const float OBSTACLE_STOP_CM = 20.0;   // if any sensor < this, we stop/avoid
const float OBSTACLE_SIDE_CM = 30.0;   // start steering away when nearer than this

// Control parameters
const int BASE_SPEED = 140; // base PWM for forward (0..255)
float KP = 25.0;
float KI = 0.2;
float KD = 8.0;

// Timing
unsigned long lastUltrasonicMillis = 0;
const unsigned long US_INTERVAL_MS = 60; // read one US sensor per loop every ~US_INTERVAL_MS (will cycle)

// ===== STATE =====
float integral = 0.0;
float lastError = 0.0;
int currentUSindex = 0;
float lastDistances[US_COUNT]; // store last measured distances

// ===== UTIL: LEDC setup helper =====
void setupPwmChannel(int channel, int freq = PWM_FREQ, int resolution = PWM_RES) {
  // channel in 0..15 for ESP32
  ledcSetup(channel, freq, resolution);
}

// Map each motor pin to a ledc channel number (0..15). We pick unique channels for each pin.
void initMotorPWMs() {
  // Create array of all pins to assign channels
  // We'll assign channel numbers starting from 0
  int channelCounter = 0;
  for (int m = 0; m < 4; ++m) {
    for (int side = 0; side < 2; ++side) {
      int pin = (side==0) ? motors[m].lpwm : motors[m].rpwm;
      int ch = channelCounter++;
      ledcChannel[m][side] = ch;
      setupPwmChannel(ch);
      ledcAttachPin(pin, ch);
      // initialize to 0
      ledcWrite(ch, 0);
    }
  }
}

// ===== MOTOR control =====
// speed: -255..255
void setMotorSpeed(int motorIndex, int speed) {
  if (motorIndex < 0 || motorIndex >= 4) return;
  int pwmVal = abs(speed);
  if (pwmVal > 255) pwmVal = 255;
  if (speed > 0) {
    // forward: set LPWM = speed, RPWM = 0 (or vice versa depending wiring)
    ledcWrite(ledcChannel[motorIndex][0], pwmVal);
    ledcWrite(ledcChannel[motorIndex][1], 0);
  } else if (speed < 0) {
    // reverse
    ledcWrite(ledcChannel[motorIndex][0], 0);
    ledcWrite(ledcChannel[motorIndex][1], pwmVal);
  } else {
    // stop
    ledcWrite(ledcChannel[motorIndex][0], 0);
    ledcWrite(ledcChannel[motorIndex][1], 0);
  }
}

void setAllMotors(int fl, int fr, int bl, int br) {
  setMotorSpeed(0, fl);
  setMotorSpeed(1, fr);
  setMotorSpeed(2, bl);
  setMotorSpeed(3, br);
}

// ===== LINE SENSOR reading & PID =====
int readLineSensors(bool values[]) {
  // reads digital line sensors into values[], returns number of active sensors
  int active = 0;
  for (int i = 0; i < LINE_SENSOR_COUNT; ++i) {
    int v = digitalRead(linePins[i]);
    values[i] = (v == LOW) ? 1 : 0; // many modules pull LOW on black line; adjust if reversed
    if (values[i]) active++;
  }
  return active;
}

float computeLineError(bool values[]) {
  // Weighted sum approach. We create symmetric weights around center.
  // Example with 6 sensors: weights [-5,-3,-1,1,3,5] normalized
  // For general N, generate weights: -(N-1), ..., (N-1) step 2
  int N = LINE_SENSOR_COUNT;
  float weights[N];
  int midIndex = (N - 1) / 2;
  // generate odd spacing weights
  int start = -(N - 1);
  for (int i = 0; i < N; ++i) {
    weights[i] = start + 2 * i; // e.g. for N=6: -5,-3,-1,1,3,5
  }
  float sumWeight = 0.0;
  float sumActive = 0.0;
  for (int i = 0; i < N; ++i) {
    sumWeight += weights[i] * (values[i] ? 1.0 : 0.0);
    sumActive += (values[i] ? 1.0 : 0.0);
  }
  if (sumActive == 0.0) {
    // no line detected: return a large value using lastError sign
    return (lastError >= 0) ? 100.0 : -100.0;
  }
  return sumWeight / sumActive; // average weighted position
}

float computePID(float error, float dt) {
  integral += error * dt;
  float derivative = (error - lastError) / (dt > 0 ? dt : 1e-6);
  float output = KP * error + KI * integral + KD * derivative;
  lastError = error;
  return output;
}

// ===== ULTRASONIC =====
float readUltrasonicSingle(uint8_t trigPin, uint8_t echoPin) {
  // trigger pulse
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  // read echo (blocking) with timeout
  unsigned long duration = pulseIn(echoPin, HIGH, 30000UL); // 30ms timeout => ~5m max
  if (duration == 0) return -1.0; // no echo
  float distanceCm = (duration / 2.0) * 0.0343; // speed of sound cm/us
  return distanceCm;
}

// read next ultrasonic in round-robin
void updateOneUltrasonic() {
  static unsigned long lastTrigger = 0;
  // trigger current index
  float d = readUltrasonicSingle(trigPins[currentUSindex], echoPins[currentUSindex]);
  if (d > 0) lastDistances[currentUSindex] = d;
  else lastDistances[currentUSindex] = 999.0;
  currentUSindex = (currentUSindex + 1) % US_COUNT;
}

// ===== HIGH LEVEL behavior =====
void stopAllMotors() {
  setAllMotors(0,0,0,0);
}

void rotateInPlace(int direction, int speed) {
  // direction: +1 = clockwise, -1 = ccw
  // rotate by setting left motors forward, right motors reverse (or vice versa)
  int left = (direction > 0) ? speed : -speed;
  int right = (direction > 0) ? -speed : speed;
  setAllMotors(left, right, left, right);
}

void driveForwardDifferential(int leftSpeed, int rightSpeed) {
  // clamp
  leftSpeed = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);
  setMotorSpeed(0, leftSpeed); // FL
  setMotorSpeed(2, leftSpeed); // BL
  setMotorSpeed(1, rightSpeed); // FR
  setMotorSpeed(3, rightSpeed); // BR
}

// simple obstacle avoidance decision
bool checkAndAvoidObstacles() {
  // compute min distance front hemisphere vs side
  float minDist = 999.0;
  for (int i = 0; i < US_COUNT; ++i) {
    if (lastDistances[i] < minDist) minDist = lastDistances[i];
  }
  if (minDist < OBSTACLE_STOP_CM) {
    // immediate stop + rotate away from nearest obstacle
    // find which sensors see the smallest distance (index)
    int idx = 0; float md = 999; for (int i=0;i<US_COUNT;i++){ if (lastDistances[i] < md){ md = lastDistances[i]; idx = i; } }
    // decide direction: if obstacle on right side of robot -> turn left
    // assume US indices 0..US_COUNT-1 arranged left->right or user defines mapping
    // We'll assume sensors 0..(N/2-1) are left half, others right half.
    int half = US_COUNT / 2;
    if (idx < half) {
      // obstacle on left -> turn right
      rotateInPlace(+1, 160);
    } else {
      // obstacle on right -> turn left
      rotateInPlace(-1, 160);
    }
    delay(300); // short rotation burst
    stopAllMotors();
    delay(100);
    return true;
  }
  return false;
}

// ===== SETUP & LOOP =====
void setup() {
  Serial.begin(115200);
  delay(100);

  // init line sensor pins
  for (int i=0;i<LINE_SENSOR_COUNT;i++){
    pinMode(linePins[i], INPUT);
  }

  // init motor pins & PWM
  for (int m=0;m<4;m++){
    pinMode(motors[m].lpwm, OUTPUT);
    pinMode(motors[m].rpwm, OUTPUT);
  }
  initMotorPWMs();

  // init ultrasonic pins
  for (int i=0;i<US_COUNT;i++) {
    pinMode(trigPins[i], OUTPUT);
    pinMode(echoPins[i], INPUT);
    digitalWrite(trigPins[i], LOW);
    lastDistances[i] = 999.0;
  }

  lastUltrasonicMillis = millis();
  Serial.println("Setup complete.");
}

void loop() {
  static unsigned long lastLoopTime = micros();
  unsigned long nowMicros = micros();
  float dt = (nowMicros - lastLoopTime) / 1000000.0;
  if (dt <= 0) dt = 1e-3;
  lastLoopTime = nowMicros;

  // 1) Update one ultrasonic sensor per loop to avoid crosstalk and blocking too long
  if (millis() - lastUltrasonicMillis >= US_INTERVAL_MS) {
    updateOneUltrasonic();
    lastUltrasonicMillis = millis();
  }

  // 2) Check obstacle avoidance first
  bool avoided = checkAndAvoidObstacles();
  if (avoided) {
    // we've done a short avoidance maneuver; skip line-follow this loop
    return;
  }

  // 3) Read line sensors and compute PID
  bool vals[LINE_SENSOR_COUNT];
  int active = readLineSensors(vals);
  float error = computeLineError(vals);
  float correction = computePID(error, dt);

  // Map correction to differential: subtract from left, add to right (or vice versa)
  int leftSpeed = BASE_SPEED - (int)correction;
  int rightSpeed = BASE_SPEED + (int)correction;

  // clamp
  leftSpeed = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  driveForwardDifferential(leftSpeed, rightSpeed);

  // Debug prints
  static unsigned long lastDebug = 0;
  if (millis() - lastDebug > 250) {
    lastDebug = millis();
    Serial.print("Line active: "); Serial.print(active);
    Serial.print(" | error: "); Serial.print(error);
    Serial.print(" | corr: "); Serial.print(correction);
    Serial.print(" | L:"); Serial.print(leftSpeed); Serial.print(" R:"); Serial.print(rightSpeed);
    Serial.print(" | minUS: ");
    float minUS = 999; for (int i=0;i<US_COUNT;i++) if (lastDistances[i] < minUS) minUS = lastDistances[i];
    Serial.println(minUS);
  }

  // small loop delay
  delay(5);
}
