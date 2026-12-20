/*
  line_follower.ino

  PID line follower for an Arduino Nano with a TB6612FNG motor driver
  and a row of digital IR sensors (IR sensor 1 = far left ... IR sensor 5 = far right).

  NOTE: this is a re-created version of the program. The original
  competition code was lost, so the logic below is rebuilt from the same
  hardware. Check the wiring and tune the gains on your own robot.

  Behaviour
    - The robot follows a BLACK line on a light surface.
    - No black line under any sensor  -> motors stop.
    - All sensors on black            -> motors stop.
    - Otherwise a PID controller steers using the sensor position.
      (Motion resumes by itself when a valid line is seen again.)

  Wiring (Arduino Nano -> TB6612FNG)
    D7  -> AIN1   left motor direction
    D8  -> AIN2   left motor direction
    D5  -> PWMA   left motor speed (PWM)
    D9  -> BIN1   right motor direction
    D10 -> BIN2   right motor direction
    D6  -> PWMB   right motor speed (PWM)
    D4  -> STBY   driver enable (HIGH = on)
    5V  -> VCC    logic supply
    GND -> GND    common ground with the motor battery
    Motor battery + -> VM
    Left motor  -> AO1, AO2      Right motor -> BO1, BO2

  IR sensors (digital outputs)
    A0 -> IR sensor 1 (far left)
    A1 -> IR sensor 2
    A2 -> IR sensor 3 (centre)
    A3 -> IR sensor 4
    A4 -> IR sensor 5 (far right)
    VCC -> 5V, GND -> GND

  If the left and right motors turn the wrong way, swap that motor's two
  wires (AO1/AO2 or BO1/BO2).

  Author: P Hareesh Kumar
*/

// ---------------- Pins ----------------
const uint8_t AIN1 = 7;
const uint8_t AIN2 = 8;
const uint8_t PWMA = 5;
const uint8_t BIN1 = 9;
const uint8_t BIN2 = 10;
const uint8_t PWMB = 6;
const uint8_t STBY = 4;

const uint8_t NUM_SENSORS = 5;
// IR sensor ids 1..5 are stored at index 0..4
const uint8_t SENSOR_PINS[NUM_SENSORS] = {A0, A1, A2, A3, A4};

// Most IR modules output HIGH over black and LOW over white.
// If your modules are the other way round, change this to LOW.
const uint8_t BLACK_LEVEL = HIGH;

// Position weight of each sensor: left is negative, right is positive.
const int8_t WEIGHTS[NUM_SENSORS] = {-2, -1, 0, 1, 2};

// ---------------- Tuning ----------------
const int BASE_SPEED = 120;    // 0-255, forward speed on a straight line
const int MAX_SPEED  = 200;    // upper limit for either motor
float Kp = 30.0;
float Ki = 0.0;
float Kd = 20.0;
const float INTEGRAL_LIMIT = 50.0;

const bool DEBUG = false;      // set true to print sensor states at 115200 baud

// ---------------- State ----------------
float lastError = 0;
float integral = 0;
unsigned long lastTime = 0;

void setMotor(uint8_t in1, uint8_t in2, uint8_t pwm, int speed) {
  speed = constrain(speed, -MAX_SPEED, MAX_SPEED);
  if (speed > 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
    analogWrite(pwm, speed);
  } else if (speed < 0) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
    analogWrite(pwm, -speed);
  } else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
    analogWrite(pwm, 0);
  }
}

void driveMotors(int left, int right) {
  setMotor(AIN1, AIN2, PWMA, left);
  setMotor(BIN1, BIN2, PWMB, right);
}

void stopMotors() {
  driveMotors(0, 0);
}

void resetPid() {
  integral = 0;
  lastError = 0;
  lastTime = millis();
}

void setup() {
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMA, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);          // enable the TB6612FNG

  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    pinMode(SENSOR_PINS[i], INPUT);
  }

  if (DEBUG) Serial.begin(115200);
  stopMotors();
  resetPid();
}

void loop() {
  // Read IR sensor 1..5
  bool onBlack[NUM_SENSORS];
  uint8_t blackCount = 0;
  int weightedSum = 0;

  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    onBlack[i] = (digitalRead(SENSOR_PINS[i]) == BLACK_LEVEL);
    if (onBlack[i]) {
      blackCount++;
      weightedSum += WEIGHTS[i];
    }
  }

  if (DEBUG) {
    for (uint8_t i = 0; i < NUM_SENSORS; i++) Serial.print(onBlack[i] ? '1' : '0');
    Serial.println();
  }

  // No black line detected, or all sensors on black: stop the motors
  if (blackCount == 0 || blackCount == NUM_SENSORS) {
    stopMotors();
    resetPid();
    return;
  }

  // Line position: negative = line to the left, positive = line to the right
  float error = (float)weightedSum / blackCount;

  unsigned long now = millis();
  float dt = (now - lastTime) / 1000.0;
  if (dt <= 0) dt = 0.001;
  lastTime = now;

  integral += error * dt;
  integral = constrain(integral, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
  float derivative = (error - lastError) / dt;
  lastError = error;

  float correction = Kp * error + Ki * integral + Kd * derivative / 100.0;

  // Line on the right (error > 0): speed up the left motor, slow the right one
  int leftSpeed  = BASE_SPEED + (int)correction;
  int rightSpeed = BASE_SPEED - (int)correction;
  driveMotors(leftSpeed, rightSpeed);
}
