#include <LiquidCrystal.h>
#include <string.h>

// ---------- LCD ----------
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// ---------- HC-SR04 ultrasonic sensor ----------
const int TRIG_PIN = 13;
const int ECHO_PIN = 1;

const float OBSTACLE_STOP_CM = 15.0;
const float OBSTACLE_CLEAR_CM = 25.0;

// ---------- Motor driver ----------
const int ENA = 2;    // Left motor speed - software PWM
const int ENB = 3;    // Right motor speed - hardware PWM

const int IN1 = A1;   // Left motor direction
const int IN2 = A2;
const int IN3 = A3;   // Right motor direction
const int IN4 = A4;

// ---------- Line sensors ----------
const int SENSOR_L = 11;
const int SENSOR_R = 12;

const int SENSOR_L_BLACK = LOW;
const int SENSOR_R_BLACK = LOW;

// ---------- Motor settings ----------
const int STRAIGHT_SPEED = 185;

const int TURN_OUTER_SPEED = 230;
const int TURN_INNER_SPEED = 90;

const int RECOVERY_SPEED = 210;

const bool SWAP_MOTOR_SIDES = false;
const bool ENABLE_FINISH = true;

// ---------- Lost line recovery ----------
const unsigned long CHECK_MS = 150;
const unsigned long SEARCH_FIRST_MS = 1000;
const unsigned long SEARCH_SECOND_MS = 2800;
const unsigned long SWEEP_PERIOD_MS = 3600;

// ---------- Finish settings ----------
const unsigned long FINISH_HOLD_MS = 10;
const unsigned long FINISH_ARM_MS = 16000;

// ---------- Software PWM ----------
const unsigned long PWM_PERIOD = 2000UL;

int leftDuty = 0;
int rightDuty = 0;

void softPwm() {

  unsigned long t = micros() % PWM_PERIOD;

  digitalWrite(
    ENA,
    t < (unsigned long)leftDuty * PWM_PERIOD / 255UL
    ? HIGH : LOW
  );
}

// ---------- Obstacle detection ----------
float readObstacleDistance() {

  // Make sure the trigger starts LOW
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);

  // Send a 10 microsecond trigger signal
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // Measure the echo pulse
  unsigned long duration =
    pulseIn(ECHO_PIN, HIGH, 25000UL);

  // No echo means no obstacle detected within
  // the sensor's effective measurement range
  if (duration == 0) {
    return 0;
  }

  // Convert echo time into distance in centimetres
  return duration * 0.0343 / 2.0;
}

// ---------- Motor movement ----------
void drive(int left, int right) {

  if (SWAP_MOTOR_SIDES) {
    int temp = left;
    left = right;
    right = temp;
  }

  left = constrain(left, -255, 255);
  right = constrain(right, -255, 255);

  leftDuty = abs(left);
  rightDuty = abs(right);

  // Left motor direction
  digitalWrite(IN1, left > 0 ? HIGH : LOW);
  digitalWrite(IN2, left < 0 ? HIGH : LOW);

  // Right motor direction
  digitalWrite(IN3, right > 0 ? HIGH : LOW);
  digitalWrite(IN4, right < 0 ? HIGH : LOW);

  // Right motor hardware PWM
  analogWrite(ENB, rightDuty);
}

// Stop both motors
void stopCar() {

  leftDuty = 0;
  rightDuty = 0;

  digitalWrite(ENA, LOW);
  analogWrite(ENB, 0);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

// ---------- Movement functions ----------
void forward() {
  drive(STRAIGHT_SPEED, STRAIGHT_SPEED);
}

void turnLeft() {
  drive(TURN_INNER_SPEED, TURN_OUTER_SPEED);
}

void turnRight() {
  drive(TURN_OUTER_SPEED, TURN_INNER_SPEED);
}

void searchLeft() {
  drive(-RECOVERY_SPEED, RECOVERY_SPEED);
}

void searchRight() {
  drive(RECOVERY_SPEED, -RECOVERY_SPEED);
}

// ---------- LCD ----------
unsigned long startTime = 0;
unsigned long lastLcd = 0;

void displayStatus(
  bool leftBlack,
  bool rightBlack,
  const char* action,
  float distance,
  unsigned long elapsedMs
) {

  if (millis() - lastLcd < 300) return;

  lastLcd = millis();

  // First LCD row
  lcd.setCursor(0, 0);

  lcd.print("L:");
  lcd.print(leftBlack ? "B" : "W");

  lcd.print(" R:");
  lcd.print(rightBlack ? "B" : "W");

  lcd.print(" ");
  lcd.print(action);

  // Clear remaining characters
  int used = 6 + strlen(action);

  for (int i = used; i < 16; i++) {
    lcd.print(" ");
  }

  // Second LCD row
  lcd.setCursor(0, 1);

  lcd.print("D:");

  if (distance == 0) {
    lcd.print("---");
  } else {
    lcd.print(distance, 1);
  }

  lcd.print("cm T:");
  lcd.print(elapsedMs / 1000.0, 1);
  lcd.print("s ");
}

// ---------- Finish ----------
void finishRun(const char* message) {

  stopCar();

  unsigned long finalTime = millis() - startTime;

  lcd.clear();

  lcd.setCursor(0, 0);
  lcd.print(message);

  lcd.setCursor(0, 1);
  lcd.print("Time:");
  lcd.print(finalTime / 1000.0, 1);
  lcd.print("s");

  while (true) {
    delay(1000);
  }
}

// ---------- State variables ----------
unsigned long bothBlackSince = 0;
unsigned long lostSince = 0;

int lastSeenSide = 1;

bool obstacleStopped = false;

// ---------- Setup ----------
void setup() {

  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(SENSOR_L, INPUT);
  pinMode(SENSOR_R, INPUT);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  digitalWrite(TRIG_PIN, LOW);

  stopCar();

  lcd.begin(16, 2);

  lcd.print("TASK 3 ROBOT");
  lcd.setCursor(0, 1);
  lcd.print("Starting...");

  delay(2000);

  lcd.clear();

  startTime = millis();
}

// ---------- Main loop ----------
void loop() {

  unsigned long now = millis();

  unsigned long elapsed = now - startTime;

  // =================================
  // 1. CHECK FOR OBSTACLE
  // =================================

  float distance = readObstacleDistance();

  // Stop when an obstacle is 20 cm or closer
  if (distance > 0 &&
      distance <= OBSTACLE_STOP_CM) {

    obstacleStopped = true;
  }

  // Resume only when the obstacle is farther
  // than 25 cm (prevents rapid switching)
  if (distance == 0 ||
      distance >= OBSTACLE_CLEAR_CM) {

    obstacleStopped = false;
  }

  // =================================
  // 2. OBSTACLE RESPONSE
  // =================================

  if (obstacleStopped) {

    stopCar();

    // Reset line recovery timers
    lostSince = 0;
    bothBlackSince = 0;

    displayStatus(
      false,
      false,
      "STOP",
      distance,
      elapsed
    );

    return;
  }

  // =================================
  // 3. READ LINE SENSORS
  // =================================

  bool leftBlack =
    (digitalRead(SENSOR_L) == SENSOR_L_BLACK);

  bool rightBlack =
    (digitalRead(SENSOR_R) == SENSOR_R_BLACK);

  const char* action = "";

  // =================================
  // 4. LINE FOLLOWING
  // =================================

  // BOTH BLACK
  if (leftBlack && rightBlack) {

    lostSince = 0;

    if (bothBlackSince == 0) {
      bothBlackSince = now;
    }

    if (ENABLE_FINISH &&
        elapsed >= FINISH_ARM_MS &&
        now - bothBlackSince >= FINISH_HOLD_MS) {

      finishRun("TRACK FINISHED!");
    }

    forward();

    action = "FORWARD";
  }

  // LEFT BLACK, RIGHT WHITE
  else if (leftBlack && !rightBlack) {

    bothBlackSince = 0;
    lostSince = 0;

    lastSeenSide = -1;

    turnLeft();

    action = "LEFT";
  }

  // LEFT WHITE, RIGHT BLACK
  else if (!leftBlack && rightBlack) {

    bothBlackSince = 0;
    lostSince = 0;

    lastSeenSide = 1;

    turnRight();

    action = "RIGHT";
  }

  // BOTH WHITE
  else {

    bothBlackSince = 0;

    if (lostSince == 0) {
      lostSince = now;
    }

    unsigned long lostTime = now - lostSince;

    if (lostTime < CHECK_MS) {

      forward();

      action = "CHECK";
    }

    else {

      int searchDirection;

      if (lostTime < SEARCH_FIRST_MS) {

        searchDirection = lastSeenSide;
      }

      else if (lostTime < SEARCH_SECOND_MS) {

        searchDirection = -lastSeenSide;
      }

      else {

        unsigned long phase =
          (lostTime - SEARCH_SECOND_MS) % SWEEP_PERIOD_MS;

        searchDirection =
          (phase < SWEEP_PERIOD_MS / 2)
          ? lastSeenSide
          : -lastSeenSide;
      }

      if (searchDirection < 0) {

        searchLeft();

        action = "SEARCH L";
      }

      else {

        searchRight();

        action = "SEARCH R";
      }
    }
  }

  // Update software PWM
  softPwm();

  // Update LCD
  displayStatus(
    leftBlack,
    rightBlack,
    action,
    distance,
    elapsed
  );
}