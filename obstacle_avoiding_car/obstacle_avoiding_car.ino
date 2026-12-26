// Obstacle-avoiding car: drives forward, and when something is close it backs up,
// looks right and left with a servo-mounted ultrasonic sensor, and turns to the freer side.

#include <AFMotor.h>
#include <NewPing.h>
#include <Servo.h>

const int TRIG_PIN = A0;
const int ECHO_PIN = A1;
const int SERVO_PIN = 10;

const int MAX_DISTANCE_CM = 200;     // sensor range
const int NO_ECHO_CM = 250;          // reported when nothing is in range
const int OBSTACLE_DISTANCE_CM = 15; // closer than this triggers avoidance

const int DRIVE_SPEED = 190; // motor speeds are 0-255
const int TURN_SPEED = 244;

const int SERVO_RIGHT = 50;
const int SERVO_CENTER = 115;
const int SERVO_LEFT = 170;

NewPing sonar(TRIG_PIN, ECHO_PIN, MAX_DISTANCE_CM);
AF_DCMotor motor1(1, MOTOR12_1KHZ);
AF_DCMotor motor2(2, MOTOR12_1KHZ);
AF_DCMotor motor3(3, MOTOR34_1KHZ);
AF_DCMotor motor4(4, MOTOR34_1KHZ);
Servo sensorServo;

bool drivingForward = false;

void setup() {
  Serial.begin(9600);
  sensorServo.attach(SERVO_PIN);
  sensorServo.write(SERVO_CENTER);
  delay(2000);
}

void loop() {
  int distance = readDistance();
  Serial.println(distance);

  if (distance <= OBSTACLE_DISTANCE_CM) {
    avoidObstacle();
  } else {
    moveForward();
  }
}

void avoidObstacle() {
  stopMotors();
  delay(100);
  moveBackward();
  delay(300);
  stopMotors();
  delay(200);

  int distanceRight = lookTowards(SERVO_RIGHT);
  int distanceLeft = lookTowards(SERVO_LEFT);
  if (distanceRight >= distanceLeft) {
    turnRight();
  } else {
    turnLeft();
  }
  stopMotors();
  delay(200);
}

// Points the sensor in a direction, measures, and points it forward again.
int lookTowards(int angle) {
  sensorServo.write(angle);
  delay(500);
  int distance = readDistance();
  delay(100);
  sensorServo.write(SERVO_CENTER);
  return distance;
}

int readDistance() {
  delay(70); // let the previous echo fade
  int cm = sonar.ping_cm();
  return cm == 0 ? NO_ECHO_CM : cm; // NewPing returns 0 when there is no echo
}

void setMotors(uint8_t leftDirection, uint8_t rightDirection) {
  motor1.run(leftDirection);
  motor4.run(leftDirection);
  motor2.run(rightDirection);
  motor3.run(rightDirection);
}

void setSpeed(int speed) {
  motor1.setSpeed(speed);
  motor2.setSpeed(speed);
  motor3.setSpeed(speed);
  motor4.setSpeed(speed);
}

// Speeds up gradually so the motors don't pull too much current at once.
void rampUp() {
  for (int speed = 0; speed < DRIVE_SPEED; speed += 2) {
    setSpeed(speed);
    delay(5);
  }
}

void stopMotors() {
  setMotors(RELEASE, RELEASE);
  drivingForward = false;
}

void moveForward() {
  if (drivingForward) {
    return;
  }
  drivingForward = true;
  setMotors(FORWARD, FORWARD);
  rampUp();
}

void moveBackward() {
  drivingForward = false;
  setMotors(BACKWARD, BACKWARD);
  rampUp();
}

void turnRight() {
  setMotors(FORWARD, BACKWARD);
  setSpeed(TURN_SPEED);
  delay(500);
}

void turnLeft() {
  setMotors(BACKWARD, FORWARD);
  setSpeed(TURN_SPEED);
  delay(500);
}
