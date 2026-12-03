/*
  Mbot - Basic Obstacle Avoidance
  A compact state-machine example for the library.
  Calibrate turn time and clearance thresholds on the actual robot.
  Test with wheels raised first, then supervise on an open floor.
*/
#include <Mbot.h>

Mbot bot;

enum NavState {
  CRUISE,
  WAIT_LEFT_SERVO,
  COLLECT_LEFT,
  WAIT_RIGHT_SERVO,
  COLLECT_RIGHT,
  WAIT_CENTER_SERVO,
  TURNING,
  VERIFY
};

NavState state = CRUISE;
uint32_t stateStartedMs = 0;
uint32_t sampleBaseline = 0;
int16_t leftRange = -1;
int16_t rightRange = -1;

void enter(NavState next) {
  state = next;
  stateStartedMs = millis();
}

uint32_t sonarSampleCount() {
  MbotUltrasonicReading reading;
  if (!bot.ultrasonicReading(0, reading)) return 0;
  return reading.sampleCount;
}

void beginLeftScan() {
  bot.stop();
  bot.servoLeft(0);
  sampleBaseline = sonarSampleCount();
  enter(WAIT_LEFT_SERVO);
}

void setup() {
  Serial.begin(115200);

  // Latest uploaded hardware pin map:
  // ENA D6, ENB D11, IN1 D7, IN2 D8, IN3 D10, IN4 D9.
  bot.attachDifferentialDrive(6, 7, 8, 11, 10, 9, false, true);

  bot.attachUltrasonic(0, 3, 2);
  bot.attachIR(0, 13, true, 8);  // left IR, active LOW
  bot.attachIR(1, 4, true, 8);   // right IR, active LOW
  bot.attachServo(0, 5, 1000, 2000, 25, 155);

  if (!bot.begin()) {
    Serial.println(F("Mbot begin() reported a servo/resource attachment error."));
  }

  bot.setServoAngles(0, 145, 90, 35);
  bot.setMotorRamp(0.18f, 180.0f, 280.0f, 1600.0f);
  bot.setMotorMaximumPWM(180);
}

void loop() {
  bot.update();

  int16_t front = bot.ultrasonicCm(0);
  bool leftIR = bot.irTriggered(0);
  bool rightIR = bot.irTriggered(1);

  switch (state) {
    case CRUISE:
      if (leftIR || rightIR || (front > 0 && front <= 30)) {
        beginLeftScan();
      } else {
        bot.move(MBOT_FORWARD, 95);
      }
      break;

    case WAIT_LEFT_SERVO:
      if (!bot.servoIsMoving(0)) {
        sampleBaseline = sonarSampleCount();
        enter(COLLECT_LEFT);
      }
      break;

    case COLLECT_LEFT:
      if (sonarSampleCount() >= sampleBaseline + 2) {
        leftRange = bot.ultrasonicMedianCm(0);
        bot.servoRight(0);
        enter(WAIT_RIGHT_SERVO);
      } else if (millis() - stateStartedMs > 1200UL) {
        leftRange = -1; // no recent valid scan data
        bot.servoRight(0);
        enter(WAIT_RIGHT_SERVO);
      }
      break;

    case WAIT_RIGHT_SERVO:
      if (!bot.servoIsMoving(0)) {
        sampleBaseline = sonarSampleCount();
        enter(COLLECT_RIGHT);
      }
      break;

    case COLLECT_RIGHT:
      if (sonarSampleCount() >= sampleBaseline + 2) {
        rightRange = bot.ultrasonicMedianCm(0);
        bot.servoCenter(0);
        enter(WAIT_CENTER_SERVO);
      } else if (millis() - stateStartedMs > 1200UL) {
        rightRange = -1;
        bot.servoCenter(0);
        enter(WAIT_CENTER_SERVO);
      }
      break;

    case WAIT_CENTER_SERVO:
      if (!bot.servoIsMoving(0)) {
        if (leftRange >= 40 && (rightRange < 40 || leftRange >= rightRange)) {
          bot.moveFor(MBOT_SPIN_CCW, 95, 520);
        } else if (rightRange >= 40) {
          bot.moveFor(MBOT_SPIN_CW, 95, 520);
        } else {
          bot.moveFor(MBOT_REVERSE, 90, 450);
        }
        enter(TURNING);
      }
      break;

    case TURNING:
      if (millis() - stateStartedMs > 850UL) {
        bot.stop();
        enter(VERIFY);
      }
      break;

    case VERIFY:
      if (millis() - stateStartedMs > 250UL) {
        front = bot.ultrasonicCm(0);
        leftIR = bot.irTriggered(0);
        rightIR = bot.irTriggered(1);

        if (!leftIR && !rightIR && (front < 0 || front > 35)) {
          enter(CRUISE);
        } else {
          beginLeftScan();
        }
      }
      break;
  }
}
