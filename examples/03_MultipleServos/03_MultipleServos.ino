/*
  Mbot - Multiple Servos
  Attach several positional servos by ID.
*/
#include <Mbot.h>

Mbot bot;

void setup() {
  Serial.begin(115200);

  bot.attachServo(0, 5, 1000, 2000, 20, 160); // ultrasonic scanner
  bot.attachServo(1, 6, 1000, 2000, 10, 170); // gripper
  bot.attachServo(2, 12, 1000, 2000, 20, 160); // auxiliary mechanism

  bot.begin();

  bot.setServoAngles(0, 145, 90, 35);
  bot.setServoAngles(1, 140, 90, 35);
  bot.setServoMotionLimits(150.0f, 600.0f, 25000.0f);

  bot.startServoSweep(0, 5, 120);
}

void loop() {
  bot.update();

  // Other examples:
  // bot.moveServo(1, 45);
  // bot.servoCenter(1);
  // bot.stopServoSweep(0);
}
