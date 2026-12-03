/*
  Mbot - Basic Drive
  Pin configuration copied from the user's latest uploaded sketch:
    HC-SR04 TRIG D3 / ECHO D2
    Servo D5
    IR right D4 / left D13
    L298N ENA D6 / ENB D11
    IN1 D7 / IN2 D8 / IN3 D10 / IN4 D9
*/
#include <Mbot.h>

Mbot bot;

void setup() {
  Serial.begin(115200);

  // Attach motor channels: ID 0 = left, ID 1 = right.
  bot.attachDifferentialDrive(
    6, 7, 8,
    11, 10, 9,
    false, true
  );

  // Attach the sensors using IDs.
  bot.attachUltrasonic(0, 3, 2);
  bot.attachIR(0, 13, true, 8); // left IR, active LOW
  bot.attachIR(1, 4, true, 8);  // right IR, active LOW
  bot.attachServo(0, 5, 1000, 2000, 25, 155);

  bot.begin();

  // Optional tuning.
  bot.setMotorRamp(0.15f, 240.0f, 320.0f, 2200.0f);
  bot.setDifferentialTrim(100.0f, 100.0f);
  bot.setServoAngles(0, 145, 90, 35);

  Serial.println(F("Mbot Basic Drive ready."));
}

void loop() {
  bot.update();

  // Uncomment one command at a time for a short supervised test:
  // bot.move(MBOT_FORWARD, 100);
  // bot.move(MBOT_REVERSE, 90);
  // bot.move(MBOT_SPIN_CW, 90);
  // bot.stop();
}
