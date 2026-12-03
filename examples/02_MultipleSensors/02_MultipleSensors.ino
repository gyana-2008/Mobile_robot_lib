/*
  Mbot - Multiple Sensors
  Demonstrates multiple HC-SR04, IR, PIR, analog and generic digital sensors.
*/
#include <Mbot.h>

Mbot bot;

void setup() {
  Serial.begin(115200);

  // Two ultrasonic sensors. Their pings are automatically staggered.
  bot.attachUltrasonic(0, 3, 2);      // front
  bot.attachUltrasonic(1, 8, 9);      // rear/side: change to your actual pins

  // Multiple IR obstacle sensors.
  bot.attachIR(0, 13, true, 8);       // left
  bot.attachIR(1, 4, true, 8);        // right
  bot.attachIR(2, 12, false, 10);     // active-HIGH example

  // PIR sensors with 60-second warm-up.
  bot.attachPIR(0, A2, true, 60000UL, 100);
  bot.attachPIR(1, A3, true, 60000UL, 100);

  // Analog inputs: calibrate endpoints for the actual sensor.
  bot.attachAnalogSensor(0, A0, 200, 850, true, 25);
  bot.attachAnalogSensor(1, A1, 0, 1023, false, 30);

  // Generic digital input, e.g. a bumper/limit switch.
  bot.attachDigitalSensor(0, A4, true, false, 8);

  bot.begin();
  Serial.println(F("Mbot multiple sensor monitor ready."));
}

void loop() {
  bot.update();

  static uint32_t lastPrint = 0;
  if (millis() - lastPrint >= 500) {
    lastPrint = millis();

    Serial.print(F("US0=")); Serial.print(bot.ultrasonicCm(0));
    Serial.print(F(" US1=")); Serial.print(bot.ultrasonicCm(1));

    Serial.print(F(" IR0=")); Serial.print(bot.irTriggered(0));
    Serial.print(F(" IR1=")); Serial.print(bot.irTriggered(1));

    Serial.print(F(" PIR0_READY=")); Serial.print(bot.pirReady(0));
    Serial.print(F(" PIR0_MOTION=")); Serial.print(bot.pirMotion(0));
    Serial.print(F(" PIR1_MOTION=")); Serial.print(bot.pirMotion(1));

    Serial.print(F(" A0_RAW=")); Serial.print(bot.analogRaw(0));
    Serial.print(F(" A0_PERCENT=")); Serial.print(bot.analogPercent(0));

    Serial.print(F(" DIGITAL0=")); Serial.println(bot.digitalSensorActive(0));
  }
}
