# Mbot — GTech Labs

**Mbot** is a configurable Arduino robot-control library from **GTech Labs**. It is designed as a reusable hardware abstraction layer: attach the pins and devices your robot actually uses, then write the robot behavior using the library API.

## Design goals

- Configure pins in the sketch; the library does not hard-code one robot layout.
- Attach multiple sensors by ID.
- Keep the core free of dynamic allocation and `String` usage for small AVR boards.
- Use a cooperative `update()` loop instead of blocking sensor reads.
- Treat ultrasonic no-echo as **invalid/unknown**, not as a safe open path.
- Provide jerk-limited motor output profiles and smooth multi-servo movement.
- Keep motor control and sensor acquisition separate from the user's autonomy logic.

## Install

1. Download `Mbot_Arduino_Library.zip`.
2. Arduino IDE → **Sketch → Include Library → Add .ZIP Library…**
3. Select the ZIP.
4. Restart the IDE if `Mbot` does not appear under the Examples menu.
5. Include it with:

```cpp
#include <Mbot.h>
```

The library depends on Arduino's `Servo` library.

## Capacity defaults

The default capacities are intentionally conservative for small AVR boards. They can be lowered or increased before including the library, subject to SRAM and the board's Servo implementation:

```cpp
#define MBOT_MAX_MOTORS 4
#define MBOT_MAX_ULTRASONIC 3
#define MBOT_MAX_IR 4
#define MBOT_MAX_PIR 2
#define MBOT_MAX_ANALOG 4
#define MBOT_MAX_DIGITAL 4
#define MBOT_MAX_SERVOS 3
#include <Mbot.h>
```

For an Uno/Nano with 2 KB SRAM, do not raise these values casually. Each extra channel consumes RAM. Multiple servos are also limited by the Servo library/timer resources of the target board.

## 1. Attach motor pins

Each motor is one H-bridge channel with PWM/enable plus two direction inputs. This works with L298N and many compatible dual H-bridge boards.

```cpp
Mbot bot;

void setup() {
  // Motor ID 0 = left, ID 1 = right.
  bot.attachMotor(0, 6, 7, 8, false);   // pwm, IN1, IN2, inverted
  bot.attachMotor(1, 11, 10, 9, true);

  bot.begin();
}

void loop() {
  bot.update();
}
```

Or attach both sides together:

```cpp
bot.attachDifferentialDrive(
  6, 7, 8,       // left PWM, IN1, IN2
  11, 10, 9,     // right PWM, IN3, IN4
  false, true    // left/right inversion
);
```

For an enable pin that should be on whenever the motor is driven, use `MBOT_NO_PIN` for the PWM argument. PWM regulation is then unavailable for that channel.

## 2. Drive the robot

```cpp
bot.move(MBOT_FORWARD, 120);
bot.move(MBOT_REVERSE, 100);
bot.move(MBOT_LEFT, 110);        // forward arc to left
bot.move(MBOT_RIGHT, 110);       // forward arc to right
bot.move(MBOT_SPIN_CW, 95);
bot.move(MBOT_SPIN_CCW, 95);

bot.setDrive(120, 110);          // signed left/right PWM
bot.moveFor(MBOT_FORWARD, 100, 1500); // non-blocking timed move
bot.stop();                      // jerk-limited deceleration
bot.emergencyStop();             // immediate PWM cut
```

`move()` uses motor IDs 0 and 1. `setMotor()` can command any attached motor ID. `MBOT_LEFT`/`MBOT_RIGHT` are forward arcs; `MBOT_SPIN_CW`/`MBOT_SPIN_CCW` pivot in place.

## 3. Attach multiple ultrasonic sensors

```cpp
bot.attachUltrasonic(0, 3, 2);     // ID 0, TRIG D3, ECHO D2
bot.attachUltrasonic(1, A0, A1);   // ID 1, second HC-SR04
bot.attachUltrasonic(2, 12, 13);   // ID 2, third HC-SR04

int16_t front = bot.ultrasonicCm(0);        // -1 if no valid echo
int16_t filtered = bot.ultrasonicMedianCm(0);
bool fresh = bot.ultrasonicFresh(0, 250);
```

The library schedules one ultrasonic ping at a time with a global minimum interval (default 65 ms) to reduce cross-talk. Measurements are non-blocking: keep calling `bot.update()`. With multiple ultrasonic sensors, each sensor is updated in round-robin order, so per-sensor refresh rate decreases as sensor count increases. Mount sensors so they do not acoustically face each other where possible.

## 4. Attach multiple IR sensors

```cpp
bot.attachIR(0, 13, true, 8);  // ID 0, active-LOW, debounce 8 ms
bot.attachIR(1, 4, true, 8);
bot.attachIR(2, 12, false, 10); // active-HIGH example

if (bot.irTriggered(0)) {
  // obstacle on sensor 0
}
```

`activeLow=true` is appropriate for many LM393 comparator IR obstacle modules. Verify the output polarity on the actual module.

## 5. Attach multiple PIR sensors

```cpp
bot.attachPIR(0, A2, true, 60000UL, 100);
bot.attachPIR(1, A3, true, 60000UL, 100);

if (bot.pirReady(0) && bot.pirMotion(0)) {
  // motion event
}
```

PIR warm-up is per sensor. The default example uses 60 seconds; check the actual module datasheet. A PIR output can remain HIGH for the module's configured hold time after movement.

## 6. Generic analog sensors

Use this for soil moisture analog outputs, potentiometers, analog light sensors, battery dividers (with suitable scaling/protection), analog line sensors, etc.

```cpp
bot.attachAnalogSensor(0, A0, 200, 850, true, 25);
int raw = bot.analogRaw(0);
uint8_t percent = bot.analogPercent(0);
```

`rawAtZero` and `rawAtHundred` define the calibration endpoints. `inverted=true` reverses the percentage direction.

## 7. Generic digital sensors

Use this for bump switches, limit switches, digital line sensors, digital threshold modules and other on/off signals.

```cpp
bot.attachDigitalSensor(0, A4, true, false, 5);
if (bot.digitalSensorActive(0)) {
  // input is active
}
```

## 8. Attach multiple servos

```cpp
bot.attachServo(0, 5, 1000, 2000, 20, 160); // radar scanner
bot.attachServo(1, 6, 1000, 2000, 10, 170); // gripper

bot.setServoAngles(0, 145, 90, 35);
bot.moveServo(0, 120);
bot.servoLeft(0);
bot.servoRight(0);
bot.servoCenter(0);

bot.startServoSweep(0, 5, 150);
bot.stopServoSweep(0);
```

The servo position is a **commanded position estimate**. Standard servos do not report their actual shaft angle unless they have a separate feedback connection. `moveServo()` is asynchronous; `bot.update()` advances the S-curve trajectory.

## 9. Motor tuning

```cpp
bot.setMotorMaximumPWM(180);
bot.setMotorInversion(0, false);
bot.setMotorInversion(1, true);
bot.setDifferentialTrim(100.0f, 96.0f);
bot.setTurnRatio(0.55f);
bot.setMotorRamp(0.15f, 260.0f, 330.0f, 2200.0f);
bot.enableMotorJerkLimiter(true);
bot.setBreakawayCompensation(false, 85);
```

PWM is an open-loop command. Without wheel encoders, the library cannot determine real motor RPM, distance travelled or physical acceleration. Tune breakaway PWM and trims on the actual vehicle, initially with wheels raised.

## 10. Command watchdog

For a PC/remote control link:

```cpp
bot.enableCommandWatchdog(500);  // 500 ms timeout
```

Refresh it when a valid control packet is received:

```cpp
bot.refreshCommandWatchdog();
```

If a non-zero motor target is not refreshed before the timeout, the library calls `emergencyStop()`. A deliberate `stop()` is allowed to complete its smooth deceleration. `moveFor()` uses its own duration timer. The watchdog is disabled by default.

## 11. One required loop rule

```cpp
void loop() {
  bot.update(); // call frequently

  // Your navigation, remote control or behavior code goes here.
}
```

Avoid long `delay()` calls. The library's sonar scheduler, motor profiles, input debounce and servo trajectories are cooperative and need frequent updates.

## Hardware notes

- Motor supply must come from an appropriate motor battery through the motor driver, never from Arduino 5V.
- Tie Arduino ground, motor-driver ground and external servo-supply ground together.
- A separate regulated supply may be needed for SG90 servos. Check current capacity and voltage under load.
- On ATmega328P Uno/Nano, the standard Servo library disables `analogWrite()` PWM on D9/D10 while servos are attached. Plan motor enable pins accordingly.
- Sensor pin assignments must be unique where electrical functions conflict. Avoid using the same pin for motor output and a sensor input.
- The library does not include protocol-specific DHT/BME280/MPU6050 drivers. Use their dedicated libraries, then feed your application logic from those libraries alongside Mbot.

## Project structure

```text
Mbot/
  library.properties
  keywords.txt
  README.md
  CHANGELOG.md
  src/
    Mbot.h
    Mbot.cpp
  examples/
    01_BasicDrive/
    02_MultipleSensors/
    03_MultipleServos/
    04_BasicObstacleAvoidance/
```


## Before publishing to Arduino Library Manager

After creating the GitHub repository, add its exact URL to the `url=` field in
`library.properties`. The field is intentionally not guessed in this package.
A public GitHub repository can be used for direct ZIP installation before
Library Manager indexing/submission.
