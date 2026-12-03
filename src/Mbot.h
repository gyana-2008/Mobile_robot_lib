#ifndef MBOT_H
#define MBOT_H

#include <Arduino.h>
#include <Servo.h>

/*
  Mbot - GTech Labs
  Modular Arduino robot-control library.

  Supports:
    - Up to 4 independently attached DC motor channels / H-bridge outputs
    - Differential-drive convenience API (left motor ID 0, right motor ID 1)
    - Multiple HC-SR04 ultrasonic sensors using a non-blocking scheduler
    - Multiple digital IR obstacle sensors with per-sensor polarity/debounce
    - Multiple PIR motion sensors with independent warm-up timers
    - Multiple analog sensors with calibrated percentage readings
    - Multiple generic digital inputs
    - Multiple positional servos with asynchronous quintic S-curve moves
    - Motor PWM profiles, calibration and optional command watchdog

  No heap allocation is used by the core library. Capacities are fixed and
  configurable at compile time below, to suit small AVR RAM budgets.
*/

#ifndef MBOT_MAX_MOTORS
#define MBOT_MAX_MOTORS 4
#endif
#ifndef MBOT_MAX_ULTRASONIC
#define MBOT_MAX_ULTRASONIC 3
#endif
#ifndef MBOT_MAX_IR
#define MBOT_MAX_IR 4
#endif
#ifndef MBOT_MAX_PIR
#define MBOT_MAX_PIR 2
#endif
#ifndef MBOT_MAX_ANALOG
#define MBOT_MAX_ANALOG 4
#endif
#ifndef MBOT_MAX_DIGITAL
#define MBOT_MAX_DIGITAL 4
#endif
#ifndef MBOT_MAX_SERVOS
#define MBOT_MAX_SERVOS 3
#endif

#define MBOT_NO_PIN 255
#define MBOT_LEFT_MOTOR_ID 0
#define MBOT_RIGHT_MOTOR_ID 1

enum MbotDirection : uint8_t {
  MBOT_STOP = 0,
  MBOT_FORWARD,
  MBOT_REVERSE,
  MBOT_LEFT,       // forward differential arc to the left
  MBOT_RIGHT,      // forward differential arc to the right
  MBOT_SPIN_CW,    // clockwise pivot
  MBOT_SPIN_CCW    // counter-clockwise pivot
};

struct MbotMotorPins {
  uint8_t pwm;
  uint8_t in1;
  uint8_t in2;
  bool inverted;

  MbotMotorPins();
  MbotMotorPins(uint8_t pwmPin, uint8_t direction1, uint8_t direction2,
                bool reversePolarity = false);
};

struct MbotUltrasonicReading {
  int16_t distanceCm;
  bool valid;
  uint32_t updatedAtMs;
  uint32_t sampleCount;
};

class Mbot {
public:
  Mbot();

  // Call once in setup(), then call update() frequently in loop().
  bool begin();
  void update();

  // ---------------- MOTOR ATTACHMENT / CONTROL ----------------
  bool attachMotor(uint8_t motorId, const MbotMotorPins &pins);
  bool attachMotor(uint8_t motorId, uint8_t pwmPin,
                   uint8_t in1, uint8_t in2,
                   bool inverted = false);
  bool attachDifferentialDrive(
    uint8_t leftPWM, uint8_t leftIN1, uint8_t leftIN2,
    uint8_t rightPWM, uint8_t rightIN1, uint8_t rightIN2,
    bool invertLeft = false, bool invertRight = true
  );

  bool isMotorAttached(uint8_t motorId) const;
  void setMotor(uint8_t motorId, int16_t signedPWM);
  void setDrive(int16_t leftSignedPWM, int16_t rightSignedPWM);
  void move(MbotDirection direction, uint8_t pwm);
  void moveFor(MbotDirection direction, uint8_t pwm, uint32_t durationMs);
  void stop();              // smooth deceleration
  void stopMotor(uint8_t motorId);
  void emergencyStop();     // immediate output cut

  void setMotorMaximumPWM(uint8_t maximumPWM);
  void setMotorInversion(uint8_t motorId, bool inverted);
  void setMotorTrim(uint8_t motorId, float trimPercent);
  void setDifferentialTrim(float leftPercent, float rightPercent);
  void setTurnRatio(float innerWheelRatio);
  void setMotorRamp(float responseSeconds, float maxAcceleration,
                    float maxDeceleration, float maxJerk);
  void enableMotorJerkLimiter(bool enabled);
  void setBreakawayCompensation(bool enabled, uint8_t minimumPWM);

  int16_t motorTargetPWM(uint8_t motorId) const;
  int16_t motorCommandPWM(uint8_t motorId) const;
  bool motorIsMoving(uint8_t motorId) const;
  bool isMoving() const;

  // Optional watchdog for remote/PC-controlled drive.
  void enableCommandWatchdog(uint32_t timeoutMs);
  void disableCommandWatchdog();
  void refreshCommandWatchdog();
  bool commandWatchdogExpired() const;

  // ---------------- ULTRASONIC SENSOR ATTACHMENT ----------------
  bool attachUltrasonic(uint8_t sensorId, uint8_t trigPin, uint8_t echoPin,
                        uint32_t timeoutUs = 25000UL,
                        uint16_t maximumRangeCm = 400);
  int16_t ultrasonicCm(uint8_t sensorId) const;       // -1 = no echo / invalid
  int16_t ultrasonicMedianCm(uint8_t sensorId) const; // recent valid median
  bool ultrasonicValid(uint8_t sensorId) const;
  bool ultrasonicFresh(uint8_t sensorId, uint32_t maximumAgeMs) const;
  bool ultrasonicReading(uint8_t sensorId, MbotUltrasonicReading &out) const;
  void setUltrasonicGlobalInterval(uint16_t intervalMs); // minimum enforced: 60ms

  // ---------------- IR SENSOR ATTACHMENT ----------------
  bool attachIR(uint8_t sensorId, uint8_t pin,
                bool activeLow = true, uint16_t debounceMs = 8,
                bool useInternalPullup = true);
  bool irTriggered(uint8_t sensorId) const;
  bool setIRPolarity(uint8_t sensorId, bool activeLow);

  // ---------------- PIR MOTION SENSOR ATTACHMENT ----------------
  bool attachPIR(uint8_t sensorId, uint8_t pin,
                 bool activeHigh = true,
                 uint32_t warmupMs = 60000UL,
                 uint16_t debounceMs = 80);
  bool pirMotion(uint8_t sensorId) const;
  bool pirReady(uint8_t sensorId) const;
  bool pirRawState(uint8_t sensorId) const;

  // ---------------- GENERIC ANALOG SENSOR ATTACHMENT ----------------
  bool attachAnalogSensor(uint8_t sensorId, uint8_t analogPin,
                          int rawAtZero = 0, int rawAtHundred = 1023,
                          bool inverted = false,
                          uint16_t updateIntervalMs = 20);
  int16_t analogRaw(uint8_t sensorId) const;
  uint8_t analogPercent(uint8_t sensorId) const;
  bool analogSensorValid(uint8_t sensorId) const;

  // ---------------- GENERIC DIGITAL INPUT ATTACHMENT ----------------
  bool attachDigitalSensor(uint8_t sensorId, uint8_t pin,
                           bool activeHigh = true,
                           bool useInternalPullup = false,
                           uint16_t debounceMs = 5);
  bool digitalSensorActive(uint8_t sensorId) const;
  bool digitalSensorValid(uint8_t sensorId) const;

  // ---------------- SERVO ATTACHMENT / CONTROL ----------------
  bool attachServo(uint8_t servoId, uint8_t pin,
                   int minPulseUs = 1000, int maxPulseUs = 2000,
                   int minimumAngle = 10, int maximumAngle = 170);
  bool detachServo(uint8_t servoId);
  bool isServoAttached(uint8_t servoId) const;
  void moveServo(uint8_t servoId, int angle);
  void moveServoImmediate(uint8_t servoId, int angle);
  void setServoAngles(uint8_t servoId, int leftAngle,
                      int centerAngle, int rightAngle);
  void servoLeft(uint8_t servoId);
  void servoRight(uint8_t servoId);
  void servoCenter(uint8_t servoId);
  void startServoSweep(uint8_t servoId, uint8_t stepDegrees = 5,
                       uint16_t pauseMs = 150);
  void stopServoSweep(uint8_t servoId);
  void setServoReverse(uint8_t servoId, bool reverse);
  void setServoSCurve(bool enabled);
  void setServoMotionLimits(float maxVelocityDegPerSec,
                            float maxAccelerationDegPerSec2,
                            float maxJerkDegPerSec3);
  int16_t servoCommandedAngle(uint8_t servoId) const;
  bool servoIsMoving(uint8_t servoId) const;

  // ---------------- GENERAL / DEBUG ----------------
  uint8_t motorCapacity() const;
  uint8_t ultrasonicCapacity() const;
  uint8_t irCapacity() const;
  uint8_t pirCapacity() const;
  uint8_t analogCapacity() const;
  uint8_t digitalCapacity() const;
  uint8_t servoCapacity() const;

private:
  struct MotorChannel {
    bool attached;
    MbotMotorPins pins;
    float velocity;
    float acceleration;
    float target;
    float trimPercent;
  };

  struct UltrasonicChannel {
    bool attached;
    uint8_t trigPin;
    uint8_t echoPin;
    uint32_t timeoutUs;
    uint16_t maximumRangeCm;
    int16_t distanceCm;
    bool valid;
    uint32_t updatedAtMs;
    uint32_t sampleCount;
    int16_t history[3];
    uint32_t historyTime[3];
    uint8_t historyCount;
    uint8_t historyIndex;
  };

  struct DigitalSensorChannel {
    bool attached;
    uint8_t pin;
    bool activeHigh;
    bool stableActive;
    bool candidateActive;
    bool usePullup;
    uint16_t debounceMs;
    uint32_t candidateSinceMs;
  };

  struct PIRChannel {
    bool attached;
    uint8_t pin;
    bool activeHigh;
    bool stableMotion;
    bool candidateMotion;
    uint32_t warmupMs;
    uint32_t attachedAtMs;
    uint16_t debounceMs;
    uint32_t candidateSinceMs;
  };

  struct AnalogChannel {
    bool attached;
    uint8_t pin;
    int16_t rawAtZero;
    int16_t rawAtHundred;
    int16_t raw;
    bool inverted;
    uint16_t intervalMs;
    uint32_t lastUpdateMs;
  };

  struct ServoChannel {
    bool attached;
    uint8_t pin;
    Servo device;
    int minimumPulseUs;
    int maximumPulseUs;
    int minimumAngle;
    int maximumAngle;
    bool reverse;
    bool moving;
    float currentAngle;
    float startAngle;
    float targetAngle;
    uint32_t moveStartMs;
    uint32_t moveDurationMs;
    uint32_t lastUpdateMs;
    bool sweepEnabled;
    bool sweepIncreasing;
    uint8_t sweepStep;
    uint16_t sweepPauseMs;
    uint32_t sweepLastStepMs;
    int leftAngle;
    int centerAngle;
    int rightAngle;
  };

  enum SonarPhase : uint8_t {
    SONAR_IDLE,
    SONAR_TRIGGER_LOW,
    SONAR_TRIGGER_HIGH,
    SONAR_WAIT_RISE,
    SONAR_WAIT_FALL
  };

  MotorChannel _motors[MBOT_MAX_MOTORS];
  UltrasonicChannel _ultrasonic[MBOT_MAX_ULTRASONIC];
  DigitalSensorChannel _ir[MBOT_MAX_IR];
  PIRChannel _pir[MBOT_MAX_PIR];
  AnalogChannel _analog[MBOT_MAX_ANALOG];
  DigitalSensorChannel _digital[MBOT_MAX_DIGITAL];
  ServoChannel _servos[MBOT_MAX_SERVOS];

  bool _begun;
  uint8_t _maxPWM;
  float _responseSeconds;
  float _maxAcceleration;
  float _maxDeceleration;
  float _maxJerk;
  float _innerWheelRatio;
  bool _motorJerkEnabled;
  bool _servoSCurveEnabled;
  float _servoMaxVelocity;
  float _servoMaxAcceleration;
  float _servoMaxJerk;
  bool _breakawayEnabled;
  uint8_t _breakawayPWM;

  bool _watchdogEnabled;
  uint32_t _watchdogTimeoutMs;
  uint32_t _lastWatchdogRefreshMs;
  bool _watchdogExpired;

  bool _timedMoveActive;
  uint32_t _timedMoveStopAtMs;

  uint16_t _ultrasonicGlobalIntervalMs;
  uint32_t _lastAnySonarTriggerUs;
  int8_t _activeSonarId;
  uint8_t _nextSonarId;
  SonarPhase _sonarPhase;
  uint32_t _sonarPhaseStartUs;
  uint32_t _echoStartUs;

  uint32_t _lastMotorUpdateUs;

  static float clampFloat(float value, float minimum, float maximum);
  static float slewLimit(float current, float target, float maximumDelta);
  bool validMotorId(uint8_t id) const;
  bool validUltrasonicId(uint8_t id) const;
  bool validIRId(uint8_t id) const;
  bool validPIRId(uint8_t id) const;
  bool validAnalogId(uint8_t id) const;
  bool validDigitalId(uint8_t id) const;
  bool validServoId(uint8_t id) const;

  void updateMotors();
  void updateOneMotor(MotorChannel &motor, float dt);
  void applyMotor(const MotorChannel &motor);
  int16_t signedLimit(int16_t value) const;
  void updateTimedMove();
  void updateWatchdog();

  void updateUltrasonics();
  void startNextUltrasonic();
  void completeUltrasonic(int16_t cm, bool valid);

  void updateDigitalChannel(DigitalSensorChannel &channel);
  void updateIR();
  void updatePIR();
  void updateAnalog();

  void updateServos();
  void updateOneServo(ServoChannel &channel);
  void updateServoSweep(ServoChannel &channel);
  int calibratedServoAngle(const ServoChannel &channel, int angle) const;
  int servoPulse(const ServoChannel &channel, float angle) const;
};

#endif
