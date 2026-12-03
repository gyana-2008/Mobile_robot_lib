#include "Mbot.h"
#include <math.h>

// ---------------- DEFAULT STRUCT VALUES ----------------

MbotMotorPins::MbotMotorPins()
  : pwm(MBOT_NO_PIN), in1(MBOT_NO_PIN), in2(MBOT_NO_PIN), inverted(false) {}

MbotMotorPins::MbotMotorPins(uint8_t pwmPin, uint8_t direction1,
                             uint8_t direction2, bool reversePolarity)
  : pwm(pwmPin), in1(direction1), in2(direction2), inverted(reversePolarity) {}

float Mbot::clampFloat(float value, float minimum, float maximum) {
  if (value < minimum) return minimum;
  if (value > maximum) return maximum;
  return value;
}

float Mbot::slewLimit(float current, float target, float maximumDelta) {
  float difference = target - current;
  if (difference > maximumDelta) return current + maximumDelta;
  if (difference < -maximumDelta) return current - maximumDelta;
  return target;
}

// ---------------- CONSTRUCTOR ----------------

Mbot::Mbot()
  : _begun(false),
    _maxPWM(180),
    _responseSeconds(0.15f),
    _maxAcceleration(260.0f),
    _maxDeceleration(330.0f),
    _maxJerk(2200.0f),
    _innerWheelRatio(0.55f),
    _motorJerkEnabled(true),
    _servoSCurveEnabled(true),
    _servoMaxVelocity(180.0f),
    _servoMaxAcceleration(800.0f),
    _servoMaxJerk(30000.0f),
    _breakawayEnabled(false),
    _breakawayPWM(0),
    _watchdogEnabled(false),
    _watchdogTimeoutMs(500),
    _lastWatchdogRefreshMs(0),
    _watchdogExpired(false),
    _timedMoveActive(false),
    _timedMoveStopAtMs(0),
    _ultrasonicGlobalIntervalMs(65),
    _lastAnySonarTriggerUs(0),
    _activeSonarId(-1),
    _nextSonarId(0),
    _sonarPhase(SONAR_IDLE),
    _sonarPhaseStartUs(0),
    _echoStartUs(0),
    _lastMotorUpdateUs(0) {

  for (uint8_t i = 0; i < MBOT_MAX_MOTORS; i++) {
    _motors[i].attached = false;
    _motors[i].velocity = 0.0f;
    _motors[i].acceleration = 0.0f;
    _motors[i].target = 0.0f;
    _motors[i].trimPercent = 100.0f;
    _motors[i].pins = MbotMotorPins();
  }

  for (uint8_t i = 0; i < MBOT_MAX_ULTRASONIC; i++) {
    _ultrasonic[i].attached = false;
    _ultrasonic[i].distanceCm = -1;
    _ultrasonic[i].valid = false;
    _ultrasonic[i].updatedAtMs = 0;
    _ultrasonic[i].sampleCount = 0;
    _ultrasonic[i].historyCount = 0;
    _ultrasonic[i].historyIndex = 0;
    for (uint8_t j = 0; j < 3; j++) {
      _ultrasonic[i].history[j] = -1;
      _ultrasonic[i].historyTime[j] = 0;
    }
  }

  for (uint8_t i = 0; i < MBOT_MAX_IR; i++) {
    _ir[i].attached = false;
    _ir[i].stableActive = false;
    _ir[i].candidateActive = false;
    _ir[i].candidateSinceMs = 0;
  }

  for (uint8_t i = 0; i < MBOT_MAX_DIGITAL; i++) {
    _digital[i].attached = false;
    _digital[i].stableActive = false;
    _digital[i].candidateActive = false;
    _digital[i].candidateSinceMs = 0;
  }

  for (uint8_t i = 0; i < MBOT_MAX_PIR; i++) {
    _pir[i].attached = false;
    _pir[i].stableMotion = false;
    _pir[i].candidateMotion = false;
    _pir[i].attachedAtMs = 0;
    _pir[i].candidateSinceMs = 0;
  }

  for (uint8_t i = 0; i < MBOT_MAX_ANALOG; i++) {
    _analog[i].attached = false;
    _analog[i].raw = 0;
    _analog[i].lastUpdateMs = 0;
  }

  for (uint8_t i = 0; i < MBOT_MAX_SERVOS; i++) {
    _servos[i].attached = false;
    _servos[i].pin = MBOT_NO_PIN;
    _servos[i].minimumPulseUs = 1000;
    _servos[i].maximumPulseUs = 2000;
    _servos[i].minimumAngle = 10;
    _servos[i].maximumAngle = 170;
    _servos[i].reverse = false;
    _servos[i].moving = false;
    _servos[i].currentAngle = 90.0f;
    _servos[i].startAngle = 90.0f;
    _servos[i].targetAngle = 90.0f;
    _servos[i].moveStartMs = 0;
    _servos[i].moveDurationMs = 0;
    _servos[i].lastUpdateMs = 0;
    _servos[i].sweepEnabled = false;
    _servos[i].sweepIncreasing = true;
    _servos[i].sweepStep = 5;
    _servos[i].sweepPauseMs = 150;
    _servos[i].sweepLastStepMs = 0;
    _servos[i].leftAngle = 145;
    _servos[i].centerAngle = 90;
    _servos[i].rightAngle = 35;
  }
}

// ---------------- ID VALIDATION ----------------

bool Mbot::validMotorId(uint8_t id) const { return id < MBOT_MAX_MOTORS && _motors[id].attached; }
bool Mbot::validUltrasonicId(uint8_t id) const { return id < MBOT_MAX_ULTRASONIC && _ultrasonic[id].attached; }
bool Mbot::validIRId(uint8_t id) const { return id < MBOT_MAX_IR && _ir[id].attached; }
bool Mbot::validPIRId(uint8_t id) const { return id < MBOT_MAX_PIR && _pir[id].attached; }
bool Mbot::validAnalogId(uint8_t id) const { return id < MBOT_MAX_ANALOG && _analog[id].attached; }
bool Mbot::validDigitalId(uint8_t id) const { return id < MBOT_MAX_DIGITAL && _digital[id].attached; }
bool Mbot::validServoId(uint8_t id) const { return id < MBOT_MAX_SERVOS && _servos[id].attached; }

int16_t Mbot::signedLimit(int16_t value) const {
  if (value > (int16_t)_maxPWM) return _maxPWM;
  if (value < -(int16_t)_maxPWM) return -(int16_t)_maxPWM;
  return value;
}

// ---------------- BEGIN / UPDATE ----------------

bool Mbot::begin() {
  if (_begun) return true;
  bool beginOK = true;

  for (uint8_t i = 0; i < MBOT_MAX_MOTORS; i++) {
    if (_motors[i].attached) {
      if (_motors[i].pins.pwm != MBOT_NO_PIN) {
        pinMode(_motors[i].pins.pwm, OUTPUT);
        analogWrite(_motors[i].pins.pwm, 0);
      }
      pinMode(_motors[i].pins.in1, OUTPUT);
      pinMode(_motors[i].pins.in2, OUTPUT);
      digitalWrite(_motors[i].pins.in1, LOW);
      digitalWrite(_motors[i].pins.in2, LOW);
    }
  }

  for (uint8_t i = 0; i < MBOT_MAX_ULTRASONIC; i++) {
    if (_ultrasonic[i].attached) {
      pinMode(_ultrasonic[i].trigPin, OUTPUT);
      pinMode(_ultrasonic[i].echoPin, INPUT);
      digitalWrite(_ultrasonic[i].trigPin, LOW);
    }
  }

  for (uint8_t i = 0; i < MBOT_MAX_IR; i++) {
    if (_ir[i].attached) {
      pinMode(_ir[i].pin, _ir[i].usePullup ? INPUT_PULLUP : INPUT);
    }
  }

  for (uint8_t i = 0; i < MBOT_MAX_PIR; i++) {
    if (_pir[i].attached) {
      pinMode(_pir[i].pin, INPUT);
      _pir[i].attachedAtMs = millis();
      _pir[i].candidateSinceMs = millis();
    }
  }

  for (uint8_t i = 0; i < MBOT_MAX_ANALOG; i++) {
    if (_analog[i].attached) {
      pinMode(_analog[i].pin, INPUT);
      _analog[i].raw = analogRead(_analog[i].pin);
      _analog[i].lastUpdateMs = millis();
    }
  }

  for (uint8_t i = 0; i < MBOT_MAX_DIGITAL; i++) {
    if (_digital[i].attached) {
      pinMode(_digital[i].pin, _digital[i].usePullup ? INPUT_PULLUP : INPUT);
      _digital[i].candidateActive = _digital[i].activeHigh
        ? digitalRead(_digital[i].pin) == HIGH
        : digitalRead(_digital[i].pin) == LOW;
      _digital[i].stableActive = _digital[i].candidateActive;
      _digital[i].candidateSinceMs = millis();
    }
  }

  for (uint8_t i = 0; i < MBOT_MAX_SERVOS; i++) {
    if (_servos[i].attached) {
      uint8_t channel = _servos[i].device.attach(
        _servos[i].pin,
        _servos[i].minimumPulseUs,
        _servos[i].maximumPulseUs
      );

      if (channel == 255) {
        _servos[i].attached = false;
        beginOK = false;
        continue;
      }

      _servos[i].device.write((int)_servos[i].centerAngle);
      _servos[i].currentAngle = _servos[i].centerAngle;
      _servos[i].startAngle = _servos[i].centerAngle;
      _servos[i].targetAngle = _servos[i].centerAngle;
    }
  }

  _lastMotorUpdateUs = micros();
  _lastWatchdogRefreshMs = millis();
  _begun = true;
  return beginOK;
}

void Mbot::update() {
  if (!_begun) return;

  updateWatchdog();
  updateTimedMove();
  updateMotors();
  updateUltrasonics();
  updateIR();
  updatePIR();
  updateAnalog();
  updateServos();
}

// ---------------- MOTOR ATTACHMENT / CONTROL ----------------

bool Mbot::attachMotor(uint8_t motorId, const MbotMotorPins &pins) {
  if (motorId >= MBOT_MAX_MOTORS) return false;
  if (pins.in1 == MBOT_NO_PIN || pins.in2 == MBOT_NO_PIN) return false;
  if (pins.pwm == pins.in1 || pins.pwm == pins.in2) return false;

  MotorChannel &motor = _motors[motorId];
  motor.attached = true;
  motor.pins = pins;
  motor.velocity = 0.0f;
  motor.acceleration = 0.0f;
  motor.target = 0.0f;
  motor.trimPercent = 100.0f;

  if (_begun) {
    if (pins.pwm != MBOT_NO_PIN) {
      pinMode(pins.pwm, OUTPUT);
      analogWrite(pins.pwm, 0);
    }
    pinMode(pins.in1, OUTPUT);
    pinMode(pins.in2, OUTPUT);
    digitalWrite(pins.in1, LOW);
    digitalWrite(pins.in2, LOW);
  }
  return true;
}

bool Mbot::attachMotor(uint8_t motorId, uint8_t pwmPin,
                       uint8_t in1, uint8_t in2, bool inverted) {
  return attachMotor(motorId, MbotMotorPins(pwmPin, in1, in2, inverted));
}

bool Mbot::attachDifferentialDrive(
  uint8_t leftPWM, uint8_t leftIN1, uint8_t leftIN2,
  uint8_t rightPWM, uint8_t rightIN1, uint8_t rightIN2,
  bool invertLeft, bool invertRight
) {
  bool leftOK = attachMotor(MBOT_LEFT_MOTOR_ID, leftPWM, leftIN1, leftIN2, invertLeft);
  bool rightOK = attachMotor(MBOT_RIGHT_MOTOR_ID, rightPWM, rightIN1, rightIN2, invertRight);
  return leftOK && rightOK;
}

bool Mbot::isMotorAttached(uint8_t motorId) const {
  return validMotorId(motorId);
}

void Mbot::setMotor(uint8_t motorId, int16_t signedPWM) {
  if (!validMotorId(motorId)) return;
  MotorChannel &motor = _motors[motorId];
  float trimmed = (float)signedPWM * motor.trimPercent / 100.0f;
  motor.target = clampFloat(trimmed, -(float)_maxPWM, (float)_maxPWM);
  _timedMoveActive = false;
  refreshCommandWatchdog();
}

void Mbot::setDrive(int16_t leftSignedPWM, int16_t rightSignedPWM) {
  setMotor(MBOT_LEFT_MOTOR_ID, leftSignedPWM);
  setMotor(MBOT_RIGHT_MOTOR_ID, rightSignedPWM);
}

void Mbot::move(MbotDirection direction, uint8_t pwm) {
  int16_t speed = constrain((int)pwm, 0, (int)_maxPWM);
  int16_t left = 0;
  int16_t right = 0;

  switch (direction) {
    case MBOT_FORWARD: left = speed; right = speed; break;
    case MBOT_REVERSE: left = -speed; right = -speed; break;
    case MBOT_LEFT:
      left = (int16_t)(speed * _innerWheelRatio);
      right = speed;
      break;
    case MBOT_RIGHT:
      left = speed;
      right = (int16_t)(speed * _innerWheelRatio);
      break;
    case MBOT_SPIN_CW: left = speed; right = -speed; break;
    case MBOT_SPIN_CCW: left = -speed; right = speed; break;
    case MBOT_STOP:
    default:
      stop();
      return;
  }

  setDrive(left, right);
}

void Mbot::moveFor(MbotDirection direction, uint8_t pwm, uint32_t durationMs) {
  move(direction, pwm);
  _timedMoveActive = true;
  _timedMoveStopAtMs = millis() + durationMs;
}

void Mbot::stop() {
  for (uint8_t i = 0; i < MBOT_MAX_MOTORS; i++) {
    if (_motors[i].attached) _motors[i].target = 0.0f;
  }
  _timedMoveActive = false;
  refreshCommandWatchdog();
}

void Mbot::stopMotor(uint8_t motorId) {
  if (validMotorId(motorId)) _motors[motorId].target = 0.0f;
}

void Mbot::emergencyStop() {
  for (uint8_t i = 0; i < MBOT_MAX_MOTORS; i++) {
    if (!_motors[i].attached) continue;
    MotorChannel &m = _motors[i];
    m.velocity = m.acceleration = m.target = 0.0f;
    if (m.pins.pwm != MBOT_NO_PIN) analogWrite(m.pins.pwm, 0);
    digitalWrite(m.pins.in1, LOW);
    digitalWrite(m.pins.in2, LOW);
  }
  _timedMoveActive = false;
}

void Mbot::setMotorMaximumPWM(uint8_t maximumPWM) {
  _maxPWM = maximumPWM < 1 ? 1 : maximumPWM;
}

void Mbot::setMotorInversion(uint8_t motorId, bool inverted) {
  if (validMotorId(motorId)) _motors[motorId].pins.inverted = inverted;
}

void Mbot::setMotorTrim(uint8_t motorId, float trimPercent) {
  if (validMotorId(motorId)) {
    _motors[motorId].trimPercent = clampFloat(trimPercent, 50.0f, 150.0f);
  }
}

void Mbot::setDifferentialTrim(float leftPercent, float rightPercent) {
  setMotorTrim(MBOT_LEFT_MOTOR_ID, leftPercent);
  setMotorTrim(MBOT_RIGHT_MOTOR_ID, rightPercent);
}

void Mbot::setTurnRatio(float innerWheelRatio) {
  _innerWheelRatio = clampFloat(innerWheelRatio, 0.0f, 1.0f);
}

void Mbot::setMotorRamp(float responseSeconds, float maxAcceleration,
                        float maxDeceleration, float maxJerk) {
  _responseSeconds = clampFloat(responseSeconds, 0.05f, 2.0f);
  _maxAcceleration = clampFloat(maxAcceleration, 10.0f, 2000.0f);
  _maxDeceleration = clampFloat(maxDeceleration, 10.0f, 2500.0f);
  _maxJerk = clampFloat(maxJerk, 100.0f, 30000.0f);
}

void Mbot::enableMotorJerkLimiter(bool enabled) {
  _motorJerkEnabled = enabled;
}

void Mbot::setBreakawayCompensation(bool enabled, uint8_t minimumPWM) {
  _breakawayEnabled = enabled;
  _breakawayPWM = minimumPWM > _maxPWM ? _maxPWM : minimumPWM;
}

int16_t Mbot::motorTargetPWM(uint8_t motorId) const {
  return validMotorId(motorId) ? (int16_t)_motors[motorId].target : 0;
}

int16_t Mbot::motorCommandPWM(uint8_t motorId) const {
  return validMotorId(motorId) ? (int16_t)_motors[motorId].velocity : 0;
}

bool Mbot::motorIsMoving(uint8_t motorId) const {
  return validMotorId(motorId) && fabs(_motors[motorId].velocity) > 1.0f;
}

bool Mbot::isMoving() const {
  for (uint8_t i = 0; i < MBOT_MAX_MOTORS; i++) {
    if (_motors[i].attached && fabs(_motors[i].velocity) > 1.0f) return true;
  }
  return false;
}

void Mbot::enableCommandWatchdog(uint32_t timeoutMs) {
  _watchdogTimeoutMs = timeoutMs < 100UL ? 100UL : timeoutMs;
  _watchdogEnabled = true;
  _watchdogExpired = false;
  _lastWatchdogRefreshMs = millis();
}

void Mbot::disableCommandWatchdog() {
  _watchdogEnabled = false;
}

void Mbot::refreshCommandWatchdog() {
  _lastWatchdogRefreshMs = millis();
  _watchdogExpired = false;
}

bool Mbot::commandWatchdogExpired() const {
  return _watchdogExpired;
}

void Mbot::updateWatchdog() {
  if (!_watchdogEnabled) return;

  // Watch the requested non-zero drive targets. A deliberate stop() sets
  // targets to zero, so the watchdog will not interrupt its smooth deceleration.
  // moveFor() has its own duration timer and is not treated as a streamed command.
  bool driveRequested = false;
  for (uint8_t i = 0; i < MBOT_MAX_MOTORS; i++) {
    if (_motors[i].attached && fabs(_motors[i].target) > 1.0f) {
      driveRequested = true;
      break;
    }
  }

  if (driveRequested &&
      millis() - _lastWatchdogRefreshMs > _watchdogTimeoutMs) {
    emergencyStop();
    _watchdogExpired = true;
  }
}

void Mbot::updateTimedMove() {
  if (_timedMoveActive && (int32_t)(millis() - _timedMoveStopAtMs) >= 0) {
    _timedMoveActive = false;
    stop();
  }
}

void Mbot::updateOneMotor(MotorChannel &motor, float dt) {
  // Reversals are split into two phases: decelerate to zero first, then
  // accelerate in the opposite direction. This avoids an abrupt H-bridge
  // polarity flip while the motor still has substantial commanded speed.
  bool reversing = (motor.velocity > 0.8f && motor.target < 0.0f) ||
                   (motor.velocity < -0.8f && motor.target > 0.0f);

  float effectiveTarget = reversing ? 0.0f : motor.target;
  float error = effectiveTarget - motor.velocity;
  float desiredAcceleration = error / _responseSeconds;
  desiredAcceleration = clampFloat(desiredAcceleration, -_maxDeceleration, _maxAcceleration);

  if (_motorJerkEnabled) {
    motor.acceleration = slewLimit(motor.acceleration, desiredAcceleration, _maxJerk * dt);
  } else {
    motor.acceleration = desiredAcceleration;
  }

  float nextVelocity = motor.velocity + motor.acceleration * dt;

  // Do not integrate through zero during a requested direction reversal.
  if (reversing && ((motor.velocity > 0.0f && nextVelocity <= 0.0f) ||
                    (motor.velocity < 0.0f && nextVelocity >= 0.0f))) {
    nextVelocity = 0.0f;
    motor.acceleration = 0.0f;
  } else {
    float beforeError = effectiveTarget - motor.velocity;
    float afterError = effectiveTarget - nextVelocity;
    if (beforeError == 0.0f || beforeError * afterError <= 0.0f) {
      nextVelocity = effectiveTarget;
      motor.acceleration = 0.0f;
    }
  }

  motor.velocity = clampFloat(nextVelocity, -_maxPWM, _maxPWM);
}

void Mbot::applyMotor(const MotorChannel &motor) {
  float magnitude = fabs(motor.velocity);

  if (magnitude < 0.8f) {
    if (motor.pins.pwm != MBOT_NO_PIN) analogWrite(motor.pins.pwm, 0);
    digitalWrite(motor.pins.in1, LOW);
    digitalWrite(motor.pins.in2, LOW);
    return;
  }

  bool logicalForward = motor.velocity > 0.0f;
  bool physicalForward = motor.pins.inverted ? !logicalForward : logicalForward;

  digitalWrite(motor.pins.in1, physicalForward ? HIGH : LOW);
  digitalWrite(motor.pins.in2, physicalForward ? LOW : HIGH);

  int outputPWM = (int)(clampFloat(magnitude, 0.0f, _maxPWM) + 0.5f);
  if (_breakawayEnabled && outputPWM > 0 && outputPWM < _breakawayPWM) {
    outputPWM = _breakawayPWM;
  }

  if (motor.pins.pwm != MBOT_NO_PIN) {
    analogWrite(motor.pins.pwm, outputPWM);
  } else {
    digitalWrite(motor.pins.in1, physicalForward ? HIGH : LOW);
    digitalWrite(motor.pins.in2, physicalForward ? LOW : HIGH);
  }
}

void Mbot::updateMotors() {
  uint32_t nowUs = micros();
  if (_lastMotorUpdateUs == 0) {
    _lastMotorUpdateUs = nowUs;
    return;
  }

  float dt = (nowUs - _lastMotorUpdateUs) / 1000000.0f;
  _lastMotorUpdateUs = nowUs;
  dt = clampFloat(dt, 0.001f, 0.04f);

  for (uint8_t i = 0; i < MBOT_MAX_MOTORS; i++) {
    if (!_motors[i].attached) continue;
    updateOneMotor(_motors[i], dt);
    applyMotor(_motors[i]);
  }
}

// ---------------- ULTRASONIC ATTACHMENT / SCHEDULER ----------------

bool Mbot::attachUltrasonic(uint8_t sensorId, uint8_t trigPin,
                            uint8_t echoPin, uint32_t timeoutUs,
                            uint16_t maximumRangeCm) {
  if (sensorId >= MBOT_MAX_ULTRASONIC || trigPin == echoPin) return false;

  UltrasonicChannel &s = _ultrasonic[sensorId];
  s.attached = true;
  s.trigPin = trigPin;
  s.echoPin = echoPin;
  s.timeoutUs = timeoutUs < 5000UL ? 5000UL : timeoutUs;
  s.maximumRangeCm = maximumRangeCm < 2 ? 2 : maximumRangeCm;
  s.distanceCm = -1;
  s.valid = false;
  s.updatedAtMs = 0;
  s.sampleCount = 0;
  s.historyCount = 0;
  s.historyIndex = 0;
  for (uint8_t i = 0; i < 3; i++) {
    s.history[i] = -1;
    s.historyTime[i] = 0;
  }

  if (_begun) {
    pinMode(trigPin, OUTPUT);
    pinMode(echoPin, INPUT);
    digitalWrite(trigPin, LOW);
  }
  return true;
}

void Mbot::setUltrasonicGlobalInterval(uint16_t intervalMs) {
  _ultrasonicGlobalIntervalMs = intervalMs < 60 ? 60 : intervalMs;
}

void Mbot::startNextUltrasonic() {
  if (_activeSonarId >= 0) return;

  for (uint8_t scanned = 0; scanned < MBOT_MAX_ULTRASONIC; scanned++) {
    uint8_t id = (_nextSonarId + scanned) % MBOT_MAX_ULTRASONIC;
    if (!_ultrasonic[id].attached) continue;

    _activeSonarId = (int8_t)id;
    digitalWrite(_ultrasonic[id].trigPin, LOW);
    _sonarPhaseStartUs = micros();
    _lastAnySonarTriggerUs = _sonarPhaseStartUs;
    _sonarPhase = SONAR_TRIGGER_LOW;
    _nextSonarId = (id + 1) % MBOT_MAX_ULTRASONIC;
    return;
  }
}

void Mbot::completeUltrasonic(int16_t cm, bool valid) {
  if (_activeSonarId < 0) {
    _sonarPhase = SONAR_IDLE;
    return;
  }

  UltrasonicChannel &s = _ultrasonic[(uint8_t)_activeSonarId];
  s.valid = valid;
  s.distanceCm = valid ? cm : -1;
  s.updatedAtMs = millis();
  s.sampleCount++;

  s.history[s.historyIndex] = s.distanceCm;
  s.historyTime[s.historyIndex] = s.updatedAtMs;
  s.historyIndex = (s.historyIndex + 1) % 3;
  if (s.historyCount < 3) s.historyCount++;

  _activeSonarId = -1;
  _sonarPhase = SONAR_IDLE;
}

void Mbot::updateUltrasonics() {
  if (_sonarPhase == SONAR_IDLE) {
    if ((uint32_t)(micros() - _lastAnySonarTriggerUs) >=
        (uint32_t)_ultrasonicGlobalIntervalMs * 1000UL) {
      startNextUltrasonic();
    }
    return;
  }

  if (_activeSonarId < 0) {
    _sonarPhase = SONAR_IDLE;
    return;
  }

  UltrasonicChannel &s = _ultrasonic[(uint8_t)_activeSonarId];
  uint32_t nowUs = micros();

  switch (_sonarPhase) {
    case SONAR_TRIGGER_LOW:
      if ((uint32_t)(nowUs - _sonarPhaseStartUs) >= 3UL) {
        digitalWrite(s.trigPin, HIGH);
        _sonarPhaseStartUs = nowUs;
        _sonarPhase = SONAR_TRIGGER_HIGH;
      }
      break;

    case SONAR_TRIGGER_HIGH:
      if ((uint32_t)(nowUs - _sonarPhaseStartUs) >= 10UL) {
        digitalWrite(s.trigPin, LOW);
        _sonarPhaseStartUs = nowUs;
        _sonarPhase = SONAR_WAIT_RISE;
      }
      break;

    case SONAR_WAIT_RISE:
      if (digitalRead(s.echoPin) == HIGH) {
        _echoStartUs = nowUs;
        _sonarPhase = SONAR_WAIT_FALL;
      } else if ((uint32_t)(nowUs - _sonarPhaseStartUs) >= s.timeoutUs) {
        completeUltrasonic(-1, false);
      }
      break;

    case SONAR_WAIT_FALL:
      if (digitalRead(s.echoPin) == LOW) {
        uint32_t duration = nowUs - _echoStartUs;
        int16_t cm = (int16_t)(duration * 0.0343f / 2.0f);
        if (cm >= 2 && cm <= (int16_t)s.maximumRangeCm) {
          completeUltrasonic(cm, true);
        } else {
          completeUltrasonic(-1, false);
        }
      } else if ((uint32_t)(nowUs - _echoStartUs) >= s.timeoutUs) {
        completeUltrasonic(-1, false);
      }
      break;

    default:
      _sonarPhase = SONAR_IDLE;
      _activeSonarId = -1;
      break;
  }
}

int16_t Mbot::ultrasonicCm(uint8_t sensorId) const {
  return validUltrasonicId(sensorId) && _ultrasonic[sensorId].valid
    ? _ultrasonic[sensorId].distanceCm : -1;
}

int16_t Mbot::ultrasonicMedianCm(uint8_t sensorId) const {
  if (!validUltrasonicId(sensorId)) return -1;
  const UltrasonicChannel &s = _ultrasonic[sensorId];

  int16_t values[3];
  uint8_t count = 0;
  uint32_t now = millis();

  for (uint8_t i = 0; i < s.historyCount; i++) {
    if (s.history[i] >= 0 && now - s.historyTime[i] <= 1200UL) {
      values[count++] = s.history[i];
    }
  }

  if (count < 2) return -1;
  if (count == 2) return values[0] < values[1] ? values[0] : values[1];

  if (values[0] > values[1]) { int16_t t = values[0]; values[0] = values[1]; values[1] = t; }
  if (values[1] > values[2]) { int16_t t = values[1]; values[1] = values[2]; values[2] = t; }
  if (values[0] > values[1]) { int16_t t = values[0]; values[0] = values[1]; values[1] = t; }
  return values[1];
}

bool Mbot::ultrasonicValid(uint8_t sensorId) const {
  return validUltrasonicId(sensorId) && _ultrasonic[sensorId].valid;
}

bool Mbot::ultrasonicFresh(uint8_t sensorId, uint32_t maximumAgeMs) const {
  return validUltrasonicId(sensorId) && _ultrasonic[sensorId].valid &&
    (millis() - _ultrasonic[sensorId].updatedAtMs <= maximumAgeMs);
}

bool Mbot::ultrasonicReading(uint8_t sensorId, MbotUltrasonicReading &out) const {
  if (!validUltrasonicId(sensorId)) return false;
  const UltrasonicChannel &s = _ultrasonic[sensorId];
  out.distanceCm = s.valid ? s.distanceCm : -1;
  out.valid = s.valid;
  out.updatedAtMs = s.updatedAtMs;
  out.sampleCount = s.sampleCount;
  return true;
}

// ---------------- IR SENSORS ----------------

bool Mbot::attachIR(uint8_t sensorId, uint8_t pin, bool activeLow,
                    uint16_t debounceMs, bool useInternalPullup) {
  if (sensorId >= MBOT_MAX_IR) return false;

  DigitalSensorChannel &s = _ir[sensorId];
  s.attached = true;
  s.pin = pin;
  s.activeHigh = !activeLow;
  s.usePullup = useInternalPullup;
  s.debounceMs = debounceMs;
  s.stableActive = false;
  s.candidateActive = false;
  s.candidateSinceMs = millis();

  if (_begun) pinMode(pin, useInternalPullup ? INPUT_PULLUP : INPUT);
  return true;
}

bool Mbot::irTriggered(uint8_t sensorId) const {
  return validIRId(sensorId) && _ir[sensorId].stableActive;
}

bool Mbot::setIRPolarity(uint8_t sensorId, bool activeLow) {
  if (!validIRId(sensorId)) return false;
  DigitalSensorChannel &s = _ir[sensorId];
  s.activeHigh = !activeLow;

  if (_begun) {
    pinMode(s.pin, (activeLow && s.usePullup) ? INPUT_PULLUP : INPUT);
  }
  return true;
}

// ---------------- PIR SENSORS ----------------

bool Mbot::attachPIR(uint8_t sensorId, uint8_t pin, bool activeHigh,
                     uint32_t warmupMs, uint16_t debounceMs) {
  if (sensorId >= MBOT_MAX_PIR) return false;

  PIRChannel &s = _pir[sensorId];
  s.attached = true;
  s.pin = pin;
  s.activeHigh = activeHigh;
  s.stableMotion = false;
  s.candidateMotion = false;
  s.warmupMs = warmupMs;
  s.attachedAtMs = millis();
  s.debounceMs = debounceMs;
  s.candidateSinceMs = millis();

  if (_begun) pinMode(pin, INPUT);
  return true;
}

bool Mbot::pirMotion(uint8_t sensorId) const {
  if (!validPIRId(sensorId)) return false;
  const PIRChannel &s = _pir[sensorId];
  return (millis() - s.attachedAtMs >= s.warmupMs) && s.stableMotion;
}

bool Mbot::pirReady(uint8_t sensorId) const {
  return validPIRId(sensorId) &&
    (millis() - _pir[sensorId].attachedAtMs >= _pir[sensorId].warmupMs);
}

bool Mbot::pirRawState(uint8_t sensorId) const {
  if (!validPIRId(sensorId)) return false;
  bool high = digitalRead(_pir[sensorId].pin) == HIGH;
  return _pir[sensorId].activeHigh ? high : !high;
}

// ---------------- GENERIC ANALOG SENSOR ----------------

bool Mbot::attachAnalogSensor(uint8_t sensorId, uint8_t analogPin,
                              int rawAtZero, int rawAtHundred,
                              bool inverted, uint16_t updateIntervalMs) {
  if (sensorId >= MBOT_MAX_ANALOG || rawAtZero == rawAtHundred) return false;

  AnalogChannel &s = _analog[sensorId];
  s.attached = true;
  s.pin = analogPin;
  s.rawAtZero = rawAtZero;
  s.rawAtHundred = rawAtHundred;
  s.inverted = inverted;
  s.intervalMs = updateIntervalMs < 1 ? 1 : updateIntervalMs;
  s.raw = 0;
  s.lastUpdateMs = 0;

  if (_begun) pinMode(analogPin, INPUT);
  return true;
}

int16_t Mbot::analogRaw(uint8_t sensorId) const {
  return validAnalogId(sensorId) ? _analog[sensorId].raw : -1;
}

uint8_t Mbot::analogPercent(uint8_t sensorId) const {
  if (!validAnalogId(sensorId)) return 0;
  const AnalogChannel &s = _analog[sensorId];
  float percent = 100.0f * (s.raw - s.rawAtZero) /
                  (float)(s.rawAtHundred - s.rawAtZero);
  percent = clampFloat(percent, 0.0f, 100.0f);
  if (s.inverted) percent = 100.0f - percent;
  return (uint8_t)(percent + 0.5f);
}

bool Mbot::analogSensorValid(uint8_t sensorId) const {
  return validAnalogId(sensorId);
}

// ---------------- GENERIC DIGITAL SENSOR ----------------

bool Mbot::attachDigitalSensor(uint8_t sensorId, uint8_t pin,
                               bool activeHigh, bool useInternalPullup,
                               uint16_t debounceMs) {
  if (sensorId >= MBOT_MAX_DIGITAL) return false;

  DigitalSensorChannel &s = _digital[sensorId];
  s.attached = true;
  s.pin = pin;
  s.activeHigh = activeHigh;
  s.usePullup = useInternalPullup;
  s.debounceMs = debounceMs;
  s.stableActive = false;
  s.candidateActive = false;
  s.candidateSinceMs = millis();

  if (_begun) pinMode(pin, useInternalPullup ? INPUT_PULLUP : INPUT);
  return true;
}

bool Mbot::digitalSensorActive(uint8_t sensorId) const {
  return validDigitalId(sensorId) && _digital[sensorId].stableActive;
}

bool Mbot::digitalSensorValid(uint8_t sensorId) const {
  return validDigitalId(sensorId);
}

// ---------------- SERVO CHANNELS ----------------

bool Mbot::attachServo(uint8_t servoId, uint8_t pin,
                       int minPulseUs, int maxPulseUs,
                       int minimumAngle, int maximumAngle) {
  if (servoId >= MBOT_MAX_SERVOS || minPulseUs >= maxPulseUs ||
      minimumAngle >= maximumAngle) return false;

  ServoChannel &s = _servos[servoId];
  s.pin = pin;
  s.minimumPulseUs = minPulseUs;
  s.maximumPulseUs = maxPulseUs;
  s.minimumAngle = constrain(minimumAngle, 0, 180);
  s.maximumAngle = constrain(maximumAngle, 0, 180);

  s.attached = true;
  s.moving = false;
  s.reverse = false;
  s.sweepEnabled = false;
  s.leftAngle = s.maximumAngle;
  s.centerAngle = (s.minimumAngle + s.maximumAngle) / 2;
  s.rightAngle = s.minimumAngle;

  if (_begun) {
    uint8_t result = s.device.attach(pin, minPulseUs, maxPulseUs);
    if (result == 255) {
      s.attached = false;
      return false;
    }
    s.currentAngle = s.startAngle = s.targetAngle = s.centerAngle;
    s.device.write(s.centerAngle);
  } else {
    // Pin is stored until begin() attaches the Servo object.
    s.moveStartMs = 0;
  }
  return true;
}

bool Mbot::detachServo(uint8_t servoId) {
  if (servoId >= MBOT_MAX_SERVOS || !_servos[servoId].attached) return false;
  _servos[servoId].device.detach();
  _servos[servoId].attached = false;
  _servos[servoId].moving = false;
  _servos[servoId].sweepEnabled = false;
  return true;
}

bool Mbot::isServoAttached(uint8_t servoId) const {
  return validServoId(servoId);
}

int Mbot::calibratedServoAngle(const ServoChannel &channel, int angle) const {
  int bounded = constrain(angle, channel.minimumAngle, channel.maximumAngle);
  if (channel.reverse) bounded = 180 - bounded;
  return constrain(bounded, channel.minimumAngle, channel.maximumAngle);
}

int Mbot::servoPulse(const ServoChannel &channel, float angle) const {
  angle = clampFloat(angle, 0.0f, 180.0f);
  return (int)(channel.minimumPulseUs +
    (channel.maximumPulseUs - channel.minimumPulseUs) * angle / 180.0f + 0.5f);
}

void Mbot::moveServo(uint8_t servoId, int angle) {
  if (!validServoId(servoId)) return;
  ServoChannel &s = _servos[servoId];

  s.startAngle = s.currentAngle;
  s.targetAngle = calibratedServoAngle(s, angle);

  float delta = fabs(s.targetAngle - s.startAngle);
  if (delta < 0.5f) {
    s.currentAngle = s.targetAngle;
    s.moving = false;
    s.device.writeMicroseconds(servoPulse(s, s.currentAngle));
    return;
  }

  float tv = 1.875f * delta / _servoMaxVelocity;
  float ta = sqrt(5.7735f * delta / _servoMaxAcceleration);
  float tj = pow(60.0f * delta / _servoMaxJerk, 1.0f / 3.0f);
  float duration = tv;
  if (ta > duration) duration = ta;
  if (tj > duration) duration = tj;

  s.moveDurationMs = (uint32_t)(duration * 1000.0f);
  if (s.moveDurationMs < 180UL) s.moveDurationMs = 180UL;
  s.moveStartMs = millis();
  s.lastUpdateMs = 0;
  s.moving = true;
}

void Mbot::moveServoImmediate(uint8_t servoId, int angle) {
  if (!validServoId(servoId)) return;
  ServoChannel &s = _servos[servoId];
  int target = calibratedServoAngle(s, angle);
  s.startAngle = s.currentAngle = s.targetAngle = target;
  s.moving = false;
  s.device.write(target);
}

void Mbot::setServoAngles(uint8_t servoId, int leftAngle,
                          int centerAngle, int rightAngle) {
  if (!validServoId(servoId)) return;
  ServoChannel &s = _servos[servoId];
  s.leftAngle = constrain(leftAngle, s.minimumAngle, s.maximumAngle);
  s.centerAngle = constrain(centerAngle, s.minimumAngle, s.maximumAngle);
  s.rightAngle = constrain(rightAngle, s.minimumAngle, s.maximumAngle);
}

void Mbot::servoLeft(uint8_t servoId) {
  if (validServoId(servoId)) moveServo(servoId, _servos[servoId].leftAngle);
}

void Mbot::servoRight(uint8_t servoId) {
  if (validServoId(servoId)) moveServo(servoId, _servos[servoId].rightAngle);
}

void Mbot::servoCenter(uint8_t servoId) {
  if (validServoId(servoId)) moveServo(servoId, _servos[servoId].centerAngle);
}

void Mbot::startServoSweep(uint8_t servoId, uint8_t stepDegrees, uint16_t pauseMs) {
  if (!validServoId(servoId)) return;
  ServoChannel &s = _servos[servoId];
  s.sweepEnabled = true;
  s.sweepIncreasing = true;
  s.sweepStep = stepDegrees < 1 ? 1 : stepDegrees;
  s.sweepPauseMs = pauseMs;
  s.sweepLastStepMs = millis();
  moveServo(servoId, s.rightAngle);
}

void Mbot::stopServoSweep(uint8_t servoId) {
  if (validServoId(servoId)) _servos[servoId].sweepEnabled = false;
}

void Mbot::setServoReverse(uint8_t servoId, bool reverse) {
  if (validServoId(servoId)) _servos[servoId].reverse = reverse;
}

void Mbot::setServoSCurve(bool enabled) {
  // Use the shared servo motion profile switch.
  _servoSCurveEnabled = enabled;
}

void Mbot::setServoMotionLimits(float maxVelocityDegPerSec,
                                float maxAccelerationDegPerSec2,
                                float maxJerkDegPerSec3) {
  _servoMaxVelocity = clampFloat(maxVelocityDegPerSec, 10.0f, 360.0f);
  _servoMaxAcceleration = clampFloat(maxAccelerationDegPerSec2, 20.0f, 3000.0f);
  _servoMaxJerk = clampFloat(maxJerkDegPerSec3, 100.0f, 100000.0f);
}

int16_t Mbot::servoCommandedAngle(uint8_t servoId) const {
  return validServoId(servoId) ? (int16_t)(_servos[servoId].currentAngle + 0.5f) : -1;
}

bool Mbot::servoIsMoving(uint8_t servoId) const {
  return validServoId(servoId) && _servos[servoId].moving;
}

void Mbot::updateOneServo(ServoChannel &s) {
  if (!s.attached || !s.moving) return;

  uint32_t now = millis();
  if (s.lastUpdateMs && now - s.lastUpdateMs < 20UL) return;
  s.lastUpdateMs = now;

  float u = clampFloat((now - s.moveStartMs) / (float)s.moveDurationMs, 0.0f, 1.0f);
  float u2 = u * u;
  float u3 = u2 * u;
  float u4 = u3 * u;
  float u5 = u4 * u;
  float shaped = _servoSCurveEnabled ? (10.0f * u3 - 15.0f * u4 + 6.0f * u5) : u;

  s.currentAngle = s.startAngle + (s.targetAngle - s.startAngle) * shaped;
  s.device.writeMicroseconds(servoPulse(s, s.currentAngle));

  if (u >= 1.0f) {
    s.currentAngle = s.targetAngle;
    s.device.writeMicroseconds(servoPulse(s, s.currentAngle));
    s.moving = false;
  }
}

void Mbot::updateServoSweep(ServoChannel &s) {
  // Sweep scheduler is serviced by updateServos(), where the channel index is known.
  (void)s;
}

void Mbot::updateServos() {
  for (uint8_t i = 0; i < MBOT_MAX_SERVOS; i++) {
    updateOneServo(_servos[i]);
    if (_servos[i].attached && _servos[i].sweepEnabled && !_servos[i].moving) {
      ServoChannel &s = _servos[i];
      if (millis() - s.sweepLastStepMs >= s.sweepPauseMs) {
        s.sweepLastStepMs = millis();
        int current = (int)(s.targetAngle + 0.5f);
        int next = current + (s.sweepIncreasing ? (int)s.sweepStep : -((int)s.sweepStep));
        if (next >= s.leftAngle) { next = s.leftAngle; s.sweepIncreasing = false; }
        else if (next <= s.rightAngle) { next = s.rightAngle; s.sweepIncreasing = true; }
        moveServo(i, next);
      }
    }
  }
}

// ---------------- DIGITAL SENSOR INTERNALS ----------------

void Mbot::updateDigitalChannel(DigitalSensorChannel &s) {
  if (!s.attached) return;

  bool rawActive = s.activeHigh
    ? digitalRead(s.pin) == HIGH
    : digitalRead(s.pin) == LOW;

  uint32_t now = millis();
  if (rawActive != s.candidateActive) {
    s.candidateActive = rawActive;
    s.candidateSinceMs = now;
  } else if (s.stableActive != s.candidateActive &&
             now - s.candidateSinceMs >= s.debounceMs) {
    s.stableActive = s.candidateActive;
  }
}

void Mbot::updateIR() {
  for (uint8_t i = 0; i < MBOT_MAX_IR; i++) updateDigitalChannel(_ir[i]);
}

void Mbot::updatePIR() {
  for (uint8_t i = 0; i < MBOT_MAX_PIR; i++) {
    PIRChannel &s = _pir[i];
    if (!s.attached || millis() - s.attachedAtMs < s.warmupMs) continue;

    bool rawMotion = s.activeHigh
      ? digitalRead(s.pin) == HIGH
      : digitalRead(s.pin) == LOW;

    uint32_t now = millis();
    if (rawMotion != s.candidateMotion) {
      s.candidateMotion = rawMotion;
      s.candidateSinceMs = now;
    } else if (s.stableMotion != s.candidateMotion &&
               now - s.candidateSinceMs >= s.debounceMs) {
      s.stableMotion = s.candidateMotion;
    }
  }
}

void Mbot::updateAnalog() {
  uint32_t now = millis();
  for (uint8_t i = 0; i < MBOT_MAX_ANALOG; i++) {
    AnalogChannel &s = _analog[i];
    if (!s.attached || now - s.lastUpdateMs < s.intervalMs) continue;
    s.raw = analogRead(s.pin);
    s.lastUpdateMs = now;
  }
}

// ---------------- CAPACITIES ----------------

uint8_t Mbot::motorCapacity() const { return MBOT_MAX_MOTORS; }
uint8_t Mbot::ultrasonicCapacity() const { return MBOT_MAX_ULTRASONIC; }
uint8_t Mbot::irCapacity() const { return MBOT_MAX_IR; }
uint8_t Mbot::pirCapacity() const { return MBOT_MAX_PIR; }
uint8_t Mbot::analogCapacity() const { return MBOT_MAX_ANALOG; }
uint8_t Mbot::digitalCapacity() const { return MBOT_MAX_DIGITAL; }
uint8_t Mbot::servoCapacity() const { return MBOT_MAX_SERVOS; }
