#include "motors.h"
#include "sensors.h"
#include <PID_v1.h>

// ── PID variables (PID_v1 uses double on AVR = float) ──────

static double _leftSetpoint  = 0, _leftInput  = 0, _leftOutput  = 0;
static double _rightSetpoint = 0, _rightInput = 0, _rightOutput = 0;

static PID _pidLeft (&_leftInput,  &_leftOutput,  &_leftSetpoint,
                      PID_KP, PID_KI, PID_KD, DIRECT);
static PID _pidRight(&_rightInput, &_rightOutput, &_rightSetpoint,
                      PID_KP, PID_KI, PID_KD, DIRECT);

static bool _estop = false;

// Track desired direction (PID works on absolute speed)
static int8_t _leftDir  = 1;   // 1 = forward, -1 = reverse
static int8_t _rightDir = 1;

// ── Low-level motor drive ──────────────────────────────────

static void driveMotor(uint8_t enPin, uint8_t in1, uint8_t in2,
                       uint8_t pwm, bool forward) {
    if (forward) {
        digitalWrite(in1, HIGH);
        digitalWrite(in2, LOW);
    } else {
        digitalWrite(in1, LOW);
        digitalWrite(in2, HIGH);
    }
    analogWrite(enPin, pwm);
}

static void stopMotors() {
    analogWrite(MOTOR_LEFT_EN,  0);
    analogWrite(MOTOR_RIGHT_EN, 0);
    digitalWrite(MOTOR_LEFT_IN1,  LOW);
    digitalWrite(MOTOR_LEFT_IN2,  LOW);
    digitalWrite(MOTOR_RIGHT_IN1, LOW);
    digitalWrite(MOTOR_RIGHT_IN2, LOW);
}

// ── Init ───────────────────────────────────────────────────

void Motors::init() {
    pinMode(MOTOR_LEFT_EN,   OUTPUT);
    pinMode(MOTOR_LEFT_IN1,  OUTPUT);
    pinMode(MOTOR_LEFT_IN2,  OUTPUT);
    pinMode(MOTOR_RIGHT_EN,  OUTPUT);
    pinMode(MOTOR_RIGHT_IN1, OUTPUT);
    pinMode(MOTOR_RIGHT_IN2, OUTPUT);
    pinMode(MOTOR_DRIVER_EN, OUTPUT);

    stopMotors();
    digitalWrite(MOTOR_DRIVER_EN, HIGH);   // enable driver

    _pidLeft.SetMode(AUTOMATIC);
    _pidLeft.SetOutputLimits(PID_OUTPUT_MIN, PID_OUTPUT_MAX);
    _pidLeft.SetSampleTime(1000 / LOOP_HZ);

    _pidRight.SetMode(AUTOMATIC);
    _pidRight.SetOutputLimits(PID_OUTPUT_MIN, PID_OUTPUT_MAX);
    _pidRight.SetSampleTime(1000 / LOOP_HZ);

    _estop = false;
}

// ── Set target speeds ──────────────────────────────────────

void Motors::setTargetSpeeds(float leftMs, float rightMs) {
    // Enforce 4.5 km/h software limit
    leftMs  = constrain(leftMs,  -MAX_SPEED_MS, MAX_SPEED_MS);
    rightMs = constrain(rightMs, -MAX_SPEED_MS, MAX_SPEED_MS);

    _leftDir  = (leftMs  >= 0) ? 1 : -1;
    _rightDir = (rightMs >= 0) ? 1 : -1;

    _leftSetpoint  = fabs(leftMs);
    _rightSetpoint = fabs(rightMs);
}

// ── PID update + PWM output ────────────────────────────────

void Motors::update() {
    if (_estop) return;                    // motors are already off

    // Measured speeds from encoders (absolute value for PID)
    const EncoderData &enc = Sensors::encoders();
    _leftInput  = fabs(enc.leftSpeed);
    _rightInput = fabs(enc.rightSpeed);

    _pidLeft.Compute();
    _pidRight.Compute();

    driveMotor(MOTOR_LEFT_EN,  MOTOR_LEFT_IN1,  MOTOR_LEFT_IN2,
               (uint8_t)_leftOutput,  _leftDir > 0);
    driveMotor(MOTOR_RIGHT_EN, MOTOR_RIGHT_IN1, MOTOR_RIGHT_IN2,
               (uint8_t)_rightOutput, _rightDir > 0);
}

// ── Emergency stop ─────────────────────────────────────────

void Motors::emergencyStop() {
    stopMotors();
    digitalWrite(MOTOR_DRIVER_EN, LOW);    // disable H-bridge
    _pidLeft.SetMode(MANUAL);
    _pidRight.SetMode(MANUAL);
    _leftOutput = _rightOutput = 0;
    _estop = true;
}

bool Motors::isEmergencyStopped() { return _estop; }

void Motors::resume() {
    if (!_estop) return;
    _estop = false;
    digitalWrite(MOTOR_DRIVER_EN, HIGH);
    _pidLeft.SetMode(AUTOMATIC);
    _pidRight.SetMode(AUTOMATIC);
}

// ── Telemetry ──────────────────────────────────────────────

float Motors::getLeftPWM()  { return (float)_leftOutput; }
float Motors::getRightPWM() { return (float)_rightOutput; }
