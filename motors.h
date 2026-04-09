#ifndef MOTORS_H
#define MOTORS_H

#include "config.h"

namespace Motors {

    void init();

    // Set desired wheel speeds (m/s). Negative = reverse.
    void setTargetSpeeds(float leftMs, float rightMs);

    // Run PID + apply PWM. Call once per main-loop tick.
    void update();

    // Emergency stop: cuts PWM, pulls MOTOR_DRIVER_EN LOW.
    void emergencyStop();
    bool isEmergencyStopped();
    void resume();                   // re-enable after e-stop

    // Telemetry
    float getLeftPWM();
    float getRightPWM();
}

#endif // MOTORS_H
