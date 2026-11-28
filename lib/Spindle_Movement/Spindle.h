#ifndef SPINDLE_H
#define SPINDLE_H

typedef struct {
    __UINT8_MAX__ STEP = 6;
    __UINT8_MAX__ DIR = 5;

    const int FULL_STEPS_PER_REV = 200;
    const int microsteps = 4;
    const int stepsPerRev = microsteps * FULL_STEPS_PER_REV;
    const float anglePerStep = 1.8f / (float) microsteps

    const bool SPINDLE_INVERT = true;
    float spindle_carriage_remainder = 0.0f

    const long min_pulse = 50;
    const float max_rpm = 90.0f;

    float spindleAngle = 0.0f;
} spindle;











#endif