#ifndef DRIVE_MOTORS_OLD_H
#define DRIVE_MOTORS_OLD_H

#include "pin_control.h"
#include "s_curve.h"
#include "hardware_timer_interrupt.h"

#define STEP_PULSE_US 1

typedef struct {
    /// @brief The direction pin the stepper motor uses
    uint32_t        dir_pin;

    /// @brief The step pin the stepper motor uses
    uint32_t        step_pin;
} pins;


//Clear the float array once the step period array is generated


typedef struct {
    /// @brief The velocity path of the motor
    velocity_path   *path;

    /// @brief The ISR the motor uses
    ISR_t           *ISR;

    /// @brief The pins used by the motor
    pins            pins;

} motor_t;

#endif