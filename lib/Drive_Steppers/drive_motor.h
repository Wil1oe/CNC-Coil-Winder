#ifndef DRIVE_MOTOR_H
#define DRIVE_MOTOR_H

#include "s_curve.h"
#include "hardware_timer_interrupt.h"
#define STEP_PULSE_US 1


typedef enum {
    motor_running,
    motor_stopped,
    not_initialized,
    motor_already_running,
    motor_already_stopped,
    motor_failed_initialization
} motor_status;

typedef struct {
    int32_t         step_period_array[ARRAY_SIZE];

    uint32_t        current_period;

    uint32_t        step_period_array_len; 

    int32_t         repeating_val;

    uint32_t        repeating_count;

} step_period_profile;

typedef struct {

    ISR_t                   ISR;
    
    step_period_profile     period_profile[MAX_PATH_SIZE];

    uint32_t                current_period_profile;

    uint32_t                period_profile_array_len;

    uint32_t                dir_pin;

    uint32_t                step_pin;

    /// @brief Bit 0: Initialized with pins, Bit 1: Initialized with Profiles, Bit 2: Intialized with ISR ,Bit 3: Running
    uint8_t                 status;

} motor_t;

void step_motor(uint32_t alarm_value, void *arg);

void End_Motion_Profile(void *arg);

motor_status start_motion(motor_t *motor);

motor_status stop_motor(motor_t *motor);

motor_t create_motor(uint32_t dir_pin, uint32_t step_pin);

motor_status initialized_motor_for_motion(motor_t *motor, motion_path *paths, uint32_t timer_hz);

#endif