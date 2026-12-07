#ifndef DRIVE_MOTOR_H
#define DRIVE_MOTOR_H

#include "s_curve.h"
#include "hardware_timer_interrupt.h"
#include "pin_control.h"
#include "esp_rom_sys.h"
#define STEP_PULSE_US 1



typedef enum {
    motor_running,
    motor_stopped,
    not_initialized,
    motor_already_running,
    motor_already_stopped,
    motor_failed_initialization,
    motor_initialized_sucess
} motor_status;

typedef struct {
    int32_t         step_period_array[ARRAY_SIZE];

    /// @brief true = DIR pin high for this whole profile
    bool            forward;

    uint32_t        step_period_array_len; 

    int32_t         repeating_val;

    uint32_t        repeating_count;

} step_period_profile;

typedef struct {

    ISR_t                   ISR;
    
    step_period_profile     period_profile[MAX_PATH_SIZE];

    uint32_t                current_period_profile;

    uint32_t                period_profile_array_len;

    gpio_bundle             gpio_pins;

    /// @brief Bit 0: Initialized with pins, Bit 1: Initialized with Profiles, Bit 2: Intialized with ISR ,Bit 3: Running
    volatile uint8_t        status;

} motor_t;

void step_motor(void *arg);

bool End_Motion_Profile(void *arg);

motor_status start_motion(motor_t *motor);

motor_status stop_motor(motor_t *motor);

/// @brief Create a motor
/// @param pins A 2 length array of pin numbers, index 0 is the step pin, index 1 is the dir pin 
/// @return motor_t struct
motor_t create_motor(const int pins[2]);

motor_status initialized_motor_for_motion(motor_t *motor, motion_path *paths, uint32_t timer_hz);

#endif