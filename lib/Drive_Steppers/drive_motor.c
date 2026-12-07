#include "drive_motor.h"

/*======================================================*/
/*Helper Functions                                      */
/*======================================================*/

/// @brief Returns true if the desired bit in status is 1
/// @param status The status uint_8
/// @param bit The bit to check, Bit 0: Initialized with pins, Bit 1: Initialized with Profiles, Bit 2: Intialized with ISR ,Bit 3: Running
/// @return true or false if the bit is 1
static bool check_status_bit(uint8_t status, uint8_t bit){
    return ((status >> bit) & (1u));
}

static bool motor_initialized(uint8_t status){
    return (check_status_bit(status,0) & check_status_bit(status, 1) & check_status_bit(status, 2));
}

/// @brief Set the DIR pin for a profile and hand its periods to the ISR
/// @return false if the profile has no steps
static bool IRAM_ATTR load_profile(motor_t *motor, uint32_t index){
    step_period_profile *profile = &(motor->period_profile[index]);

    write_pin(motor->gpio_pins.pin2_mask, profile->forward ? WRITE_HIGH : WRITE_LOW);

    return ISR_load_segment(&(motor->ISR), profile->step_period_array, profile->step_period_array_len, profile->repeating_val, profile->repeating_count);
}

/*======================================================*/
/*ISR Functions                                         */
/*======================================================*/

/// @brief One step pulse. DIR is already set by load_profile
void IRAM_ATTR step_motor(void *arg){
    motor_t *motor = (motor_t*) arg;

    write_pin(motor->gpio_pins.pin1_mask, WRITE_HIGH);
    esp_rom_delay_us(STEP_PULSE_US);
    write_pin(motor->gpio_pins.pin1_mask, WRITE_LOW);
}

/// @brief Runs in the ISR when a profile ends. Loads the next profile into the SAME timer
/// @return true if another profile was loaded, false when the whole path is finished
bool IRAM_ATTR End_Motion_Profile(void *arg){
    motor_t *motor = (motor_t*) arg;

    while(++motor->current_period_profile < motor->period_profile_array_len){
        if(load_profile(motor, motor->current_period_profile)) return true;   //skips empty profiles
    }

    motor->status &= ~(1u << 3);    //path finished, motor no longer running
    return false;
}

/*======================================================*/
/*Convert Motion Path to Step Period Profiles           */
/*======================================================*/

static void convert_velocity_profile(velocity_profile *profile, step_period_profile *period_profile, uint32_t timer_hz){
    uint32_t array_length = profile->accel_end_step;
    float timer_hzf = (float) timer_hz;

    //Velocities are always >= MIN_INIT_VEL > 0 (s_curve clamps them), so no divide by zero or overflow
    for (uint32_t i = 0; i < array_length; i++){
        period_profile->step_period_array[i] = (int32_t) lroundf(timer_hzf / profile->accel_velocity[i]);
    }
    period_profile->step_period_array_len = array_length;

    period_profile->repeating_count = (profile->step_count > array_length) ? profile->step_count - array_length : 0;

    period_profile->repeating_val = (int32_t) lroundf(timer_hzf / fabsf(profile->v_set));

    period_profile->forward = (profile->v_set >= 0.0f);
}

static void convert_Motion_Path(motor_t *motor, motion_path *motion_path, uint32_t timer_hz){
    uint32_t number_of_profiles = motion_path->number_of_profiles;

    for(uint32_t i = 0; i < number_of_profiles; i++){
        convert_velocity_profile(&(motion_path->path[i]), &(motor->period_profile[i]), timer_hz);
    }

    motor->period_profile_array_len = number_of_profiles;
    motor->current_period_profile = 0;
}

/*======================================================*/
/*Start / Stop Motor                                    */
/*======================================================*/

motor_status start_motion(motor_t *motor){
    if(!motor_initialized(motor->status)) return not_initialized;
    if(check_status_bit(motor->status,3)) return motor_already_running;

    motor->status |= (1u << 3);
    if(start_ISR_timer(&(motor->ISR)) != ESP_OK){
        motor->status &= ~(1u << 3);
        return motor_failed_initialization;
    }

    return motor_running;
}

motor_status stop_motor(motor_t *motor){
    if(!check_status_bit(motor->status, 3)) return motor_already_stopped;
    Stop_ISR_Timer(&(motor->ISR));
    motor->status &= ~(1u << 3);
    return motor_stopped;
}

/*======================================================*/
/*Create Motor                                          */
/*======================================================*/

/// @brief Creates a motor struct with its pins
/// @return Returns the motor struct by value (safe: no timer exists yet)
motor_t create_motor(const int pins[2]){
    motor_t motor = { .gpio_pins = init_gpio_bundle(pins, 2, OUTPUT, NONE), .status = 0 };
    if (motor.gpio_pins.status & 1u) motor.status |= 1u;
    return motor;
}

/// @brief Load a motion path. Creates the timer the first time only, so it can be called again for a new path
motor_status initialized_motor_for_motion(motor_t *motor, motion_path *paths, uint32_t timer_hz){
    if(!check_status_bit(motor->status, 0)) return not_initialized;
    if(check_status_bit(motor->status, 3)) return motor_already_running;

    convert_Motion_Path(motor, paths, timer_hz);
    motor->status |= (1u << 1);

    if(!check_status_bit(motor->status, 2)){
        esp_err_t err = create_timer_ISR(&(motor->ISR), step_motor, motor, End_Motion_Profile, motor);
        if(err != ESP_OK) return motor_failed_initialization;
        motor->status |= (1u << 2);
    }

    //Load the first profile that has steps
    while(motor->current_period_profile < motor->period_profile_array_len){
        if(load_profile(motor, motor->current_period_profile)) return motor_initialized_sucess;
        motor->current_period_profile++;
    }
    return motor_failed_initialization;    //every profile was empty
}
