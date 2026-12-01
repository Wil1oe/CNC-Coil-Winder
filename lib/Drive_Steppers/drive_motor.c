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

/*======================================================*/
/*ISR Function                                          */
/*======================================================*/

void step_motor(uint32_t alarm_value, void *arg){
    
    (void) alarm_value;

    motor_t *motor = (motor_t*) arg; 
    step_period_profile *current_profile = &(motor->period_profile[motor->current_period_profile]);

    int32_t current_period = current_profile->step_period_array[current_profile->current_period];

    if(current_period >= 0){
        write_pin(motor->gpio_pins.pin2_mask, WRITE_HIGH);
    }else{
        write_pin(motor->gpio_pins.pin2_mask, WRITE_LOW);
    }

    write_pin(motor->gpio_pins.pin1_mask, WRITE_HIGH);

    esp_rom_delay_us(STEP_PULSE_US);

    write_pin(motor->gpio_pins.pin1_mask, WRITE_LOW);
}

void End_Motion_Profile(void *arg){
    motor_t *motor = (motor_t*) arg;

    motor->current_period_profile++;
    if(motor->current_period_profile < motor->period_profile_array_len){
        esp_err_t err = create_motor_ISR(motor);
        if(err == ESP_OK) start_motion(motor);
    }
}

/*======================================================*/
/*Create Motor ISR                                      */
/*======================================================*/

static esp_err_t create_motor_ISR(motor_t *motor){

    step_period_profile *current_profile = &(motor->period_profile[motor->current_period_profile]);
    return create_timer_ISR(&(motor->ISR), step_motor, motor, End_Motion_Profile, motor, current_profile->step_period_array, current_profile->step_period_array_len, current_profile->repeating_val, current_profile->repeating_count);
}

/*======================================================*/
/*Convert Motion Path to Step Period Profiles           */
/*======================================================*/

static void convert_velocity_profile(velocity_profile *profile, step_period_profile *period_profile, uint32_t timer_hz){
    uint32_t array_lenth = profile->accel_end_step;

    float timer_hzf = (float) timer_hz;

    for (uint32_t i = 0; i < array_lenth; i++){
        float periodf = (timer_hzf / profile->accel_velocity[i]);

        period_profile->step_period_array[i] = (periodf >= (float) INT32_MAX) ? INT32_MAX : (periodf <= (float) INT32_MIN) ? INT32_MIN : (int32_t) lround(periodf);
    }
    period_profile->step_period_array_len = array_lenth;

    period_profile->repeating_count = (profile->step_count > profile->accel_end_step) ? profile->step_count - profile->accel_end_step : 0;

    period_profile->repeating_val = (int32_t)lround(timer_hzf / profile->v_set);

    period_profile->current_period = 0;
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
/*Start Motor ISR                                       */
/*======================================================*/

motor_status start_motion(motor_t *motor){
    if(!motor_initialized(motor->status)) return not_initialized;
    if(check_status_bit(motor->status,3)) return motor_already_running;
    motor->status |= (1u << 3);
    start_ISR_timer(&(motor->ISR));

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
/// @param dir_pin The direction pin of the driver
/// @param step_pin The step pin of the driver
/// @return Returns the motor struct by value
motor_t create_motor(const int *pins){
    if(sizeof(pins) / sizeof(pins[0]) < 2){
        motor_t motor = {
            .status = 0
        };
        return motor;
    }
    motor_t motor = {
        .gpio_pins = init_gpio_bundle(pins, 2, OUTPUT, NONE),
        .status = 0
    };
    motor.status |= 1u;
    return motor;
}

motor_status initialized_motor_for_motion(motor_t *motor, motion_path *paths, uint32_t timer_hz){
    convert_Motion_Path(motor, paths, timer_hz);
    motor->status |= (1u << 1);

    esp_err_t err = create_motor_ISR(motor);
    if(err != ESP_OK) return motor_failed_initialization;
    motor->status |= (1u << 2);

    return motor_initialized_sucess;
}