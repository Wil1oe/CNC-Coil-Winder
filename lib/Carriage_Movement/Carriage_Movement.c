#include "Carriage_Movement.h"

#define CARRIAGE_RUNNING_BIT        (1u << 3)
#define CARRIAGE_POSITION_LOST_BIT  (1u << 4)

/// @brief Motor status bit 3 is cleared by the motor ISR when the whole path has finished
static bool motor_is_running(Carriage_Motor *carriage){
    return (carriage->motor.status >> 3) & 1u;
}

/// @brief If a path was running and the motor has finished it, move current_step_position to the path's end
/// @return true if no path is running
static bool update_carriage_position(Carriage_Motor *carriage){
    if(!(carriage->status & CARRIAGE_RUNNING_BIT)) return true;
    if(motor_is_running(carriage)) return false;

    carriage->current_step_position = carriage->path_end_position;
    carriage->status &= ~CARRIAGE_RUNNING_BIT;
    return true;
}

/// @brief Create a motion path for the carriage motor, a warpper for the create_motion_path function in s_curve allow it to return a motion path
/// @param motions An array of motion pairs to define how the motor should move
/// @param motion_num Number of motion pairs in the array
/// @return Returns errors depending on different invalid states
carriage_path_creation create_carriage_motion_path(Carriage_Motor *carriage, motion_set motions[], uint32_t motion_num){
    if(!update_carriage_position(carriage)) return CARRIAGE_BUSY;
    if(carriage->status & CARRIAGE_POSITION_LOST_BIT) return CARRIAGE_NOT_HOMED;
    if(motion_num > MAX_PATH_SIZE) return MOTION_PAIR_NUM_TO_HIGH;

    //Walk the path and make sure the carriage never leaves 0..max_step_position
    //Positive v_set = forward (DIR high). Flip the sign here if forward turns out to be toward HOME
    int64_t position = carriage->current_step_position;
    for(uint32_t i = 0; i < motion_num; i++){
        position += (motions[i].v_set >= 0.0f) ? (int64_t) motions[i].step_count : -(int64_t) motions[i].step_count;
        if(position < 0 || position > (int64_t) carriage->max_step_position) return STEP_COUNTS_TOO_LARGE;
    }

    create_motion_path(&(carriage->motion_path), motions, motion_num);
    carriage->path_end_position = (uint32_t) position;

    return PATH_CREATED;
}

carriage_path_creation load_carriage_motion_path(Carriage_Motor *carriage, motion_set motions[], uint32_t motion_num){
    carriage->status &= ~((1u << 1) | (1u << 2));

    carriage_path_creation result = create_carriage_motion_path(carriage, motions, motion_num);
    if(result != PATH_CREATED) return result;
    carriage->status |= (1u << 1);

    if(initialized_motor_for_motion(&(carriage->motor), &(carriage->motion_path), TIMER_HZ) != motor_initialized_sucess){
        return CARRIAGE_MOTOR_INIT_FAILED;
    }
    carriage->status |= (1u << 2);

    return PATH_CREATED;
}

bool rehome_carriage(Carriage_Motor *carriage){
    if(!update_carriage_position(carriage)) return false;      //don't home while a path is running

    carriage->status |= CARRIAGE_POSITION_LOST_BIT;
    carriage->current_step_position = 0;

    carriage->max_step_position = home_carraige(carriage->motor.gpio_pins, carriage->limit_switches);
    if(carriage->max_step_position == 0) return false;          //homing failed, position still unknown

    carriage->status &= ~CARRIAGE_POSITION_LOST_BIT;
    return true;
}

/// @brief Fully initialize a Carriage in place: motor, homing, motion path, motor ISR
/// @param carriage Must be static or global and only initialized once: the timer ISR keeps a pointer into it
/// @param motions The motion sets to be initialized with
/// @param motion_num Number of motion sets, if this is 0 it will skip initializing the motion path
void initialize_carriage(Carriage_Motor *carriage, motion_set motions[], uint32_t motion_num){

    carriage->current_step_position = 0;
    carriage->path_end_position = 0;
    carriage->max_step_position = 0;
    carriage->status = CARRIAGE_POSITION_LOST_BIT;     //not homed yet

    carriage->motor = create_motor(carriage_pins);
    carriage->limit_switches = init_gpio_bundle(limit_switch_pins, 2, INPUT, PULLUP);
    if(!(carriage->motor.gpio_pins.status & 1u) || !(carriage->limit_switches.status & 1u)) return;

    if(!rehome_carriage(carriage)) return;              //homing failed, don't move

    if(motion_num != 0){
        carriage->status |= 1u;
        load_carriage_motion_path(carriage, motions, motion_num);
    }
}

bool carriage_motion_finished(Carriage_Motor *carriage){
    return update_carriage_position(carriage);
}

motor_status start_carriage_motion_path(Carriage_Motor *carriage){
    if(!update_carriage_position(carriage)) return motor_already_running;
    if(carriage->status & CARRIAGE_POSITION_LOST_BIT) return not_initialized;

    motor_status result = start_motion(&(carriage->motor));
    if(result == motor_running) carriage->status |= CARRIAGE_RUNNING_BIT;

    return result;
}

motor_status stop_carriage_motion_path(Carriage_Motor *carriage){
    if(update_carriage_position(carriage)) return motor_already_stopped;   //already finished, position is known

    motor_status result = stop_motor(&(carriage->motor));
    if(result == motor_already_stopped){
        //The path finished between the check above and the stop: position is still known
        update_carriage_position(carriage);
        return result;
    }

    //Stopped mid path: we don't know how far it got
    carriage->status &= ~CARRIAGE_RUNNING_BIT;
    carriage->status |= CARRIAGE_POSITION_LOST_BIT;
    return result;
}
