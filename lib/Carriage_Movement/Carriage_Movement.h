#ifndef CARRIAGE_MOVEMENT_H
#define CARRIAGE_MOVEMENT_H

#include "drive_motor.h"
#include "Carriage_Homing_Sequence.h"


/// @brief Carriage Pins, Index 0: Step pin, Index 1: Dir Pin
const int *carriage_pins = {1,0};

const int *limit_switch_pins = {2,3};

typedef enum {
    MOTION_PAIR_NUM_TO_HIGH,
    STEP_COUNTS_TOO_LARGE,
    PATH_CREATED
} carriage_path_creation;

typedef struct {
    /// @brief The max steps the motor can travel, this is defined by the homing sequence
    uint32_t max_step_position;

    /// @brief The current motor step position, this is updated after a motion path is completed, if a motion path is stopped mid way it must rehome
    uint32_t current_step_position;

    /// @brief The Carriage Motor
    motor_t motor;

    /// @brief The Carriage Motor Motion Path
    motion_path motion_path;

    /// @brief Bit 0: Initialized with motion path: 1, Initialized without motion path: 0. Bit 1: Motion Path Creation Success. Bit 2: Motor Drive Initialization Success
    uint8_t status;
} Carriage_Motor;

/// @brief A velocity and step pair used to make a motion profile
typedef struct {
    float velocity;
    uint32_t steps;
} motion_pair;

/// @brief Create a motion path for the carriage motor, a warpper for the create_motion_path function in s_curve allow it to return a motion path
/// @param motions An array of motion pairs to define how the motor should move
/// @param motion_num Number of motion pairs in the array
/// @return Returns errors depending on different invalid states
carriage_path_creation create_carriage_motion_path(Carriage_Motor *carriage, motion_pair motions[], uint32_t motion_num);

/// @brief Creates a fully initialized Carriage Struct with an initialized motor, motor_ISR, converted motion path
/// @param motions The motion_pairs to be initialized with
/// @param motion_num Number of motion pairs to initialize with, if this is 0 it will skip initializing the motion path
/// @return The Carriage_Motor_Struct
Carriage_Motor initialize_carriage(motion_pair motions[], uint32_t motion_num);

motor_status inline start_carriage_motion_path(Carriage_Motor *carriage);

motor_status inline stop_carriage_motion_path(Carriage_Motor *carriage);

#endif