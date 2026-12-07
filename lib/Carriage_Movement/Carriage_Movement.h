#ifndef CARRIAGE_MOVEMENT_H
#define CARRIAGE_MOVEMENT_H

#include "drive_motor.h"
#include "Carriage_Homing_Sequence.h"
#include "esp_rom_sys.h"


/*=================================*/
/* TYPICAL USE
static Carriage_Motor carriage;

initialize_carriage(&carriage, first_path, n);         // homes, loads first path
start_carriage_motion_path(&carriage);
while(!carriage_motion_finished(&carriage)) { vTaskDelay(1); }

if(load_carriage_motion_path(&carriage, next_path, m) == PATH_CREATED)   // checked from the real position
    start_carriage_motion_path(&carriage);

if(stop_carriage_motion_path(&carriage) == motor_stopped)   // stopped partway through
    rehome_carriage(&carriage);                             // required before moving again
*/

/// @brief Carriage Pins, Index 0: Step pin, Index 1: Dir Pin
static const int carriage_pins[2] = {1,0};

static const int limit_switch_pins[2] = {2,3};

typedef enum {
    MOTION_PAIR_NUM_TO_HIGH,
    STEP_COUNTS_TOO_LARGE,
    PATH_CREATED,
    /// @brief The carriage is not homed, or was stopped mid path, call rehome_carriage first
    CARRIAGE_NOT_HOMED,
    /// @brief A motion path is still running
    CARRIAGE_BUSY,
    /// @brief The path was valid but the motor could not be loaded with it
    CARRIAGE_MOTOR_INIT_FAILED
} carriage_path_creation;

typedef struct {
    /// @brief The max steps the motor can travel, this is defined by the homing sequence
    uint32_t max_step_position;

    /// @brief The current motor step position, this is updated after a motion path is completed, if a motion path is stopped mid way it must rehome
    uint32_t current_step_position;

    /// @brief Where the carriage will be when the loaded motion path finishes
    uint32_t path_end_position;

    /// @brief The Carriage Motor
    motor_t motor;

    /// @brief The limit switch bundle, kept so the carriage can rehome without making a new bundle
    gpio_bundle limit_switches;

    /// @brief The Carriage Motor Motion Path
    motion_path motion_path;

    /// @brief Bit 0: Initialized with motion path: 1, Initialized without motion path: 0. Bit 1: Motion Path Creation Success. Bit 2: Motor Drive Initialization Success.
    ///        Bit 3: Motion path running. Bit 4: Position unknown (not homed, or stopped mid path), must rehome
    uint8_t status;
} Carriage_Motor;


/// @brief Create a motion path for the carriage motor, a warpper for the create_motion_path function in s_curve allow it to return a motion path
/// @param motions An array of motion pairs to define how the motor should move
/// @param motion_num Number of motion pairs in the array
/// @return Returns errors depending on different invalid states
carriage_path_creation create_carriage_motion_path(Carriage_Motor *carriage, motion_set motions[], uint32_t motion_num);

/// @brief Create a motion path and load it into the motor, ready for start_carriage_motion_path
/// @param motions An array of motion sets to define how the motor should move
/// @param motion_num Number of motion sets in the array
/// @return PATH_CREATED on success, otherwise the reason it failed
carriage_path_creation load_carriage_motion_path(Carriage_Motor *carriage, motion_set motions[], uint32_t motion_num);

/// @brief Creates a fully initialized Carriage Struct with an initialized motor, motor_ISR, converted motion path
/// @param carriage The carriage struct, must be static or global and only initialized once: the timer ISR keeps a pointer into it
/// @param motions The motion_pairs to be initialized with
/// @param motion_num Number of motion pairs to initialize with, if this is 0 it will skip initializing the motion path
void initialize_carriage(Carriage_Motor *carriage, motion_set motions[], uint32_t motion_num);

/// @brief Run the homing sequence again, needed after a motion path is stopped mid way
/// @return true if homing succeeded
bool rehome_carriage(Carriage_Motor *carriage);

/// @brief Check if the running motion path has finished, updates current_step_position when it has
/// @return true if no motion path is running
bool carriage_motion_finished(Carriage_Motor *carriage);

motor_status start_carriage_motion_path(Carriage_Motor *carriage);

/// @brief Stop the motion path, if it was stopped mid way the carriage must be rehomed before it moves again
motor_status stop_carriage_motion_path(Carriage_Motor *carriage);

#endif
