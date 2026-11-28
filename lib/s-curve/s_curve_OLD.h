#ifndef S_CURVE_OLD_H
#define S_CURVE_OLD_H

#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include "esp_err.h"
#include <string.h>

#define MAX_ARRAY_SIZE_BYTE 4000
#define ARRAY_ELEMENT_BIT_SIZE 32

///The max size a curve array can be
#define MAX_ARRAY_LENGTH (MAX_ARRAY_SIZE_BYTE*8)/ARRAY_ELEMENT_BIT_SIZE

#define MAX_SEQUENCE_LENGTH 10

typedef struct {
    /// @brief The sequence of velocity profiles
    velocity_profile    **sequence;
    /// @brief The current sequence index
    uint8_t             sequence_index;

    /// @brief The number of profiles in the sequence
    uint8_t             number_of_profiles;
} velocity_path;


typedef struct {
    float v_set;
    uint32_t step_count; 
} velocity_set;


typedef struct {
    /// @brief t
    float jerk_end_step_count;
    /// @brief c
    float velocity_before_dejerk_starts;
    /// @brief p_maxAccel
    float velocity_at_max_accel_start;
    /// @brief x_0
    float dejerk_start_step_count;
    /// @brief k
    float max_velocity_reached_step;
} curve_variables;

typedef struct {
    //Control Parameters
    float v_set;
    float v_init;
    float a_max;
    float a_init;
    float jerk;

    float a_lim; //The actual maximum acceleration that will be reached

    //Motion Distance Parameters
    uint32_t step_count;
    uint32_t accel_end_step;


    //Curve Arrays
    int32_t *accel_curve_step_period;
    float *accel_curve_velocity;
    int32_t v_max_step_period;

    //Computation Assistant struct
    curve_variables var;
} velocity_profile;


void convert_velocity_to_step_period(velocity_profile *profile, uint32_t timer_hz);

velocity_path* create_velocity_sequence(velocity_set speeds[], uint8_t speed_count, float a_max, float jerk, float v_init);


#endif