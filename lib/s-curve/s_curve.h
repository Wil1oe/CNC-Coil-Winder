#ifndef S_CURVE_H
#define S_CURVE_H

#define JERK 50.0f
#define MAX_ACCEL 100.0f
#define MAX_VEL 800.0f
#define MIN_INIT_VEL 100.0f
#define BASE_INIT_ACCEL 0.0f

#define MAX_JERK_END_STEP ((MAX_ACCEL - BASE_INIT_ACCEL)/JERK)
#define VEL_BEFORE_DEJERK (MAX_VEL - ((MAX_ACCEL * MAX_ACCEL)/(2.0f*JERK)))
#define VEL_MAX_ACCEL_START ((MIN_INIT_VEL + (BASE_INIT_ACCEL*MAX_JERK_END_STEP) + (0.5f * JERK * MAX_JERK_END_STEP * MAX_JERK_END_STEP)))
#define DEJERK_START ((VEL_BEFORE_DEJERK + ((VEL_BEFORE_DEJERK - VEL_MAX_ACCEL_START)/ MAX_ACCEL)))
#define ACCEL_END_STEP ((MAX_ACCEL / JERK) + DEJERK_START)

#define ARRAY_SIZE ((uint32_t) (ACCEL_END_STEP + 0.5f))

#define MAX_PATH_SIZE 10

#include <stdlib.h>
#include <stdint.h>
#include <math.h>
#include "esp_err.h"

/*==============================*/
/*GIVEN                         */
/*#define JERK 50.0             */
/*#define MAX_ACCEL 100.0       */
/*#define MAX_VEL 800.0         */
/*#define MIN_INIT_VEL 100.0    */
/*#define BASE_INIT_ACCEL 0.0   */
/*ARRAY_SIZE = 81               */

typedef struct {
    float jerk_end_step;
    float velocity_before_dejerk_starts;
    float velocity_at_max_accel_starts;
    float dejerk_start_step;
    float max_velocity_step; 
    float a_lim;
} calculation_variables;

typedef struct {
    /// @brief The velocity the profile will go to
    float v_set;
    /// @brief The velocity the profile will begin at
    float v_init;
    /// @brief The acceleration the profile will begin at
    float a_init;

    /// @brief The number of steps the profile will go for
    uint32_t step_count;

    /// @brief The step number where the velocity becomes constant
    uint32_t accel_end_step;

    /// @brief The step period values for the acceleration curve
    int32_t accel_step_period[ARRAY_SIZE];

    /// @brief The velocity's for the acceleration curve
    float accel_velocity[ARRAY_SIZE];

    /// @brief The step period for the set velocity
    int32_t v_set_step_period;

    /// @brief Calculation variables
    calculation_variables var;

} velocity_profile;


typedef struct {
    velocity_profile path[MAX_PATH_SIZE];

    uint32_t current_profile_number;

    uint32_t number_of_profiles;
} motion_path;

typedef struct {
    float v_set;
    uint32_t step_count;
} motion_set;

void create_motion_path(motion_path *path, motion_set motions[], uint32_t number_of_motions);

#endif