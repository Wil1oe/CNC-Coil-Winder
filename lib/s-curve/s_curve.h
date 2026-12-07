#ifndef S_CURVE_H
#define S_CURVE_H

/* Edit these: integer tuning values */
#define JERK_INT          50
#define MAX_ACCEL_INT     100
#define MAX_VEL_INT       800
#define MIN_INIT_VEL_INT  100

/* Float versions used by the maths in s_curve.c */
#define JERK            ((float) JERK_INT)
#define MAX_ACCEL       ((float) MAX_ACCEL_INT)
#define MAX_VEL         ((float) MAX_VEL_INT)
#define MIN_INIT_VEL    ((float) MIN_INIT_VEL_INT)
#define BASE_INIT_ACCEL 0.0f    // ARRAY_SIZE formula below assumes this is 0

/* Integer ceiling division: CEIL_DIV(7, 2) = 4 */
#define CEIL_DIV(a, b)  (((a) + (b) - 1) / (b))

/* Longest ramp = A/J + (Vmax - Vmin)/A, each part rounded up, +1 margin for the ceil() in the fill loop */
#define ARRAY_SIZE ( CEIL_DIV(MAX_ACCEL_INT, JERK_INT) \
                   + CEIL_DIV(MAX_VEL_INT - MIN_INIT_VEL_INT, MAX_ACCEL_INT) \
                   + 1 )

#define MAX_PATH_SIZE 10

#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include "esp_err.h"

/*==============================*/
/*GIVEN                         */
/*#define JERK 50.0             */
/*#define MAX_ACCEL 100.0       */
/*#define MAX_VEL 800.0         */
/*#define MIN_INIT_VEL 100.0    */
/*#define BASE_INIT_ACCEL 0.0   */
/*ARRAY_SIZE = 10               */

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

    /// @brief The velocity's for the acceleration curve
    float accel_velocity[ARRAY_SIZE];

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