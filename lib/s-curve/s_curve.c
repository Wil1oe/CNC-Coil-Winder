
#include "s_curve.h"


static calculation_variables compute_curve_varibles(float a_lim, float a_init, float v_set, float v_init){
    calculation_variables var;

    var.jerk_end_step = ((a_lim - a_init)/JERK);
    var.velocity_before_dejerk_starts = v_set - ((a_lim * a_lim)/(2*JERK));
    var.velocity_at_max_accel_starts = v_init + (a_init*var.jerk_end_step) + (0.5f * JERK * var.jerk_end_step * var.jerk_end_step);
    var.dejerk_start_step = var.jerk_end_step + ((var.velocity_before_dejerk_starts - var.velocity_at_max_accel_starts) / a_lim);
    var.max_velocity_step = (a_lim / JERK) + var.dejerk_start_step;
    return var; 
}

static void calculate_acceleration_curve(velocity_profile *profile){
    calculation_variables var = profile->var;

    float v_init = profile->v_init;
    float a_init = profile->a_init;

    uint32_t current_step = 0;
    uint32_t array_size = (uint32_t) ceil(var.max_velocity_step);

    float *array_pointer = profile->accel_velocity;

    uint32_t first_end = (uint32_t)ceil(var.jerk_end_step);
    uint32_t second_end = (uint32_t)ceil(var.dejerk_start_step);

    while(current_step < first_end){
        float t = (float) current_step;
        array_pointer[current_step] = v_init + (a_init * t) + (0.5f * JERK * t * t);
        current_step++;
    }
    while(current_step < second_end){
        float t = (float) current_step;
        array_pointer[current_step] = var.velocity_at_max_accel_starts + (var.a_lim * (t-var.jerk_end_step));
        current_step++;
    }
    while(current_step < array_size){
        float t = (float) current_step;
        array_pointer[current_step] = var.velocity_before_dejerk_starts + (var.a_lim * (t - var.dejerk_start_step)) - (0.5f * JERK * (t - var.dejerk_start_step) * (t - var.dejerk_start_step));
        current_step++;
    }
}

static void calculate_deceleration_curve(velocity_profile *profile){
    calculation_variables var = profile->var;

    float v_init = profile->v_init;
    float a_init = profile->a_init;

    uint32_t current_step = 0;
    uint32_t array_size = (uint32_t) ceil(var.max_velocity_step);

    float *array_pointer = profile->accel_velocity;

    uint32_t first_end = (uint32_t)ceil(var.jerk_end_step);
    uint32_t second_end = (uint32_t)ceil(var.dejerk_start_step);

    while(current_step < first_end){
        float t = (float) current_step;
        array_pointer[current_step] = v_init + (a_init * t) - (0.5f * JERK * t * t);
        current_step++;
    }
    while(current_step < second_end){
        float t = (float) current_step;
        array_pointer[current_step] = var.velocity_at_max_accel_starts + (var.a_lim * (t-var.jerk_end_step));
        current_step++;
    }
    while(current_step < array_size){
        float t = (float) current_step;
        array_pointer[current_step] = var.velocity_before_dejerk_starts + (var.a_lim * (t - var.dejerk_start_step)) + (0.5f * JERK * (t - var.dejerk_start_step) * (t - var.dejerk_start_step));
        current_step++;
    }
}

static void calculate_curve(velocity_profile *profile){
    float v_set = profile->v_set;
    float v_init = profile->v_init;

    return (v_set > v_init) ? calculate_acceleration_curve(profile) : calculate_deceleration_curve(profile);

}

static init_profile(velocity_profile *profile, float v_set, float v_init, uint32_t step_count){
    profile->a_init = BASE_INIT_ACCEL;
    profile->v_init = (v_init > MIN_INIT_VEL) ? v_init : MIN_INIT_VEL;
    profile->v_set = v_set;
    profile->step_count = step_count;
    
    profile->var = compute_curve_varibles(MAX_ACCEL, BASE_INIT_ACCEL, v_set, v_init);

    profile->accel_end_step = profile->var.max_velocity_step;
}

void create_motion_path(motion_path *path, motion_set motions[], uint32_t number_of_motions){
    path->current_profile_number = 0;

    float v_set;
    uint32_t step_count;

    float v_init = MIN_INIT_VEL;

    for(uint32_t i = 0; i < number_of_motions; i++){
        v_set = motions[i].v_set;
        step_count = motions[i].step_count;

        velocity_profile *current_profile = &(path->path[i]);
        init_profile(current_profile, v_set, v_init, step_count);
        calculate_curve(current_profile);

        //For the next profile, set v_init to the v_set from the current profile
        v_init = v_set;
    }
    path->number_of_profiles = number_of_motions;
}