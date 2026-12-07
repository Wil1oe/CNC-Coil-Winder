
#include "s_curve.h"

/// @brief Speeds are handled as positive numbers between MIN_INIT_VEL and MAX_VEL. The sign of v_set is only the direction
static float clamp_speed(float v){
    v = fabsf(v);
    if(v < MIN_INIT_VEL) return MIN_INIT_VEL;
    if(v > MAX_VEL)      return MAX_VEL;
    return v;
}

/// @brief Work out the shape of one ramp from v_init to v_set (both positive speeds)
static calculation_variables compute_curve_variables(float v_init, float v_set){
    calculation_variables var = {0};
    float dv = fabsf(v_set - v_init);

    if(dv == 0.0f) return var;      //already at speed: no ramp

    if(dv >= (MAX_ACCEL * MAX_ACCEL) / JERK){
        var.a_lim = MAX_ACCEL;                  //big change: jerk up, constant MAX_ACCEL, jerk down
    }else{
        var.a_lim = sqrtf(dv * JERK);           //small change: never reaches MAX_ACCEL, jerk up then straight down
    }

    var.jerk_end_step     = var.a_lim / JERK;                       //end of jerk-up phase
    var.dejerk_start_step = dv / var.a_lim;                         //end of constant-accel phase (= jerk_end if none)
    var.max_velocity_step = var.dejerk_start_step + var.jerk_end_step;  //ramp length

    float sign = (v_set > v_init) ? 1.0f : -1.0f;
    float dv_jerk = 0.5f * JERK * var.jerk_end_step * var.jerk_end_step;  //speed change in each jerk phase
    var.velocity_at_max_accel_starts  = v_init + sign * dv_jerk;
    var.velocity_before_dejerk_starts = v_set  - sign * dv_jerk;

    return var;
}

/// @brief Fill accel_velocity with the ramp. Works for speeding up and slowing down
/// @return The speed the profile actually ends at (v_set, unless step_count cut the ramp short)
static float calculate_curve(velocity_profile *profile){
    calculation_variables *var = &(profile->var);
    float v0 = profile->v_init;
    float v1 = fabsf(profile->v_set);
    float sign = (v1 > v0) ? 1.0f : -1.0f;

    uint32_t n = (uint32_t) ceilf(var->max_velocity_step);
    bool cut_short = false;
    if(n > ARRAY_SIZE){ n = ARRAY_SIZE; cut_short = true; }
    if(n > profile->step_count){ n = profile->step_count; cut_short = true; }

    for(uint32_t i = 0; i < n; i++){
        float t = (float) i;
        float v;
        if(t < var->jerk_end_step){
            v = v0 + sign * 0.5f * JERK * t * t;
        }else if(t < var->dejerk_start_step){
            v = var->velocity_at_max_accel_starts + sign * var->a_lim * (t - var->jerk_end_step);
        }else{
            float r = var->max_velocity_step - t;       //steps left in the ramp
            v = v1 - sign * 0.5f * JERK * r * r;
        }
        profile->accel_velocity[i] = v;
    }
    profile->accel_end_step = n;

    if(!cut_short) return v1;
    return (n > 0) ? profile->accel_velocity[n - 1] : v0;
}

static void init_profile(velocity_profile *profile, float v_set, float v_init, uint32_t step_count){
    profile->a_init = BASE_INIT_ACCEL;
    profile->v_init = clamp_speed(v_init);
    profile->v_set = (v_set < 0.0f) ? -clamp_speed(v_set) : clamp_speed(v_set);
    profile->step_count = step_count;

    profile->var = compute_curve_variables(profile->v_init, fabsf(profile->v_set));
}

/// @brief Build a path. Each profile ramps from where the last one ended to its v_set, then holds v_set.
///        To stop smoothly, end with a profile at MIN_INIT_VEL. To reverse, go through MIN_INIT_VEL first.
void create_motion_path(motion_path *path, motion_set motions[], uint32_t number_of_motions){
    if(number_of_motions > MAX_PATH_SIZE) number_of_motions = MAX_PATH_SIZE;

    path->current_profile_number = 0;

    float v_init = MIN_INIT_VEL;
    bool previous_forward = true;

    for(uint32_t i = 0; i < number_of_motions; i++){
        bool forward = (motions[i].v_set >= 0.0f);
        if(i > 0 && forward != previous_forward) v_init = MIN_INIT_VEL;   //direction change restarts from minimum speed

        velocity_profile *current_profile = &(path->path[i]);
        init_profile(current_profile, motions[i].v_set, v_init, motions[i].step_count);

        //Next profile starts at the speed this one actually reached
        v_init = calculate_curve(current_profile);
        previous_forward = forward;
    }
    path->number_of_profiles = number_of_motions;
}
