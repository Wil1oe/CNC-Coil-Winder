#include "s_curve_OLD.h"


/*==============================*/
/* Outline                      */
/*==============================*/
/*curve struct with variables   */
/*v_set, v_init, a_max, a_init  */ /*float*/
/*jerk                          */ /*float*/
/*step count                    */ /*uint32_t*/
/*step count where accel ends   */ /*uint32_t*/
/*linear interpolatation used   */ /*bool*/
/*acceleration curve array      */ /*uint32_t array*/
/*------------------------------*/
/*Acceleration and Deceleration Curves will be stored as 2 seperate velocity profiles to enable ending at a constant velocity*/
/*This enables chaining velocity profiles to create staging different velocities together*/
/*------------------------------*/
/*Function that checks if the step count where it will reach full velocity is less than or equal to the full step count*/ //DONE
/*------------------------------*/
/*If the step count is less than 1/2 the total step count, check if the 1/2 the total step count is enough to reach a_max*/ //DONE
/*------------------------------*/
/*A function for the acceleration curve*/
/*------------------------------*/
/*A function for the decelleration curve*/
/*------------------------------*/
/*Step period is a uint32_t, esp32-c3 has 16kB of cache, the accel curve, and decel curve should only use 4kB each*/
/*This means the acceleration curve and deceleration curve can each have 1000 stored steps*/
/*Throw an invalid state if the acceleration cannot fit within 1000 steps*/
/*If the positive jerk curve is larger than 1000 steps, use linear interpolations for the acceleration phase*/


/*==============================*/
/*TODO                          */
/*==============================*/
/*FUNCTIONS TO CREATE           */
/*create_velocity_profile       */
//Overall creator for a velocity profile, initialized the struct, calculates everything
/*------------------------------*/
/*append_velocity_profile       */ 
//Takes in a velocity profile list, and all variables needed for a new one, except v_init
//Uses the velocity profile last in the list's v_set as the new ones v_init
//Calculates the new velocity profile
//Appends the new velocity profile to the end of the list
//-----> NEES A Velocity Profile list struct to be made

//Each velocity profile is MAX_ARRAY_SIZE_BYTE * 2 in size plus the additional variables
//Right now this means the 8056 bytes or around 8kB in size per velocity profile
//The esp32 c3 has a 400kB of SRAM
//This means around 50 velocity profiles can be chained. However to be safe limit this to 15 allowing for 2 lists to be created at once while still leaving 16kB of SRAM available



static curve_variables compute_curve_variables(float a_lim, float a_init, float jerk, float v_set, float v_init){

    curve_variables var;
    float jerk_end_step_count = ((a_lim - a_init)/jerk); //t
    var.jerk_end_step_count = jerk_end_step_count;

    float velocity_before_dejerk_starts = v_set - ((a_lim * a_lim)/(2*jerk));//c
    var.velocity_before_dejerk_starts = velocity_before_dejerk_starts;

    float velocity_at_max_accel_start = v_init + (a_init*jerk_end_step_count) + (0.5f * jerk * jerk_end_step_count * jerk_end_step_count);//p_maxAccel
    var.velocity_at_max_accel_start = velocity_at_max_accel_start;

    float dejerk_start_step_count = jerk_end_step_count + ((velocity_before_dejerk_starts-velocity_at_max_accel_start) / a_lim );//x_0
    var.dejerk_start_step_count = dejerk_start_step_count;

    float max_velocity_reached_step = (a_lim / jerk) + dejerk_start_step_count;//k
    var.max_velocity_reached_step = max_velocity_reached_step;

    return var;
}


/// @brief Initalize a velocity profile's base values, checks if the v_set can be reached, if not, it calculates a new v_set to acclerate to in 1/2 the total step count. This is for use in a triangular velocity profile 
/// @param profile The velocity profile struct
/// @param v_set 
/// @param v_init 
/// @param a_max 
/// @param a_init 
/// @param jerk 
static void init_profile_base_values(velocity_profile *profile, float v_set, float v_init, float a_max, float a_init, float jerk, uint32_t step_count){
    profile->v_set = v_set;
    profile->v_init = v_init;
    profile->a_max = a_max;
    profile->a_init = a_init;
    profile->jerk = jerk;

    profile->step_count = step_count;

    //Calculate the maximum acceleration that will be reached within the acceleration phase, if its larger than a_max set a_lim to max
    //If its lower than a_max, set a_lim to a_peak as the acceration curve will never reach the max acceration and move at constant accerlation
    float a_peak = sqrtf(jerk*(v_set - v_init) + ((a_init)*(a_init)/2.0f));
    float a_lim = a_peak > a_max ? a_max: a_peak;
    profile->a_lim = a_lim;

    profile->var = compute_curve_variables(a_lim, a_init, jerk, v_set, v_init);

    

    //Set velocity Cannot be reached, change v_set and recompute the above parameters
    if(profile->var.max_velocity_reached_step < (0.5f * (float)step_count)){
        float k_thresh = (2.0f*a_max - a_init) / jerk;

        float k_desired = (0.5f * (float)step_count);

        float t_max = (a_max- a_init) / jerk;

        float p_max = v_init + (a_init * t_max) + (0.5f * jerk * t_max * t_max);

        float a_tri = (jerk * k_desired - a_init) / 2.0f;

        float v_max;

        if(k_desired > k_thresh){
            v_max = p_max + (a_max*(k_desired - (a_max/jerk) - t_max)) + ((a_max*a_max)/(2.0f*jerk));
        }else{
            v_max = v_init + (((2*a_tri*a_tri)-(a_init*a_init))/(2.0f*jerk));
        }
        profile->var = compute_curve_variables(a_lim, a_init, jerk, v_max, v_init);
    }
}

static esp_err_t calculate_acceleration_curve(velocity_profile *profile){
    //Move all struct variables to local variables
    float a_init = profile->a_init;
    float jerk = profile->jerk;
    float v_init = profile->v_init;
    float jerk_end_step_count = profile->var.jerk_end_step_count;
    float velocity_at_max_accel_start = profile->var.velocity_at_max_accel_start;
    float a_lim = profile->a_lim;
    float dejerk_start_step_count = profile->var.dejerk_start_step_count;
    float max_velocity_reached_step = profile->var.max_velocity_reached_step;
    float velocity_before_dejerk_starts = profile->var.velocity_before_dejerk_starts;

    uint32_t current_step = 0;

    uint32_t array_size = (uint32_t)ceil(max_velocity_reached_step);

    float *velocity_array = (float*) malloc(array_size*sizeof(float));


    //t will be used in a loop to calculate each velocity point into descrete intervals


    /*jerk curve = v_init + (a_init * t) + (0.5f * jerk * t * t)*/
    /*Calculate this for steps 0 =< t < jerk_end_step_count*/

    /*constant acceration line = velocity_at_max_accel_start + (a_lim * (t - jerk_end_step_count))*/
    /*Calculate this for steps jerk_end_step_count =< t < dejerk_start_step_count*/

    /*dejerk curve = velocity_before_dejerk_starts + (a_lim * (t - dejerk_start_step_count)) - (0.5f * jerk * (t - dejerk_start_step_count) * (t - dejerk_start_step_count))*/
    /*Calculate this for steps dejerk_start_step_count =< t < max_velocity_reached_step*/

    if(max_velocity_reached_step > MAX_ARRAY_LENGTH){
        return ESP_ERR_INVALID_STATE;
    }

    //Computing velocity curves

    //jerk curve
    while(current_step < (uint32_t)ceil(jerk_end_step_count)){
        float t = (float)current_step;
        velocity_array[current_step] = v_init + (a_init * t) + (0.5f * jerk * t * t);
        current_step++;
    }

    //Constant Acceleration, if jerk_end_step_count = dejerk_start_step_count then this loop should be skipped
    while(current_step < (uint32_t)ceil(dejerk_start_step_count)){
        float t = (float)current_step;
        velocity_array[current_step] = velocity_at_max_accel_start + (a_lim * (t - jerk_end_step_count));
    }

    //Dejerk curve
    while(current_step < (uint32_t)ceil(max_velocity_reached_step)){
        float t = (float)current_step;
        velocity_array[current_step] = velocity_before_dejerk_starts + (a_lim * (t - dejerk_start_step_count)) - (0.5f * jerk * (t - dejerk_start_step_count) * (t - dejerk_start_step_count));
    }

    profile->accel_curve_velocity = velocity_array;
    
    return ESP_OK;

}

/// @brief When calling this function make sure to flip a_lim to negative 
/// @param profile 
static esp_err_t calculate_deceleration_curve(velocity_profile *profile){
    //Move all struct variables to local variables
    float a_init = profile->a_init;
    float jerk = profile->jerk;
    float v_init = profile->v_init;
    float jerk_end_step_count = profile->var.jerk_end_step_count;
    float velocity_at_max_accel_start = profile->var.velocity_at_max_accel_start;
    float a_lim = profile->a_lim;
    float dejerk_start_step_count = profile->var.dejerk_start_step_count;
    float max_velocity_reached_step = profile->var.max_velocity_reached_step;
    float velocity_before_dejerk_starts = profile->var.velocity_before_dejerk_starts;


    uint32_t current_step = 0;

    uint32_t array_size = (uint32_t)ceil(max_velocity_reached_step);


    float *velocity_array = (float*) malloc(array_size*sizeof(float));



    //t will be used in a loop to calculate each velocity point into descrete intervals

    /*jerk curve = v_init + (a_init * t) - (0.5f * jerk * t * t)*/
    /*Calculate this for steps 0 =< t < jerk_end_step_count*/

    /*constant acceration line = velocity_at_max_accel_start + (a_lim * (t - jerk_end_step_count))*/
    /*Calculate this for steps jerk_end_step_count =< t < dejerk_start_step_count*/

    /*dejerk curve = velocity_before_dejerk_starts + (a_lim * (t - dejerk_start_step_count)) + (0.5f * jerk * (t - dejerk_start_step_count) * (t - dejerk_start_step_count))*/
    /*Calculate this for steps dejerk_start_step_count =< t < max_velocity_reached_step*/

    if(max_velocity_reached_step > MAX_ARRAY_LENGTH){
        return ESP_ERR_INVALID_STATE;
    }

    //Computing velocity curves

    //jerk curve
    while(current_step < (uint32_t)ceil(jerk_end_step_count)){
        float t = (float)current_step;
        velocity_array[current_step] = v_init + (a_init * t) - (0.5f * jerk * t * t);
        current_step++;
    }

    //Constant Acceleration, if jerk_end_step_count = dejerk_start_step_count then this loop should be skipped
    while(current_step < (uint32_t)ceil(dejerk_start_step_count)){
        float t = (float)current_step;
        velocity_array[current_step] = velocity_at_max_accel_start + (a_lim * (t - jerk_end_step_count));
        current_step++;
    }

    //Dejerk curve
    while(current_step < (uint32_t)ceil(max_velocity_reached_step)){
        float t = (float)current_step;
        velocity_array[current_step] = velocity_before_dejerk_starts + (a_lim * (t - dejerk_start_step_count)) + (0.5f * jerk * (t - dejerk_start_step_count) * (t - dejerk_start_step_count));
        current_step++;
    }

    profile->accel_curve_velocity = velocity_array;
    
    return ESP_OK;
}

static esp_err_t calculate_curve(velocity_profile *profile){
    float v_set = profile->v_set;
    float v_init = profile->v_init;
    
    if(v_set > v_init){
        return calculate_acceleration_curve(profile);
    }else{
        profile->a_lim = -profile->a_lim;
        return calculate_deceleration_curve(profile);
    }

}

void convert_velocity_to_step_period(velocity_profile *profile, uint32_t timer_hz){
    float v_set = profile->v_set;

    float periodf = (((float) timer_hz)) / v_set;

    uint32_t period;
    if(periodf >= (float)UINT32_MAX){
        period = UINT32_MAX;
    }else{
        period = (uint32_t) lround(periodf);
    }
    profile->v_max_step_period = period;

    convert_velocity_array_to_stepper_step_period_array(profile, timer_hz);

}

/// @brief Converts the entire velocity array into the accel_curve_step_period
/// @param profile The velocity profile being used
/// @param timer_hz The frequency of the timer being used
static void convert_velocity_array_to_stepper_step_period_array(velocity_profile *profile, uint32_t timer_hz){


    /*timer_hz : ticks/s*/
    /*velocity : step/s*/
    /*to get a step period in s*/
    /*timer_hz / velocity : ticks/s * s/step : ticks/step*/


    

    uint32_t array_size = (uint32_t)ceil(profile->var.max_velocity_reached_step);
    float *velocity_array = (float* )malloc(array_size*sizeof(float));
    memcpy(velocity_array,profile->accel_curve_velocity, array_size);

    int32_t *step_period_array = (int32_t*) malloc(array_size*sizeof(int32_t));

    float timer_hzf = (float) timer_hz;

    //float periodf = (((float) timer_hz)) / velocity

    //uint32_t period;

    /*
    if(periodf >= UINT32_MAX) period = UINT32_MAX;
    */

    /*
    period = (uint32_t) lround(periodf);
    */

    for(uint32_t i = 0; i < array_size; i++){
        float periodf = (timer_hzf / velocity_array[i]);

        //Special case if for some reason the float is larger than the 32 bit int max
        step_period_array[i] = periodf >= INT32_MAX ? INT32_MAX : periodf <= INT32_MIN ? INT32_MIN : (int32_t) lround(periodf);
    }
    
    profile->accel_curve_step_period = step_period_array;

    free(velocity_array);
}


/// @brief Creates a sequence of velocity profiles based on an input velocity set, a_init, v_init are always assumed to be 0
/// @param speeds The velocity set list
/// @param speed_count The number of elements in the velocity set list
/// @param a_max The maximum acceleration
/// @param jerk The jerk
/// @return The pointer to the velocity sequence
velocity_path* create_velocity_sequence(velocity_set speeds[], uint8_t speed_count, float a_max, float jerk, float v_init){
    uint32_t a_init = 0;

    //Allocate memory for the path struct
    velocity_path* path = (velocity_path*) malloc(speed_count * sizeof(velocity_path));
    path->sequence_index = 0;
    

    //Assign the intial v_set and step count from the list
    float v_set;
    uint32_t step_count;

    for(uint8_t i = 0; i < speed_count; i++){

        //Set v_set and step count to the current on in the speeds list
        v_set = speeds[i].v_set;
        step_count = speeds[i].step_count;

        //Allocate memory for the profile, curve memory will be allocated when needed in the calculate curve function
        velocity_profile *profile = (velocity_profile*) malloc(sizeof(velocity_profile));

        //Create the velocity profile
        init_profile_base_values(profile, v_set, v_init, a_max, a_init, jerk, step_count);
        calculate_curve(profile);
        
        //Set the v_init for the next profile to the current ones v_set so they smoothly branch from eachother
        v_init = profile->v_set;
        
        //Assign element i in the list of pointers to velocity profiles in the path to the generated profile
        //This will carry through because of the malloc
        path->sequence[i] = profile;
    }

    path->number_of_profiles = speed_count;

    return path;
}