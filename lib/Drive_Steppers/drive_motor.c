#include "s_curve.h"
#include "hardware_timer_interrupt.h"
#define STEP_PULSE_US 1

typedef struct {
    int32_t         step_period_array[ARRAY_SIZE];

    uint32_t        current_period;

    uint32_t        step_period_array_len; 

    int32_t         repeating_val;

    uint32_t        repeating_count;

} step_period_profile;

typedef struct {

    ISR_t                   ISR;
    
    step_period_profile     period_profile[MAX_PATH_SIZE];

    uint32_t                current_period_profile;

    uint32_t                period_profile_array_len;

    uint32_t                dir_pin;

    uint32_t                step_pin;

} motor_t;

/*======================================================*/
/*ISR Function                                          */
/*======================================================*/

void step_motor(uint32_t alarm_value, void *arg){
    
    (void) alarm_value;

    motor_t *motor = (motor_t*) arg; 
    step_period_profile *current_profile = &(motor->period_profile[motor->current_period_profile]);

    int32_t current_period = current_profile->step_period_array[current_profile->current_period];

    if(current_period >= 0){
        //Write dir pin to forward
    }else{
        //Write dir pin to backwards
    }

    //write step pin high 

    esp_rom_delay_us(STEP_PULSE_US);

    //write step pin low
}

void End_Motion_Profile(void *arg){
    motor_t *motor = (motor_t*) arg;

    motor->current_period_profile++;
    if(motor->current_period_profile < motor->period_profile_array_len){
        ///Create another motor ISR and start is
    }
}

/*======================================================*/
/*Create Motor ISR                                      */
/*======================================================*/



/*======================================================*/
/*Convert Motion Path to Step Period Profiles           */
/*======================================================*/



/*======================================================*/
/*Start Motor ISR                                       */
/*======================================================*/