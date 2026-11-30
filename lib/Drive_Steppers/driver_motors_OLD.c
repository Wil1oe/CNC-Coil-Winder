#include "drive_motors_OLD.h"

//Velocity profile struct includes v_max_step_period, accel_end_step, and step_count
//Use these to find if there is a repeating vale
//  - if(accel_end_step == step_count) there is no repeating value
//  - When creating the ISR set repeating count and value to 0
//If there is a repeating value
//  - Find the number of times it repeats using (step_count - accel_end_step)
//  - Set repeating count to this value
//  - Set repeating value to v_max_step_period


void step_motor(int32_t step_period, uint32_t array_index, void *ISR_ARG){

    (void) array_index;

    //Cast the void pointer to the be a pointer to a pin struct as thats what will be passed in
    pins arg = *(pins*) ISR_ARG;

    bool dir = step_period > 0 ? 1 : 0;


    //Write the direction at the current array index of the direction array passed in
    writePin(arg.dir_pin, dir);

    //Write the step pin high to make the step
    writePin(arg.step_pin, 1);

    //Force a delay for the minimum step pulse 1 micro second so the step is captured by the motor
    esp_rom_delay_us(STEP_PULSE_US);

    //Write the step pin low to end the step
    writePin(arg.step_pin, 0);
}

static esp_err_t create_motor_isr(motor_t *motor){
    ISR_END_Function END_FUNCTION; //PLACE HOLDER

    ISR_t *ISR = (ISR_t*) malloc(sizeof(ISR_t));
    
    uint32_t current_sequence_index = motor->path->sequence_index;

    uint32_t step_count = motor->path->sequence[current_sequence_index]->step_count;
    uint32_t accel_end_step = motor->path->sequence[current_sequence_index]->accel_end_step;

    uint32_t repeating_count = step_count > accel_end_step ? step_count - accel_end_step : 0;

    int32_t repeating_value = motor->path->sequence[current_sequence_index]->v_max_step_period;;

    esp_err_t err = create_timer_ISR(ISR, step_motor, &(motor->pins), END_FUNCTION, motor
    ,motor->path->sequence[current_sequence_index]->accel_curve_step_period, motor->path->sequence[current_sequence_index]->accel_end_step, repeating_value, repeating_count);

    if(err != ESP_OK) return err;
    motor->ISR = ISR;
    return ESP_OK;

}



esp_err_t create_stepper_motor(motor_t *motor, uint32_t dir_pin, uint32_t step_pin){
    motor->pins.dir_pin = dir_pin;
    motor->pins.step_pin = step_pin;

    motor->path->sequence_index = 0;

    return create_motor_isr(motor);    
}

bool end_function(void *arg){
    //TO DO
    //casts the void arg to the motor_t pointer for the motor
    //Indexes its velocity_path pointer to the next velocity profile by indexing motor->path->sequence_index
    //Makes a new timer ISR for the new velocity path and starts the timer
    //If sequence_index == number_of_profiles do not create another ISR
    //  - Toggle the ISR's running bool to false so it can be used again
    motor_t *motor = (motor_t*) arg;

    motor->path->sequence_index++;
    if(motor->path->sequence_index == motor->path->number_of_profiles){
        return true;
    }

    esp_err_t err = create_motor_isr(motor);

}
