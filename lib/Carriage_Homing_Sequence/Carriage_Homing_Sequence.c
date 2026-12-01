#include "Carriage_Homing_Sequence.h"

#define STEP_PULSE_US 1

typedef enum {
    HOME,
    FAR
} DIRECTION;

#define HOMING_SLOW_US 100
#define HOMING_FAST_US 10
#define HOMING_PHASE_DELAY 1000

static void step_motor_individual_steps(DIRECTION direction, gpio_bundle pin_bundle){
    //Change this after calilbrating directions
    if(direction ==  FAR){
        write_pin(pin_bundle.pin2_mask, WRITE_HIGH);
    }else{
        write_pin(pin_bundle.pin2_mask, WRITE_LOW);
    }

    write_pin(pin_bundle.pin1_mask, WRITE_HIGH);

    esp_rom_delay_us(STEP_PULSE_US);

    write_pin(pin_bundle.pin1_mask, WRITE_LOW);
}

/// @brief Home the carriage to 0
/// @param drive_pin_bundle The pin bundle of the step and dir pin 
/// @param switch_pin_bundle The pin bundle for both limit switchs, home switch is switch 1 at index 0
static void home_to_zero(gpio_bundle drive_pin_bundle, gpio_bundle switch_pin_bundle){
    //Pin values are 0 for LOW and NOT 0 for HIGH
    uint8_t home_switch = read_pin(switch_pin_bundle) & switch_pin_bundle.pin1_mask;

    while(home_switch == 0){
        home_switch = read_pin(switch_pin_bundle) * switch_pin_bundle.pin1_mask;
        step_motor_individual_steps(HOME, drive_pin_bundle);
        esp_rom_delay_us(HOMING_FAST_US);
    }
    while(home_switch != 0){
        home_switch = read_pin(switch_pin_bundle) * switch_pin_bundle.pin1_mask;
        step_motor_individual_steps(FAR, drive_pin_bundle); 
        esp_rom_delay_us(HOMING_FAST_US);
    }
    while(home_switch == 0){
        home_switch = read_pin(switch_pin_bundle) * switch_pin_bundle.pin1_mask;
        step_motor_individual_steps(HOME, drive_pin_bundle); 
        esp_rom_delay_us(HOMING_SLOW_US);
    }
    while(home_switch != 0){
        home_switch = read_pin(switch_pin_bundle) * switch_pin_bundle.pin1_mask;
        step_motor_individual_steps(FAR, drive_pin_bundle); 
        esp_rom_delay_us(HOMING_SLOW_US);
    }
}

static uint32_t count_to_far_side(gpio_bundle drive_pin_bundle, gpio_bundle switch_pin_bundle){
    uint8_t far_switch = read_pin(switch_pin_bundle) & switch_pin_bundle.pin2_mask;
    uint32_t step_count = 0;

    while(far_switch == 0){
        far_switch = read_pin(switch_pin_bundle) & switch_pin_bundle.pin2_mask;
        step_motor_individual_steps(FAR, drive_pin_bundle);
        step_count++;
        esp_rom_delay_us(HOMING_FAST_US);
    }
    while(far_switch != 0){
        far_switch = read_pin(switch_pin_bundle) & switch_pin_bundle.pin2_mask;
        step_motor_individual_steps(FAR, drive_pin_bundle);
        step_count--;
        esp_rom_delay_us(HOMING_SLOW_US);
    }

    return step_count;
}

static void return_to_home(gpio_bundle drive_pin_bundle, uint32_t steps){
    for(uint32_t i = 0; i < steps; i++){
        step_motor_individual_steps(HOME, drive_pin_bundle);
        esp_rom_delay_us(HOMING_FAST_US);
    }
}

/// @brief The homing sequence for the carriage
/// @param motor_pin_bundle The gpio bundle made for the carriage motor
/// @param limit_switch_pin_bundle The gpio bundle made for the limit switches
/// @return The number of steps between home and far
uint32_t home_carraige(gpio_bundle motor_pin_bundle, gpio_bundle limit_switch_pin_bundle){
    home_to_zero(motor_pin_bundle, limit_switch_pin_bundle);
    esp_rom_delay_us(HOMING_PHASE_DELAY);
    uint32_t steps = count_to_far_side(motor_pin_bundle, limit_switch_pin_bundle);
    esp_rom_delay_us(HOMING_PHASE_DELAY);
    return_to_home(motor_pin_bundle, steps);
    return steps;
}