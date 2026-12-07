#include "Carriage_Homing_Sequence.h"

#define STEP_PULSE_US 1

typedef enum {
    HOME,
    FAR
} DIRECTION;

#define HOMING_FAST_US      800     // ~1200 steps/s
#define HOMING_SLOW_US      4000    // ~250 steps/s
#define HOMING_DIR_SETUP_US 5       // wait after changing DIR before stepping
#define HOMING_PHASE_DELAY  1000
#define HOMING_MAX_STEPS    20000   // more than the whole track; give up if a switch never changes

static void step_motor_individual_steps(DIRECTION direction, gpio_bundle pin_bundle){
    //Change this after calilbrating directions
    write_pin(pin_bundle.pin2_mask, (direction == FAR) ? WRITE_HIGH : WRITE_LOW);
    esp_rom_delay_us(HOMING_DIR_SETUP_US);

    write_pin(pin_bundle.pin1_mask, WRITE_HIGH);
    esp_rom_delay_us(STEP_PULSE_US);
    write_pin(pin_bundle.pin1_mask, WRITE_LOW);
}

/// @brief Switches use PULLUP and close to ground: released reads 1, pressed reads 0
static bool switch_pressed(gpio_bundle switch_bundle, uint32_t mask){
    return (read_pin(switch_bundle) & mask) == 0;
}

/// @brief Step one way until the switch is pressed (want_pressed = true) or released (false)
/// @return Steps taken, or -1 if HOMING_MAX_STEPS was hit
static int32_t step_until(DIRECTION direction, gpio_bundle drive, gpio_bundle switches, uint32_t mask, bool want_pressed, uint32_t delay_us){
    int32_t steps = 0;
    while(switch_pressed(switches, mask) != want_pressed){
        if(steps >= HOMING_MAX_STEPS) return -1;
        step_motor_individual_steps(direction, drive);
        esp_rom_delay_us(delay_us);
        steps++;
    }
    return steps;
}

/// @brief Home the carriage to 0: the point where the home switch just releases
static bool home_to_zero(gpio_bundle drive, gpio_bundle switches){
    uint32_t home = switches.pin1_mask;

    if(step_until(HOME, drive, switches, home, true,  HOMING_FAST_US) < 0) return false;   //fast approach
    if(step_until(FAR,  drive, switches, home, false, HOMING_SLOW_US) < 0) return false;   //back off
    if(step_until(HOME, drive, switches, home, true,  HOMING_SLOW_US) < 0) return false;   //slow approach
    if(step_until(FAR,  drive, switches, home, false, HOMING_SLOW_US) < 0) return false;   //back off = zero
    return true;
}

/// @return Steps from zero to where the far switch just releases, or -1 on failure
static int32_t count_to_far_side(gpio_bundle drive, gpio_bundle switches){
    uint32_t far = switches.pin2_mask;

    int32_t out = step_until(FAR, drive, switches, far, true, HOMING_FAST_US);       //run to the far switch
    if(out < 0) return -1;

    int32_t back = step_until(HOME, drive, switches, far, false, HOMING_SLOW_US);    //back off it, toward HOME
    if(back < 0) return -1;

    return out - back;
}

static void return_to_home(gpio_bundle drive, uint32_t steps){
    for(uint32_t i = 0; i < steps; i++){
        step_motor_individual_steps(HOME, drive);
        esp_rom_delay_us(HOMING_FAST_US);
    }
}

/// @brief The homing sequence for the carriage
/// @return The number of steps between home and far, or 0 if homing failed
uint32_t home_carraige(gpio_bundle motor_pin_bundle, gpio_bundle limit_switch_pin_bundle){
    if(!home_to_zero(motor_pin_bundle, limit_switch_pin_bundle)) return 0;
    esp_rom_delay_us(HOMING_PHASE_DELAY);

    int32_t steps = count_to_far_side(motor_pin_bundle, limit_switch_pin_bundle);
    if(steps <= 0) return 0;
    esp_rom_delay_us(HOMING_PHASE_DELAY);

    return_to_home(motor_pin_bundle, (uint32_t) steps);
    return (uint32_t) steps;
}
