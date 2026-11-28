#include <hardware_timer_interrupt.h>

/*==================================*/
/* --- TO DO ---                    */
/*==================================*/
/*Convert the trapezoidal velocity  */
/*profile to a s-curve              */


#define TIMER_HZ 10000000u
#define MAX_STEP_HZ 20000u
#define MIN_ACCEL 10u
#define STEP_PULSE_US 1
#define FRAC_BITS 8 

/*======================================================*/
/*        Disabling and Enableing the Interrupts        */
/*======================================================*/
/*  Saves the current state of the machine interrupt setting
 *  Turns off machine interrupts, preventing any interrupts from happening
*/
static inline uint32_t irq_save(void)
{
    uint32_t prev;
    /*  csrrci -> RISC-V Assembly
     *      Control and Status Register Read and Clear Immediete
     *      Inputs
     *          csrrci [desination register], [Control and Status Register], [5-bit Immediate Mask]  
     *      In a single hardware clock cycle it reads the Control and Status Register into the desination register
     *      Then applies the bit mask and sets all 1 bits in the immediete value to 0
     *          This way it only touches the desired bits
     *      8 -> 1000 -> bit 3
     *      Bit 3 is the master interupt switch
    */

    /*
     *  GCC inline assembly wrapper
     *  __asm__ volatile ("assembly template" : output operands : input operands : clobbers)
     * 
     *  __asm__     : This line is raw assembly
     *  volatile    : Tells the compiler to not optmize this line
     *  %0          : Placeholder for the first listed operand, GCC replaces this with an actual register
     *  "=r"(prev)  : Output operands
     *      "r"         : Tells GCC compiler to choose any available general purpose register
     *      "="         : Modifyer saying "write only", overwrites whatever was in that register
     *      (prev)      : Links the chosen CPU register to the C variable "prev" 
     *  "   "       : Input operands, EMPTY, no C variable feeds into the intruction
     *  "memory"    : Clobber => Tells the compiler that the assembly will arbitraily alter memory, tells GCC to finish any C variable writes before the line
    */
    __asm__ volatile ("csrrci %0, mstatus, 8" : "=r"(prev) : : "memory");
    return prev;
}

static inline void irq_restore(uint32_t prev)
{
    //If previous had the Master interrupt switch was on, it sets it to on
    if (prev & 8u)
        /*  csrsi -> RISC-V Assembly
         *  Control and Status Register Set Immediate
         *  Inputs
         *      csrsi [csr_name], [5-bit immediate mask]
         *  In a single hardware cycle it writes to the Control Status Register
         *  8 -> 1000 -> bit 3
        */

        /*  GCC inline assembly wrapper
         *  no %0, output or input operands
         *      This instruction takes no inputs from a C variable and has no outputs to a C variable
         *  "memory"    : Clobber => Clobber => Tells the compiler that the assembly will arbitraily alter memory, tells GCC to finish any C variable writes before the line
        */
        __asm__ volatile ("csrsi mstatus, 8" : : : "memory");
}


/*======================================================*/
/*                 Motor State Struct                   */
/*======================================================*/

typedef void (*motor_done_cb_t)(void *arg);  /* called (in the ISR) when a move ends */

typedef struct {
    /* --- Fixed Values that get set on init --- */
    gptimer_handle_t    timer;      //The hardware timer the motor is connected to
    uint32_t            step_pin;   //The step pin for the motor
    uint32_t            dir_pin;    //The direction pin for the motor 
    motor_done_cb_t     done_cb;    //Function called when the last ISR step is done so something can be done, this is optional
    void                *done_arg;  //The argument passed into the done callback


    /* --- Parmeters Used by the Assignment Function and the ISR --- */
    /* --- Must all be volatile because the interrupt will be altering them --- */
    volatile bool       busy;       //If the motor is currently moving, used to toggle the loop
    volatile int32_t    position;   //Position in steps
    volatile uint32_t   total_steps;//Steps to take in the current move
    volatile uint32_t   steps_done; //Steps taken in the current move 
    volatile uint32_t   decel_steps;//Number of remaining steps to start decelerating

    /* --- Parameters only used by the ISR --- */
    int32_t             dir;        //Direction of travel -1 or 1
    uint32_t            accel_n;    //Accelertion steps taken so far
    uint32_t            c_q8;       //Current step period, bottom 8 bits are a fractional remaind for use in the acceleration and deceleration. Must bitshift right 8 bits to get the integer
    uint32_t            cmin_q8;    //Step period at fastest speed, the cruise time
} motor_t;



/*  IRAM_ATTR is a ESP-IDF macro that tells the compiler to store the function in memory instead of flash
 *  Every function inside a IRAM_ATTR function needs to also have the IRAM_ATTR flag
 *  This allows a function to be called when the spi flash is closed and increases speed
*/

/*
 *  Take the current c_q8 find the current step period
 *  Reset the gptimer_handle_t to 0 and tell it to run for the step period then trigger and interrup
*/

/// @brief Loads the next timer to have the right period
/// @param motor The motor being used
static inline void IRAM_ATTR set_next_timer(motor_t *motor){
    gptimer_alarm_config_t timer_config = {
        .alarm_count        = motor->c_q8 >> FRAC_BITS, //Set the alarm count to the current step period
        .reload_count       = 0,                        //Sets the timer to reset to 0 when autorestarted
        .flags.auto_reload_on_alarm = true              //Set the timer to auto reset after the flag 
    };
    gptimer_set_alarm_action(motor->timer, &timer_config);// Writes the configuration into the gptimer hardware registers
}

/// @brief Main Step ISR Function, Fires whenever the motors timer hits its alarm count, will only step a single motor a single step per call
/// @param timer Handle to he specific hardware timer used
/// @param ev Event data from the interrupt, required for the type of interrupt but unused, contains current count/alarm values
/// @param ctx User context pointer defined in the interrupt setup, in this case points to the motor_t
/// @return Used to tell the underlying FreeRTOS loaded by ESP-IDF that no FreeRTOS task was woken
static inline bool IRAM_ATTR step_ISR(gptimer_handle_t timer, const gptimer_alarm_event_data_t *ev, void *ctx){

    //Because ev values are not used in this function it should be cast to void so compiler flags don't show
    (void)ev;

    //Cast the general ctx point to the specific motor_t struct pointer 
    motor_t *motor = (motor_t *) ctx;

    //If the motor is not busy immediatly end the function
    //This is useful when a stop immediete function is called
    if(!motor->busy) return false;

    //Writes the motors step pin high to make the step
    writePin(motor->step_pin, 1);

    //Increment the steps done
    motor->steps_done++;

    //Update the motors stored position
    motor->position+= motor->dir;

    //How many steps still need to be done
    //This should be how many times the ISR will be called after this call
    uint32_t remaining = motor->total_steps - motor->steps_done;

    //If there are no remaining steps
    if(remaining == 0){
        //Stop the time so it doesn't continue to loop
        gptimer_stop(timer);

        //Mark the motor as not busy so it can be called again
        motor->busy = false;

        //make a delay for the minimum step pulse so its detected
        esp_rom_delay_us(STEP_PULSE_US);

        //Write the step pin low ending the step
        writePin(motor->step_pin, 0);

        if(motor->done_cb) motor->done_cb(motor->done_arg); //If there is a callback function trigger it with the correct argument

        return false;
    }

    /* --- Deceleration Check --- */
    /* Check if the step period needs to be lengthed to start the deceleration*/

    if(remaining <= motor->decel_steps){
        //David Austin's linear-ramp approximation soley using integer math
        motor->c_q8 += (2u * motor->c_q8) / (4u * remaining - 1u);

        //Set the timer for the next step with the updated period
        set_next_timer(motor);
    } 
    //Check if we are still in the acceleration phase ie. Step period is larger than the minimum
    else if (motor->c_q8 > motor->cmin_q8){
        //Increment the acceleration steps taken so far
        motor->accel_n++;

        //Decrease the step period with the same linear ramp as the deceleration
        motor->c_q8 += (2u * motor->c_q8) / (4u * remaining - 1u);

        //If the ramp made the step period go lower than the minimum period clamp it
        if(motor->c_q8 < motor->cmin_q8) motor->c_q8 = motor->cmin_q8;

        //Set the timer for the next step with the updated period
        set_next_timer(motor);
    }
    

    //make a delay for the minimum step pulse so its detected
    esp_rom_delay_us(STEP_PULSE_US);

    //Write the step pin low ending the step
    writePin(motor->step_pin, 0);

    return false;
}


esp_err_t motor_init(motor_t *motor, uint32_t stepPin, uint32_t dirPin, motor_done_cb_t done_cb, void *done_arg){

    //Initialize the motor struct and set its values
    *motor = (motor_t) {
        .step_pin = stepPin,
        .dir_pin = dirPin,
        .done_cb = done_cb,
        .done_arg = done_arg,
        .dir = 1
    };

    //Write both pins low just incase
    writePin(dirPin, 0);
    writePin(stepPin,0);

    //Set both pins to output mode
    setPinModeOutput(dirPin);
    setPinModeOutput(stepPin);

    gptimer_config_t cfg = {
        .clk_src        = GPTIMER_CLK_SRC_DEFAULT,  //Default 80Mhz Clock is used
        .direction      = GPTIMER_COUNT_UP,         //Have the counter count upwards
        .resolution_hz  = TIMER_HZ,                 //What Frequency the timer should run at
    };

    //Allocate one of the hardware timers and store its handler in motor
    esp_err_t err = gptimer_new_timer(&cfg, &motor->timer);

    //If the timer allocation failed return an error
    if(err != ESP_OK) return err;

    //create a call back struck to point the alarm at step_ISR
    gptimer_event_callbacks_t cbs = { .on_alarm = step_ISR}; 

    //register the created cbs with the timer from motor, pass the motors pointer as the ctx in the step_ISR function
    err = gptimer_register_event_callbacks(motor->timer, &cbs, motor);
    if(err != ESP_OK) return err;

    //Power on and enable the timers state, this does not start it, and returns its err
    return gptimer_enable(motor->timer);
}

esp_err_t move_motor(motor_t *motor, int32_t steps, uint32_t max_hz, uint32_t accel){
    if(steps==0) return ESP_OK;

    //If the frequency is 0 or faster than the max, or the acceleration is too small it returns an invalid argument
    if(max_hz > MAX_STEP_HZ || max_hz == 0 || accel < MIN_ACCEL) return ESP_ERR_INVALID_ARG;

    
    /* --- Claim Ownership of the motor --- */
    /* Disable interrupts to prevent the motor from finishing anything during the claim check*/
    uint32_t irq = irq_save();
    if(motor->busy){
        irq_restore(irq);
        return ESP_ERR_INVALID_STATE; //Reject an already claimed motor
    }
    motor->busy = true; //Claim the motor
    irq_restore(irq);

    /* --- Direction Setup --- */
    writePin(motor->dir_pin, steps > 0);
    motor->dir = steps > 0 ? 1 : -1;

    /* --- Ramping Calculations --- */

    //Initial pulse width calculated using David Austin's formula for linear-ramp approximation
    uint32_t c0 = (uint32_t)(0.676f * (float)TIMER_HZ * sqrtf(2.0f / (float)accel));

    uint32_t cmin = TIMER_HZ / max_hz;

    if(c0 < cmin) c0 = cmin; //If the intial speed is already faster than the cruising speed, just start at the cruising speed

    /* --- How many steps should be taken to accelerate from 0 to Cruising speed --- */
    /* v^2 = 2*a*s => s = v^2 / 2a */
    uint32_t ramp = (uint32_t)(((float)max_hz * (float)max_hz) / (2.0f * (float)accel));
    if(ramp==0) ramp = 1;//Atleast take 1 step to accelerate

    //Cast the steps to a 64-bit int so it cant overflow the 32-bit int
    //Flip it then recast to a 32-bit int
    uint32_t n = (steps > 0) ? (uint32_t)steps : (uint32_t)(-(int64_t)steps);

    /* --- Decides between a trapezoidal and triagular profile incase the step count is too low --- */
    // If step count is >= 2 * ramp the motor has enough time to accelerate cruise and decelerate
    // If the step count is below this the motor can only accelerate then decelerate, it will not reach top speed
    uint32_t decel = (n >= 2u * ramp) ? ramp : n / 2u;

    motor->total_steps  = n;
    motor->steps_done   = 0;
    motor->decel_steps  = decel;
    motor->accel_n      = 0;
    motor->c_q8         = c0 << FRAC_BITS;  //Bit shift the intial pulse width to the _q8 format
    motor->cmin_q8      = cmin << FRAC_BITS;//Bit shift the minimum pulse width to the _q8 format

    /* --- Start the timer --- */
    gptimer_set_raw_count(motor->timer, 0); //Set the timers count to 0
    set_next_timer(motor);                  //Start the first timer using c0
    esp_err_t err = gptimer_start(motor->timer);//Start the timer
    
    //If the motor didnt start unclaim the motor
    if(err != ESP_OK){
        motor->busy = false;
    }

    return err;
}

/// @brief Instantly stop the motor, Used for cases like homing with limit switches
/// @param motor The motor being stopped
void motor_stop_now(motor_t *motor){
    //Disable interrupts
    uint32_t irq = irq_save();
    //If the motor is being used stop the timer right now
    if(motor->busy){
        gptimer_stop(motor->timer);
        motor->busy = false;
    }
    irq_restore(irq);

    //Set the motors step pin low
    writePin(motor->step_pin, 0);
}

void motor_stop_smooth(motor_t *motor){
    uint32_t irq = irq_save();
    if(motor->busy){
        uint32_t remaining = motor->total_steps - motor->steps_done;
        
        //If motor isnt already decelerating
        if(remaining > motor->decel_steps){
            //How many steps need to be spent decelerating with a minimum of 1 step
            uint32_t need = (motor->accel_n > 0) ? motor->accel_n : 1u;

            //In the case not enough steps are remaining to decelerate
            if(need < remaining){
                motor->total_steps = motor->steps_done + need;
                motor->decel_steps = need;
            }
        }
    }
    irq_restore(irq);
}

/*======================================================*/
/* --- Helper Functions ---                             */
/*======================================================*/

/// @brief Helper to get if the motor is busy
/// @param motor The motor being checked
/// @return True if the motor is busy, False if not
bool motor_is_busy(motor_t *motor){ return motor->busy;}

/// @brief Helper to get the motors current position, in steps
/// @param motor The motor being checked
/// @return The motors current position
int32_t motor_position(motor_t *motor){ return motor->position;}


esp_err_t overwrite_motor_position(motor_t *motor, int32_t pos){
    //If the motor is busy prevent the position from being overwritten
    if(motor->busy){
        return ESP_ERR_INVALID_STATE;
    }
    motor->position = pos;
    return ESP_OK;
}