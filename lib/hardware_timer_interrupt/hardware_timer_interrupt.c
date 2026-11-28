#include "hardware_timer_interrupt.h"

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
/*ISR Timer functions                                   */
/*======================================================*/

/// @brief Loads the next timer length in to the timer
/// @param ISR The ISR being used
static inline void IRAM_ATTR set_next_timer(ISR_t *ISR, int32_t alarm_count){
    gptimer_alarm_config_t timer_config = {
        ///Sets the alarm count to the current index of the ISR array
        .alarm_count    =  alarm_count >= 0 ? alarm_count : -alarm_count,

        ///Sets the timer to reset to 0 when auto reloading
        .reload_count   = 0,

        ///Enables auto reloading
        .flags.auto_reload_on_alarm = true
    };

    ///Writes the config to the timer, does not start it
    gptimer_set_alarm_action(ISR->timer, &timer_config);
}

/// @brief Initiates the timer and attaches its handler to the ISR
/// @param ISR The ISR being used 
/// @return ESP_ERR from gptimer_new_timer, gptimer_register_event_callbacks, and gptimer_enable
static esp_err_t timer_init(ISR_t *ISR){
    gptimer_config_t cfg = {
        ///The connects the timer to the 80Mhz default clock
        .clk_src        = GPTIMER_CLK_SRC_DEFAULT,

        ///Have the timer count upwards
        .direction      = GPTIMER_COUNT_UP,

        ///what frequency should the timer run at
        .resolution_hz  = TIMER_HZ/*======================================================*/

    };

    ///Allocate one of the hardware timers and stores its handler in the ISR struct
    esp_err_t err = gptimer_new_timer(&cfg, &ISR->timer);

    ///If the gptimer was not allocated correctly return an error
    if(err != ESP_OK) return err;

    ///Create a callback for the timer
    ///This is the function the timer calls when the alarm triggers
    gptimer_event_callbacks_t callback = { .on_alarm = ISR_Callback};

    ///Register the callback to the timer and pass ISR as the ctx parameter
    err = gptimer_register_event_callbacks(ISR->timer, &callback, ISR);

    ///Power on and enable the timers state
    ///This does not start it
    ///Then return its err
    return gptimer_enable(ISR->timer);
}


/*======================================================*/
/*ISR                                                   */
/*======================================================*/

/// @brief The specific ISR 
/// @param timer The timer the ISR is using
/// @param ev Event data from the timer, uint64_t alarm_value, uin64_t count_value 
/// @param ctx The ISR Struct passed in when the ISR_Callback is registered
static inline void IRAM_ATTR ISR_Callback(gptimer_handle_t timer, const gptimer_alarm_event_data_t *ev, void *ctx){

    ///Event data is the timer count when the alarm triggered
    ///     ev->count_value
    ///Event data is the alarm value that triggered the alarm
    ///     ev->alarm_value
    ///Both are uint64_t
    ///
    ///Since the alarm value = alarm count which is set by the ISR array
    ///ev->alarm_value = ISR->array[ISR->array_index]
    ///The ev->alarm_value option should be faster as its a single address whereas ISR->array[ISR->array_index] is a pointer to an array that then needs to be indexed
    ///Both should be O(1) but no addressing addition needs to happen in the ev option
    ///ISR->array_index still needs to be accessed so it can be passed into the ISR_Function
    
    ///Checked
    ///ev->alarm_value is faster because ISR->array[index] as array is a pointer so 2 memory lookups are needed
    ///1st it finds the array pointer address then the index after that address

    ///Since ctx is passed in as a void pointer it needs to be cast to an ISR_t pointer
    ISR_t *ISR = (ISR_t*) ctx;

    if(ISR->repeating_count == 0){
        ///Once the ISR has finished the array, stop the timer
        if(ISR->array_index >= ISR->array_size){
            gptimer_stop(timer);
            ISR->running = false;
            ISR->end_function(ISR->end_arg);
            return;
        }

        uint32_t array_index  = ISR->array_index;

        ISR->function(ISR->array[array_index], array_index, ISR->arg);

        ISR->array_index++;

        set_next_timer(ISR, ISR->array[array_index]);
    }
    else{//For when their is a repeating value after the array
        ///If the the array is still being indexed over do the normal method
        if(ISR->array_index < ISR->array_size){
            uint32_t array_index  = ISR->array_index;

            ISR->function(ISR->array[array_index], array_index, ISR->arg);

            ISR->array_index++;

            set_next_timer(ISR, ISR->array[array_index]);
        }else{
            if(ISR->repeating_count > 0){
                ISR->function(ISR->repeating_value, 0, ISR->arg);
                ISR->repeating_value--;
                set_next_timer(ISR, ISR->repeating_value);
            }else{
                gptimer_stop(timer);
                ISR->running = false;
                ISR->end_function(ISR->end_arg);
                return;
            }
            
        }
    }
    
}

/*======================================================*/
/*ISR Creation                                          */
/*======================================================*/

/// @brief Creates and initializes an ISR timer but does not start it
/// @param ISR The ISR being initialized
/// @param callback The ISR function called on alarm
/// @param array The array the ISR indexes over
/// @param array_len The length of the array the ISR indexes over
/// @return ESP_OK if the ISR Timer successfully initialized, otherwise the ESP_ERR from timer_init
esp_err_t create_timer_ISR(ISR_t *ISR, ISR_Function callback, void *arg, ISR_END_Function end, void *end_arg, int32_t *array, uint32_t array_len, int32_t repeating_value, uint32_t repeating_count){
    
    ///Initialize the ISR
    *ISR = (ISR_t) {
        .array = array,
        .array_index = 0,
        .array_size = array_len,
        .function = callback,
        .arg = arg,
        .end_function = end,
        .end_arg = end_arg,
        .repeating_value = repeating_value,
        .repeating_count = repeating_count,
        .running = false
    };

    ///Initialize the timer
    esp_err_t err = timer_init(ISR);
    
    ///If the timer failed to initialize set the ISR to not initialized
    if(err != ESP_OK){
        ISR->intialized = false;
    }
    
    ISR->intialized = true;
    return err;
}

/*======================================================*/
/*ISR Start and Stop                                    */
/*======================================================*/


/// @brief Starts the ISR at whatever point it is currently at
/// @param ISR The ISR being started
/// @return The ESP_ERR from the motor running or from the gptimer failing to start
esp_err_t resume_ISR_timer(ISR_t *ISR){

    ///Disable and enable interrupts when checking its state so the interrupt wont finish during the check
    uint32_t irq = irq_save();
    ///If the ISR timer is already running return an invalid state
    if(ISR->running){
        return ESP_ERR_INVALID_STATE;
    }

    ///Set the motor state to running so another start cant happen
    ISR->running = true;
    irq_restore(irq);

    ///Set the timers count to 0
    gptimer_set_raw_count(ISR->timer, 0);

    ///Load the first timer
    set_next_timer(ISR, ISR->array[ISR->array_index]);

    ///Start the timer
    esp_err_t err = gptimer_start(ISR->timer);

    ///If the timer failed to start set the ISR to not running
    if(err != ESP_OK){
        ISR->running = false;
    }

    return err;
}

/// @brief Pauses the ISR does not reset any values, this should be called inconjunction with a stop command for whatever the ISR_Function is
/// @param ISR The ISR being stopped
void pause_ISR_timer(ISR_t *ISR){
    ///Disable interrupts so stopping happens first
    uint32_t irq = irq_save();

    if(ISR->running){
        gptimer_stop(ISR->timer);
        ISR->running = false;
    }

    irq_restore(irq);
}

/// @brief Fully initializes and starts an ISR timer
/// @param ISR The ISR being initialized and started
/// @param callback The ISR Function called on alarm
/// @param array The array the ISR indexes over
/// @param array_len The length of the array the ISR indexes over
/// @return The ESP_ERR values from create_timer_ISR and resume_ISR_timer
esp_err_t start_ISR(ISR_t *ISR, ISR_Function callback, void *arg, ISR_END_Function end, void *end_arg, int32_t *array, uint32_t array_len, int32_t repeating_value, uint32_t repeating_count){
    esp_err_t err = create_timer_ISR(ISR, callback, arg, end, end_arg, array, array_len, repeating_value, repeating_count);

    if(err != ESP_OK){
        return err;
    }

    err = resume_ISR_timer(ISR);

    return err;
}
