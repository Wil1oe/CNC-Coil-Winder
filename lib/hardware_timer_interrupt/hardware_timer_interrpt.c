#include "hardware_timer_interrupt.h"

static inline uint32_t irq_save(void){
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

static inline void IRAM_ATTR set_next_timer(ISR_t *ISR, int32_t alarm_count){
    gptimer_alarm_config_t timer_config = {
        .alarm_count    =   alarm_count >= 0 ? alarm_count : -alarm_count,
        
        .reload_count   =   0,

        .flags.auto_reload_on_alarm = true
    };

    gptimer_set_alarm_action(ISR->Timer, &timer_config);
}

static esp_err_t timer_init(ISR_t *ISR){
    gptimer_config_t cfg = {
        .clk_src        =   GPTIMER_CLK_SRC_DEFAULT,

        .direction      =   GPTIMER_COUNT_UP,

        .resolution_hz  =   TIMER_HZ
    };

    esp_err_t err = gptimer_new_timer(&cfg, &ISR->Timer);

    if(err != ESP_OK) return err;

    gptimer_event_callbacks_t callback;

    if(ISR->Status >> 2){
        callback.on_alarm = ISR_Callback_Repeating;
    }else{
        callback.on_alarm = ISR_Callback_Non_Repeating;
    }

    err = gptimer_register_event_callbacks(ISR->Timer, &callback, ISR);

    return gptimer_enable(ISR->Timer);
}

/*======================================================*/
/*ISR                                                   */
/*======================================================*/

/// @brief 
/// @param timer 
/// @param ev 
/// @param ctx A void pointer that is decided when the ISR is created, in this case its the ISR struct used to create the timer 
/// @return 
static inline void IRAM_ATTR ISR_Callback_Repeating(gptimer_handle_t timer, const gptimer_alarm_event_data_t *ev, void *ctx){
    ISR_t *ISR = (ISR_t*) ctx;

    if(ISR->Array_Index < ISR->Array_Length){
        ISR->Function(ev->alarm_value, ISR);
        ISR->Array_Index++;
        set_next_timer(ISR, ISR->Timer_Period_Array[ISR->Array_Index]);
    }
    else if (ISR->Repeating_Count > 0){
        ISR->Function(INT32_MIN, ISR);
        ISR->Repeating_Count--;
        set_next_timer(ISR, ISR->Repeating_Value);
    }
    else{
        gptimer_stop(timer);
        ISR->End_Function(ISR->End_Function_Arg);
        //And the status with 1111 1110 to set bit 0 to 0 so set the ISR to not running
        ISR->Status &= ~(1u);
        return;
    }
}

static inline void IRAM_ATTR ISR_Callback_Non_Repeating(gptimer_handle_t timer, const gptimer_alarm_event_data_t *ev, void *ctx){
    ISR_t *ISR = (ISR_t*) ctx;
    
    if(ISR->Array_Index < ISR->Array_Length){
        ISR->Function(ev->alarm_value, ISR);
        ISR->Array_Index++;
        set_next_timer(ISR, ISR->Timer_Period_Array[ISR->Array_Index]);
    }
    else{
        gptimer_stop(timer);
        ISR->End_Function(ISR->End_Function_Arg);
        //And the status with 1111 1110 to set bit 0 to 0 so set the ISR to not running
        ISR->Status &= ~(1u);
        return;
    }
}

/*======================================================*/
/*ISR Creation                                          */
/*======================================================*/

esp_err_t create_timer_ISR(ISR_t *ISR, ISR_Function callback, void *arg, ISR_END_Function end_callback, void *end_arg, int32_t *pulse_array, uint32_t array_len, int32_t repeating_val, uint32_t repeating_count){
    *ISR = (ISR_t) {
        .Timer_Period_Array = pulse_array,
        .Array_Index = 0,
        .Array_Length = array_len,
        .Function = callback,
        .Function_Arg = arg,
        .End_Function = end_callback,
        .End_Function_Arg = end_arg,
        .Repeating_Value = repeating_val,
        .Repeating_Count = repeating_count,
        .Status = 0u
    };

    ///Need to set the status
    ///bit 0 is running
    ///bit 1 is initialized
    ///bit 2 is repeating
    ///Set bit 2 now, set bit 1 at the end of this function

    ///Set the repeating bit to 0 if repeating count is 0 otherwise set it to 1
    ISR->Status = (repeating_count == 0) ? ISR->Status & ~(1u << 2) : ISR->Status | (1u << 2);

    esp_err_t err = timer_init(ISR);

    if(err == ESP_OK) ISR->Status |= (1u << 1);

    return err;
}

/*======================================================*/
/*ISR Start and Stop                                    */
/*======================================================*/

esp_err_t Stop_ISR_Timer(ISR_t *ISR){
    esp_err_t err;
    uint32_t irq = irq_save();
    if(ISR->Status & 1u){
        err = gptimer_stop(ISR->Timer);
        ISR->Status &= ~(1u);
    }
    irq_restore(irq);
    return err;
}

esp_err_t start_ISR_timer(ISR_t *ISR){
    uint32_t irq = irq_save();

    if(ISR->Status & 1u){
        return ESP_ERR_INVALID_STATE;
    }

    ISR->Status |= 1u;
    irq_restore(irq);

    gptimer_set_raw_count(ISR->Timer, 0);

    set_next_timer(ISR, ISR->Timer_Period_Array[ISR->Array_Index]);

    esp_err_t err = gptimer_start(ISR->Timer);

    if(err != ESP_OK){
        ISR->Status &= ~(1u);
    }
    
    return err;
}



