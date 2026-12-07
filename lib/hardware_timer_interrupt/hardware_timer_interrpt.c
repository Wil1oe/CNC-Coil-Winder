#include "hardware_timer_interrupt.h"

static bool ISR_Callback(gptimer_handle_t timer, const gptimer_alarm_event_data_t *ev, void *ctx);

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

/// @brief Shortest allowed step period in timer ticks (10 MHz / 20 kHz = 500 ticks = 50 us)
#define MIN_PERIOD_TICKS (TIMER_HZ / MAX_STEP_HZ)

static inline void IRAM_ATTR set_next_timer(ISR_t *ISR, int32_t alarm_count){
    //Use 64 bit so -INT32_MIN can't overflow
    int64_t ticks = (alarm_count >= 0) ? (int64_t)alarm_count : -(int64_t)alarm_count;
    if(ticks < MIN_PERIOD_TICKS) ticks = MIN_PERIOD_TICKS;

    gptimer_alarm_config_t timer_config = {
        .alarm_count    =   (uint64_t) ticks,
        .reload_count   =   0,
        .flags.auto_reload_on_alarm = true
    };

    gptimer_set_alarm_action(ISR->Timer, &timer_config);
}

/// @brief The period for the step the ISR is about to take: from the array first, then the repeating value
static inline int32_t IRAM_ATTR next_period(const ISR_t *ISR){
    return (ISR->Array_Index < ISR->Array_Length) ? ISR->Timer_Period_Array[ISR->Array_Index] : ISR->Repeating_Value;
}

static esp_err_t timer_init(ISR_t *ISR){
    gptimer_config_t cfg = {
        .clk_src        =   GPTIMER_CLK_SRC_DEFAULT,
        .direction      =   GPTIMER_COUNT_UP,
        .resolution_hz  =   TIMER_HZ
    };

    esp_err_t err = gptimer_new_timer(&cfg, &ISR->Timer);
    if(err != ESP_OK) return err;

    gptimer_event_callbacks_t callback = {
        .on_alarm = ISR_Callback
    };

    err = gptimer_register_event_callbacks(ISR->Timer, &callback, ISR);
    if(err != ESP_OK) return err;

    return gptimer_enable(ISR->Timer);
}

/*======================================================*/
/*ISR                                                   */
/*======================================================*/

/// @brief One alarm = one step. Walks the period array, then the repeating value, then asks End_Function for the next segment
static bool IRAM_ATTR ISR_Callback(gptimer_handle_t timer, const gptimer_alarm_event_data_t *ev, void *ctx){
    (void) ev;
    ISR_t *ISR = (ISR_t*) ctx;

    //1. Take the step for this alarm
    ISR->Function(ISR->Function_Arg);

    //2. Move forward one step in the segment
    if(ISR->Array_Index < ISR->Array_Length){
        ISR->Array_Index++;
    }else if(ISR->Repeating_Count > 0){
        ISR->Repeating_Count--;
    }

    //3. Segment finished: ask for the next one, stop if there is none
    if(ISR->Array_Index >= ISR->Array_Length && ISR->Repeating_Count == 0){
        if(ISR->End_Function == NULL || !ISR->End_Function(ISR->End_Function_Arg)){
            gptimer_stop(timer);
            ISR->Status &= ~(1u);
            return false;
        }
    }

    //4. Schedule the next step
    set_next_timer(ISR, next_period(ISR));
    return false;
}

/*======================================================*/
/*ISR Creation                                          */
/*======================================================*/

esp_err_t create_timer_ISR(ISR_t *ISR, ISR_Function callback, void *arg, ISR_END_Function end_callback, void *end_arg){
    //Bit 1 set means this ISR_t already owns a hardware timer, don't make a second one
    if(ISR->Status & (1u << 1)) return ESP_ERR_INVALID_STATE;

    *ISR = (ISR_t) {
        .Function = callback,
        .Function_Arg = arg,
        .End_Function = end_callback,
        .End_Function_Arg = end_arg,
        .Status = 0u
    };

    esp_err_t err = timer_init(ISR);
    if(err == ESP_OK) ISR->Status |= (1u << 1);

    return err;
}

bool IRAM_ATTR ISR_load_segment(ISR_t *ISR, int32_t *periods, uint32_t len, int32_t repeating_val, uint32_t repeating_count){
    if(len == 0 && repeating_count == 0) return false;

    ISR->Timer_Period_Array = periods;
    ISR->Array_Index = 0;
    ISR->Array_Length = len;
    ISR->Repeating_Value = repeating_val;
    ISR->Repeating_Count = repeating_count;
    return true;
}

/*======================================================*/
/*ISR Start and Stop                                    */
/*======================================================*/

esp_err_t Stop_ISR_Timer(ISR_t *ISR){
    esp_err_t err = ESP_OK;
    uint32_t irq = irq_save();
    if(ISR->Status & 1u){
        err = gptimer_stop(ISR->Timer);
        ISR->Status &= ~(1u);
    }
    irq_restore(irq);
    return err;
}

esp_err_t start_ISR_timer(ISR_t *ISR){
    if(!(ISR->Status & (1u << 1))) return ESP_ERR_INVALID_STATE;                        //no timer yet
    if(ISR->Array_Index >= ISR->Array_Length && ISR->Repeating_Count == 0) return ESP_ERR_INVALID_STATE;  //nothing loaded

    uint32_t irq = irq_save();
    if(ISR->Status & 1u){
        irq_restore(irq);
        return ESP_ERR_INVALID_STATE;
    }
    ISR->Status |= 1u;
    irq_restore(irq);

    gptimer_set_raw_count(ISR->Timer, 0);
    set_next_timer(ISR, next_period(ISR));

    esp_err_t err = gptimer_start(ISR->Timer);
    if(err != ESP_OK) ISR->Status &= ~(1u);

    return err;
}
