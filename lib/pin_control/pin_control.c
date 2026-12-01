#include "pin_control.h"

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

static inline void IRAM_ATTR GPIO_ISR(void *arg){
    GPIO_ISR_ARG *ISR_arg = (GPIO_ISR_ARG*) arg;

    ISR_arg->function(ISR_arg->function_arg);
}

/// @brief Use the Dedicated Hardware Registers to Write to a Setup Pin
/// @param mask The pin mask, if 2 pins are being written use the whole bundle mask
/// @param value WRITE_HIGH or WRITE_LOW
inline void write_pin(uint32_t mask, bool value){
    dedic_gpio_cpu_ll_write_mask(mask, value);
}

inline uint8_t read_pin(gpio_bundle bundle){
    uint32_t in_values = dedic_gpio_cpu_ll_read_in();
    return in_values & bundle.whole_bundle_mask;
}

// const in *gpio_pins is an array {12, 13, 14} where the numbers are the pin numbers

gpio_bundle init_gpio_bundle(const int *gpio_pins, size_t pin_count, PINMODE pinmode, PULLMODE pullmode){

    uint32_t pin1_offset = gpio_pins[0];

    gpio_config_t io_cfg = {
        .pin_bit_mask = (pin_count == (size_t) 1) ? 1ull << pin1_offset : ((1ull << pin1_offset) | (1ull << gpio_pins[1])),
        .mode = (pinmode == INPUT) ? GPIO_MODE_INPUT : GPIO_MODE_OUTPUT,
        .pull_up_en = ((pullmode == PULLUP) ||(pullmode == BOTH)) ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
        .pull_down_en = ((pullmode == PULLDOWN) || (pullmode == BOTH)) ? GPIO_PULLDOWN_ENABLE : GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    gpio_config(&io_cfg);


    ///Create the dedicated GPIO Bundle to attach to the hardware registers
    dedic_gpio_bundle_config_t cfg = {
        .array_size = pin_count,
        .gpio_array = gpio_pins,
        .flags.out_en = (pinmode == OUTPUT) ? 1 : 0,
        .flags.in_en = (pinmode == INPUT) ? 1 : 0
    };

    gpio_bundle bundle;

    bundle.status = 0;
    if(pin_count > 2) return bundle;


    esp_err_t err = dedic_gpio_new_bundle(&cfg, &bundle);
    if(pinmode == OUTPUT){
        err = dedic_gpio_get_out_mask(bundle.handle, &(bundle.whole_bundle_mask));
    }else{
        err = dedic_gpio_get_in_mask(bundle.handle, &(bundle.whole_bundle_mask));
    }
    err = dedic_gpio_get_out_offset(bundle.handle, &(bundle.offset));

    
    

    bundle.pin1_mask = (1 << (bundle.offset + (pin1_offset)));

    bundle.status |= (1u << 1);

    if(pin_count > (size_t) 1) {
        bundle.status |= (1u << 2);
        uint32_t pin2_offset = gpio_pins[1];
        bundle.pin2_mask = (1 << (bundle.offset + (pin2_offset)));
    }

    if(err == ESP_OK) bundle.status |= 1u;

    return bundle;
}

void attach_interrupt(uint32_t pin_num, gpio_int_type_t interrupt_type, GPIO_ISR_ARG *interrupt_arg){
    gpio_set_intr_type((gpio_num_t)pin_num, interrupt_type);
    
    gpio_install_isr_service(0);

    gpio_isr_handler_add((gpio_num_t) pin_num, GPIO_ISR, interrupt_arg);
}

void dettach_interrupt(uint32_t pin_num){
    gpio_isr_handler_remove((gpio_num_t) pin_num);
}

inline void enable_interrupt(uint32_t pin_num){
    gpio_intr_enable((gpio_num_t) pin_num);
}

inline void disable_interrupt(uint32_t pin_num){
    gpio_intr_disable((gpio_num_t) pin_num);
}

inline void disable_interrupt_safe(uint32_t pin_num){
    uint32_t irq = irq_save();
    disable_interrupt(pin_num);
    irq_restore(irq);
}
