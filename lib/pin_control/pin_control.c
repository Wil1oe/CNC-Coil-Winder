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



// const in *gpio_pins is an array {12, 13, 14} where the numbers are the pin numbers

gpio_bundle init_gpio_bundle(const int *gpio_pins, size_t pin_count, PINMODE pinmode, PULLMODE pullmode){
    gpio_bundle bundle = {0};       //status = 0 means "not initialized" if we return early

    if(pin_count == 0 || pin_count > MAX_PINS_PER_BUNDLE) return bundle;

    uint64_t pin_bit_mask = 0;
    for(size_t i = 0; i < pin_count; i++){
        pin_bit_mask |= (1ull << gpio_pins[i]);
    }

    gpio_config_t io_cfg = {
        .pin_bit_mask = pin_bit_mask,
        .mode = (pinmode == INPUT) ? GPIO_MODE_INPUT : GPIO_MODE_OUTPUT,
        .pull_up_en = ((pullmode == PULLUP) ||(pullmode == BOTH)) ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
        .pull_down_en = ((pullmode == PULLDOWN) || (pullmode == BOTH)) ? GPIO_PULLDOWN_ENABLE : GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    if(gpio_config(&io_cfg) != ESP_OK) return bundle;

    ///Create the dedicated GPIO Bundle to attach to the hardware registers
    dedic_gpio_bundle_config_t cfg = {
        .array_size = pin_count,
        .gpio_array = gpio_pins,
        .flags.out_en = (pinmode == OUTPUT) ? 1 : 0,
        .flags.in_en = (pinmode == INPUT) ? 1 : 0
    };
    if(dedic_gpio_new_bundle(&cfg, &bundle.handle) != ESP_OK) return bundle;

    esp_err_t err;
    uint32_t off = 0;
    if(pinmode == OUTPUT){
        err = dedic_gpio_get_out_mask(bundle.handle, &(bundle.whole_bundle_mask));
        if(err == ESP_OK) err = dedic_gpio_get_out_offset(bundle.handle, &off);
        bundle.status |= (1u << 1);
    }else{
        err = dedic_gpio_get_in_mask(bundle.handle, &(bundle.whole_bundle_mask));
        if(err == ESP_OK) err = dedic_gpio_get_in_offset(bundle.handle, &off);
    }
    if(err != ESP_OK) return bundle;

    bundle.offset = (uint8_t) off;

    //Masks are the pin's POSITION in the bundle (0, 1), not its GPIO number
    bundle.pin1_mask = (1u << (off + 0));
    if(pin_count > 1){
        bundle.status |= (1u << 2);
        bundle.pin2_mask = (1u << (off + 1));
    }

    bundle.status |= 1u;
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
