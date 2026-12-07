#ifndef PIN_CONTROL_H
#define PIN_CONTROL_H

#include "driver/dedic_gpio.h"
#include "driver/gpio.h"
#include "hal/dedic_gpio_cpu_ll.h"
#include "esp_attr.h"


#define MAX_PINS_PER_BUNDLE 2
#define WRITE_LOW 0x0
#define WRITE_HIGH 0xFFFFFFFFu

//Use dedic_gpio_cpu_ll_write_mask(mask, WRITE_LOW or WRITE_HIGH) to write the pin

typedef enum {
    INPUT,
    OUTPUT
} PINMODE;

typedef enum {
    PULLDOWN,
    PULLUP,
    BOTH,
    NONE
} PULLMODE;

typedef struct {
    dedic_gpio_bundle_handle_t handle;

    uint32_t    whole_bundle_mask;

    uint8_t     offset;

    uint32_t    pin1_mask;

    uint32_t    pin2_mask;

    /// @brief Bit 0: Bundle initialized, Bit 1: Output = 1, Input = 0, Bit 2: One pin = 0, two pins = 1
    uint8_t     status;

} gpio_bundle;

typedef void (*GPIO_ISR_FUNCTION)(void *arg);

typedef struct {
    GPIO_ISR_FUNCTION function;

    void *function_arg;
} GPIO_ISR_ARG;

/// @brief Use the Dedicated Hardware Registers to Write to a Setup Pin
/// @param mask The pin mask, if 2 pins are being written use the whole bundle mask
/// @param value WRITE_HIGH or WRITE_LOW
static inline void write_pin(uint32_t mask, uint32_t value){
    dedic_gpio_cpu_ll_write_mask(mask, value);
}

static inline uint8_t read_pin(gpio_bundle bundle){
    uint32_t in_values = dedic_gpio_cpu_ll_read_in();
    return in_values & bundle.whole_bundle_mask;
}

gpio_bundle init_gpio_bundle(const int *gpio_pins, size_t pin_count, PINMODE pinmode, PULLMODE pullmode);

void attach_interrupt(uint32_t pin_num, gpio_int_type_t interrupt_type, GPIO_ISR_ARG *interrupt_arg);

void dettach_interrupt(uint32_t pin_num);

void enable_interrupt(uint32_t pin_num);

void disable_interrupt(uint32_t pin_num);

void disable_interrupt_safe(uint32_t pin_num);

#endif