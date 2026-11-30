# TO-DO
## driver_motor
Redo write pin, use #include "driver/dedic_gpio.h" instead
- This can do 8 pins max, it assigns hardware registers and is super fast
- Still allows the normal interrupt stuff to work
- Faster option is #include "hal/dedic_gpio_cpu_ll.h"
  - uses an inline function but cannot use the normal esp-idf interrupts, another thing must be used

put pin writing into the step_motor function in drive_motor.c

## GPIO Interrupt
Create hardware_gpio_interrupt
use #include "driver/gpio.h" to attach an interrupt to a gpio pin
pass in a void *arg, this should be a struct with a function pointer and void pointer
this should allow the interrupt to trigger anything

have the pin interrupts disable hardware interrupts using the irq_save(void) and irq_restore found in hardware_timer_interrupt, copy these over
leave this as an option. 

Make two interrupt functions that can be attached as the callback, one with the disable interrupts, one without.

commands to use

### Startup 
```
 gpio_install_isr_service(0);
```
### Attaching
```
///Adds the ISR to the pin with its argument
gpio_isr_handler_add(GPIO_NUM, Interrupt_Function, &Interrupt_Arg);

///Enables the ISR on the pin
gpio_intr_enable(GPIO_NUM);
```
### Detaching
```
///Disables the pin from triggering the ISR
gpio_intr_disable(GPIO_NUM);

///Fully disconnecting the pin from the ISR
gpio_isr_handler_remove(GPIO_NUM);
```

## Homing Switches
Use the GPIO interrupt functions to pass in the stop_motor function from drive motor, with the carriage motor as the argument so it can stop the motor.

Maybe pass in another function that then calls stop_motor function so i can do some other things like tell the system that the homing switch has flipped

## Carriage Drive
Make the carriage drive files using drive_motor
Determine the lead screw pitch
Give a mm to step conversion with remainders calculated
Have create motion_path function, make sure this considers the step remainders.
Have a homing sequence using the homing switches functions

## Spindle
Make the spindle files using drive_motor
Give angle to step conversion with remainders calculated
have create motion_path function, make sure this considers step remainders
