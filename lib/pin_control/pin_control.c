#include <pin_control.h>


//--------------HEXCODES----------------//
/*
1111 F
1110 E
1101 D
1100 C
1011 B
1010 A
1001 9
1000 8
0111 7
0110 6
0101 5
0100 4
0011 3
0010 2
0001 1
0000 0
*/




//push 1 into the pin bit at GPIO_ENABLE_W1TS for output and GPIO_ENABLE_W1TC for input

/// @brief Sets the pin mode to output, disables reading the true value of the pin
/// @param pin pin number
void setPinModeOutput(uint32_t pin){

    //Disabling the input buffer, pullup, pulldown, and routing the pin to the GPIO Matrix
    uint32_t temp = IO_MUX_GPIO(pin);

    temp = ~(FUN_WPD | FUN_WPU | FUN_IE) & temp;

    temp = (~MCU_SEL_MASK & temp) | MCU_SEL_GPIO;

    IO_MUX_GPIO(pin) = temp;

    //Set the pin to be register driven and have a software controlled output driver
    GPIO_FUNC_OUT_SEL(pin) = GPIO_FUNC_SIMPLE | OEN_SEL;

    //Set the pin to connect to 3.3V when its set HIGH
    GPIO_PIN_SETTING(pin) &= GPIO_PIN_DRIVE;

    GPIO_ENABLE_W1TS = (1u << pin);
}

//IO_MUX_GPIO(n)
/*
    Enable input buffer with a 1 at bit 9
    Enable either internal pullup, pulldown, or neither, set bit 8 or 7 to 1, or set both to 0

    switch (mode){
        case pulldown:
            FUN_WPD | FUN_IE
            break;
        case pullup:
            FUN_WPU | FUN_IE
            break;
        case none:
            ~(FUN_WPD | FUN_WPU) | FUN_IE
            break;
    }

    Use the MCU_SEL_MASK and MCU_SEL_GPIO macros to set the pin to route to the GPIO Matrix
    AND ~MCU_SEL_MASK with the register's values to set bits 14:12 to 0 while keeping the rest the same
    then OR MCU_SEL_GPIO to set bit 12 to 1
*/
/// @brief Sets the pins mode to input while setting the pullmode
/// @param pin pin number
/// @param mode pullup, pulldown, or none for the internal pull resistor
void setPinModeInput(uint32_t pin, pullmode mode){

    GPIO_ENABLE_W1TC = (1u << pin); 

    //Enabling the desired pullup, and routing the pin to the GPIO Matrix
    uint32_t temp = IO_MUX_GPIO(pin);

    temp |= FUN_IE; 

    //Sets pulldown and pullup off, in the none case and so both cant be active at once
    temp &= ~(FUN_WPD | FUN_WPU);

    switch (mode) {
        case pulldown:
            temp |= FUN_WPD;
            break;
        case pullup:
            temp |= FUN_WPU;
            break;
    }

    temp = (~MCU_SEL_MASK & temp) | MCU_SEL_GPIO;

    IO_MUX_GPIO(pin) = temp;

    //Set the pin to be register driven and have a software controlled output driver
    GPIO_FUNC_OUT_SEL(pin) = GPIO_FUNC_SIMPLE | OEN_SEL;

}


void pinMode(uint32_t pin, pin_mode mode, pullmode pull){
    if(mode == input){
        setPinModeInput(pin, pull);
    }
    else{
        setPinModeOutput(pin);
    }
}

/// @brief Returns 0 or 1 depending pins value, does not perform a check to see if the pin is set as input
/// @param pin pin number
inline int readPin(uint32_t pin){
    //bit shift right the pin number putting the pins value at bit 0, and this with 1 to set all other bits to 0, return this as an int
    //Will return 0 or 1
    return (int) ((GPIO_READ >> pin) & 1u);
}

/// @brief Writes a 1 or 0 value to the pin, does not perform a check if the pin is set as output
/// @param pin pin number
/// @param value 1 or 0 value to be written
inline void writePin(uint32_t pin, bool value){
    if (value) GPIO_OUT_W1TS = 1u << pin; else GPIO_OUT_W1TC = 1u << pin;
}

