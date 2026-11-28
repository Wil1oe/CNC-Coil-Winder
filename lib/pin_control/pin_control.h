#ifndef PIN_CONTROL_H
#define PIN_CONTROL_H

#include <stdint.h>
#include <stdbool.h> 

#define REG(addr) (*(volatile uint32_t *)(addr))


//--------ENABLE OUTPUT DRIVERS--------------------//

//This is the actual output driver on/off registe, DO NOT TOUCH THIS
#define GPIO_ENABLE REG(0x60004020)

//By setting a bit at the address to 1 you change that pin to OUTPUT
//Turns on the output driver for the GPIO output driver for the pin
///1u << n where n is the pin number
#define GPIO_ENABLE_W1TS REG(0x60004024)

//By setting a bit at the address to 1 you change that pin to INPUT
//Turns off the output driver for the GPIO output driver for the pin
///1u << n where n is the pin number
#define GPIO_ENABLE_W1TC REG(0x60004028)


//--------IO MUX---Physical Pad Setup---One register per pin-----//

#define IO_MUX_GPIO(n) REG(0x60009004 + 4u * (n))
/*
*   Bit fields
*   bits 14:12 => MCU_SEL: 3 bits (0-7) => mask 0x7000
*       Function 1: General purpose, routes the pins to the GPIO matrix
*       Function 0/2: When you want to use the pins default function or want to route it to SPI flash at high spee
*   bits 11:10 => FUN_DVR : 2 bits (0-3)
*       Defines how much current the output driver can supply
*       0->5mA, 1->10mA, 2->20mA, 3->40mA
*       Defaults to 2 (we can ignore this)
*   bit 9 => FUN_IE => 0x200
*       Enables or disables the input buffer. The input buffer is needed to read the pin
*       1->Input buffer on, 0->Input buffer off
*   bit 8 => FUN_WPU => 0x100
*       Enables the internal pull up (connects the pin to 3.3V through 45kΩ)
*       1->Enabled, 0->Disabled
*   bit 7 => FUN_WPD => 0x80
*       Enables the internal pull down (connects the pin to GRND through 45kΩ)
*       1->Enabled, 0->Disabled
*/


#define FUN_WPD (1u << 7) //Bit shift 0001 left 7 times, needs a unsigned int
#define FUN_WPU (1u << 8)
#define FUN_IE  (1u << 9)


#define MCU_SEL_MASK (0x7000u)
#define MCU_SEL_GPIO (1u << 12)

//-------------GPIO Function---What drives the pin--------------//

//The register of the individual pin we want to set
#define GPIO_FUNC_OUT_SEL(n) REG(0x60004554 + 4u *(n))

/*
*   Bit fields
*   bits 7:0 => OUT_SEL
*       What output driver is being routed to the pin
*       use the Peripheral Signal List or the ESP-IDF macros for 0-127 as these are specific things
*       128 is a plain GPIO pin that the registers can control directly
*   bit 8: => INV_SEL
*       Invert the output of the pin
*       1->Inverted, 0->Normal
*       This can be left as 0
*   bit 9: => OEN_SEL
*       How the output driver is switched on and off
*       1->Controlled in software through GPIO_ENABLE_REG
*       0->Control via external hardware, I2C SDA/SLC, half-duplex SPI
*
*   For a plain GPIO pin set use 128 (0x80) and set bit 9 to 1
*/

//These will be put at each pin register found with GPIO_FUNC_OUT_SEL
#define GPIO_FUNC_SIMPLE (0x80u)
#define OEN_SEL (1u << 9)

//-----------------Per Pin Settings---------------------//
/*
*   bit 2 => Pad Driver
*       What the output driver does when the pin is pushed high
*       0->Drives it to 3.3V
*       1->Leaves the pin floating
*   Others are used for interupts, syncronization
*/

//The settings register of the pin
#define GPIO_PIN_SETTING(n) REG(0x60004074 + 4u*(n))

///AND this with the registers current value to set it to Driven
#define GPIO_PIN_DRIVE 0xFFFBu

///OR this with the registers current value to set it to Floating
#define GPIO_PIN_FLOAT 0x0004u


//----------------READING PIN VALUES-------------------//
/*
*   Writing to the GPIO read register does nothing 
*   FUN_IE must be 1 for the pins bit to work
*   Can read the written output level
*   bits 21:0 are GPIO pins 0 through 21
*/
#define GPIO_READ REG(0x6000403C)


//---------------WRITING PIN VALUES--------------------//
///DO NOT USE
#define GPIO_OUT REG(0x60004004)
///Every bit set to 1 sets the respetive pin high
/// 1u << n
#define GPIO_OUT_W1TS REG(0x60004008)

///Every bit set to 1 sets the respetive pin low
/// 1u << n
#define GPIO_OUT_W1TC REG(0x6000400C)

//IO_MUX_GPIO(pin) FOR OUTPUT PinMode
/*
    Disable input buffer with a 0 at bit 9
    Disable the internal pullup and pull down, set bits 8 and 7 to 0
    Use the MCU_SEL_MASK and MCU_SEL_GPIO macros to set the pin to route to the GPIO Matrix

    bits 7,8,9 need to be 0, then the rest are 1 so the value can AND with the registers current value to only change the needed bits to 0

    ~(FUN_WPD | FUN_WPU | FUN_IE) => This will give bits 7,8,9 as 1, then invert them, then AND with the registers values to set the values to 0

    AND ~MCU_SEL_MASK with the register's values to set bits 14:12 to 0 while keeping the rest the same
    then OR MCU_SEL_GPIO to set bit 12 to 1
*/

//GPIO_FUNC_OUT_SEL(n) FOR OUTPUT PinMode
/*
    Set the pins driving bits 7:0 to 128 using the GPIO_FUNC_SIMPLE Macro, so its a simple register driven pin
    AND this with OEN_SEL to set the pins output driver to be softwre controlled
    GPIO_FUNC_OUT_SEL(n) = GPIO_FUNC_SIMPLE | OEN_SEL
*/

//GPIO_PIN_SETTING(n) FOR OUTPUT PinMode
/*
    Connect the pin to 3.3v when its pushed high
    GPIO_PIN_SETTING(n) &= GPIO_PIN_DRIVE
*/

//---------------Pull Mode--------------//

typedef enum {
    pulldown,
    pullup,
    none
} pullmode;

typedef enum {
    input,
    output
} pin_mode;


void setPinModeOutput(uint32_t pin);

void setPinModeInput(uint32_t pin, pullmode mode);

inline int readPin(uint32_t pin);

inline void writePin(uint32_t pin, bool value);

void pinMode(uint32_t pin, pin_mode mode, pullmode pull); //Potentially rewrite this code in C++ to overload this to allow for not including the pull mode

#endif