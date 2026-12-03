#include "config_output.h"
#include "led.h"
#include "game_config.h"
#include "stm32f446xx_gpio_mort.h"

struct LEDPin
{
    uint32_t port;  // GPIO port base address
    uint32_t mask;  // one bit selects the output pin
};

// air LEDs from lowest to highest air level
static const struct LEDPin airLEDs[AIR_LED_COUNT] =
{
    {GPIOD_BASE_MORT, 0x10},  // air LED1, PD4
    {GPIOD_BASE_MORT, 0x20},  // air LED2, PD5
    {GPIOD_BASE_MORT, 0x40},  // air LED3, PD6
    {GPIOD_BASE_MORT, 0x80},  // air LED4, PD7
    {GPIOE_BASE_MORT, 0x08},  // air LED5, PE3
    {GPIOE_BASE_MORT, 0x10},  // air LED6, PE4
    {GPIOE_BASE_MORT, 0x04},  // air LED7, PE2
    {GPIOG_BASE_MORT, 0x08},  // air LED8, PG3
    {GPIOG_BASE_MORT, 0x04},  // air LED9, PG2
    {GPIOD_BASE_MORT, 0x08}   // air LED10, PD3
};

// set up the 10 air LEDs and turn them off
void initAirLEDs(void)
{
    initGpioAirLEDs();  // set the air LED pins as outputs
    writeAirLEDs(0);    // start with all 10 off
}

// set up the top, middle and bottom target pins as outputs
void initTargetLEDs(void)
{
    initGpioTargetLEDs();
}

// light the first numberOn air LEDs and turn off the rest
void writeAirLEDs(uint32_t numberOn)
{
    uint32_t i;

    if(numberOn > AIR_LED_COUNT)                                   // # IF the count exceeds the number of LEDs
    {
        numberOn = AIR_LED_COUNT;                                  // limit the count to 10
    }

    for(i = 0; i < AIR_LED_COUNT; i++)
    {
        if(i < numberOn)                                           // # IF this LED is within the requested count
        {
            writeGpioOutput(airLEDs[i].port, airLEDs[i].mask, 1);  // HIGH turns this LED on
        }
        else
        {
            writeGpioOutput(airLEDs[i].port, airLEDs[i].mask, 0);  // LOW turns this LED off
        }
    }
}

// set one target LED, 1 = on and 0 = off
void writeTargetLED(uint32_t number, uint32_t value)
{
    if(number == 1)                                       // # IF target 1, top
    {
        writeGpioOutput(GPIOE_BASE_MORT, 0x0400, value);  // PE10, white wire
    }
    else if(number == 2)                                  // # IF target 2, middle
    {
        writeGpioOutput(GPIOE_BASE_MORT, 0x1000, value);  // PE12, green wire
    }
    else if(number == 3)                                  // # IF target 3, bottom
    {
        writeGpioOutput(GPIOE_BASE_MORT, 0x4000, value);  // PE14, blue wire
    }
}
