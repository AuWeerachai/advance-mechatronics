#include "config_output.h"
#include "led.h"
#include "game_config.h"
#include "stm32f446xx_gpio_mort.h"

struct LEDPin
{
    uint32_t port;
    uint32_t mask;
};

// Array order is LED1 to LED10, from minimum to maximum air after checking the physical order.
static const struct LEDPin airLEDs[AIR_LED_COUNT] =
{
    {GPIOD_BASE_MORT, 0x10}, // LED1: PD4, CN11 pin 39.
    {GPIOD_BASE_MORT, 0x20}, // LED2: PD5, CN11 pin 41.
    {GPIOD_BASE_MORT, 0x40}, // LED3: PD6, CN11 pin 43.
    {GPIOD_BASE_MORT, 0x80}, // LED4: PD7, CN11 pin 45.
    {GPIOE_BASE_MORT, 0x08}, // LED5: PE3, CN11 pin 47.
    {GPIOE_BASE_MORT, 0x10}, // LED6: PE4, CN11 pin 48.
    {GPIOE_BASE_MORT, 0x04}, // LED7: PE2, CN11 pin 46.
    {GPIOG_BASE_MORT, 0x08}, // LED8: PG3, CN11 pin 44.
    {GPIOG_BASE_MORT, 0x04}, // LED9: PG2, CN11 pin 42.
    {GPIOD_BASE_MORT, 0x08}  // LED10: PD3, CN11 pin 40.
};

void initAirLEDs(void)
{
    initGpioAirLEDs();
    writeAirLEDs(0);
}

void initTargetLEDs(void)
{
    initGpioTargetLEDs();
}

void writeTargetLED(uint32_t number, uint32_t value)
{
    if(number == 1)
    {
        writeGpioOutput(GPIOE_BASE_MORT, 0x0400, value); // PE10, CN12 pin 47: top, white wire.
    }
    else if(number == 2)
    {
        writeGpioOutput(GPIOE_BASE_MORT, 0x1000, value); // PE12, CN12 pin 49: middle, green wire.
    }
    else if(number == 3)
    {
        writeGpioOutput(GPIOE_BASE_MORT, 0x4000, value); // PE14, CN12 pin 51: bottom, blue wire.
    }
}

void writeAirLEDs(uint32_t numberOn)
{
    uint32_t i;

    if(numberOn > AIR_LED_COUNT)
    {
        numberOn = AIR_LED_COUNT;
    }
    // Write every LED's state each time; HIGH turns an LED on.
    for(i = 0; i < AIR_LED_COUNT; i++)
    {
        if(i < numberOn)
        {
            writeGpioOutput(airLEDs[i].port, airLEDs[i].mask, 1);
        }
        else
        {
            writeGpioOutput(airLEDs[i].port, airLEDs[i].mask, 0);
        }
    }
}
