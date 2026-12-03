// configs, led api and gpio driver
#include "config_output.h"
#include "led.h"
#include "game_config.h"
#include "stm32f446xx_gpio_mort.h"

// gpio port and pin mask for one led
struct LEDPin
{
    // port base address
    uint32_t port;
    // pin bit mask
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

// set up the air bar leds, all off
void initAirLEDs(void)
{
    // leds as outputs
    initGpioAirLEDs();
    // start with none lit
    writeAirLEDs(0);
}

// set up the three target leds
void initTargetLEDs(void)
{
    // pins as outputs
    initGpioTargetLEDs();
}

// turn target led 1-3 on or off
void writeTargetLED(uint32_t number, uint32_t value)
{
    // top led
    if(number == 1)
    {
        writeGpioOutput(GPIOE_BASE_MORT, 0x0400, value); // PE10, CN12 pin 47: top, white wire.
    }
    // middle led
    else if(number == 2)
    {
        writeGpioOutput(GPIOE_BASE_MORT, 0x1000, value); // PE12, CN12 pin 49: middle, green wire.
    }
    // bottom led
    else if(number == 3)
    {
        writeGpioOutput(GPIOE_BASE_MORT, 0x4000, value); // PE14, CN12 pin 51: bottom, blue wire.
    }
}

// light the first n air leds, rest off
void writeAirLEDs(uint32_t numberOn)
{
    // loop counter
    uint32_t i;

    // cap at the number of leds
    if(numberOn > AIR_LED_COUNT)
    {
        // clamp
        numberOn = AIR_LED_COUNT;
    }
    // Write every LED's state each time; HIGH turns an LED on.
    for(i = 0; i < AIR_LED_COUNT; i++)
    {
        // this one should be lit
        if(i < numberOn)
        {
            // on
            writeGpioOutput(airLEDs[i].port, airLEDs[i].mask, 1);
        }
        // past the count
        else
        {
            // off
            writeGpioOutput(airLEDs[i].port, airLEDs[i].mask, 0);
        }
    }
}
