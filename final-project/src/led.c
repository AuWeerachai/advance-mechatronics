#include "config_output.h"
#include "led.h"
#include "game_config.h"
#include "stm32f446xx_gpio_mort.h"

struct LEDPin
{
    uint32_t port;
    uint32_t mask;
};

// Array order is LED1 to LED10, following the WhatsApp wiring image.
static const struct LEDPin airLEDs[AIR_LED_COUNT] =
{
    {GPIOD_BASE_MORT, 0x08}, // LED1: PD3, CN11 pin 40.
    {GPIOG_BASE_MORT, 0x04}, // LED2: PG2, CN11 pin 42.
    {GPIOG_BASE_MORT, 0x08}, // LED3: PG3, CN11 pin 44.
    {GPIOE_BASE_MORT, 0x04}, // LED4: PE2, CN11 pin 46.
    {GPIOE_BASE_MORT, 0x10}, // LED5: PE4, CN11 pin 48.
    {GPIOE_BASE_MORT, 0x08}, // LED6: PE3, CN11 pin 47.
    {GPIOD_BASE_MORT, 0x80}, // LED7: PD7, CN11 pin 45.
    {GPIOD_BASE_MORT, 0x40}, // LED8: PD6, CN11 pin 43.
    {GPIOD_BASE_MORT, 0x20}, // LED9: PD5, CN11 pin 41.
    {GPIOD_BASE_MORT, 0x10}  // LED10: PD4, CN11 pin 39.
};

void initAirLEDs(void)
{
    initGpioAirLEDs();
    writeAirLEDs(0);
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
