#include "led.h"
#include "motor.h"
#include "stm32f446xx_gpio_mort.h"
#include "stm32f446xx_timer_mort.h"

#define LED_TEST_TIME_US 1000000

struct TestLEDPin
{
    uint32_t port;
    uint32_t mask;
};

// Test order: LED10 (maximum air) down to LED1 (minimum air).
static const struct TestLEDPin testLEDs[10] =
{
    {GPIOD_BASE_MORT, 0x08}, // LED10: PD3
    {GPIOG_BASE_MORT, 0x04}, // LED9: PG2
    {GPIOG_BASE_MORT, 0x08}, // LED8: PG3
    {GPIOE_BASE_MORT, 0x04}, // LED7: PE2
    {GPIOE_BASE_MORT, 0x10}, // LED6: PE4
    {GPIOE_BASE_MORT, 0x08}, // LED5: PE3
    {GPIOD_BASE_MORT, 0x80}, // LED4: PD7
    {GPIOD_BASE_MORT, 0x40}, // LED3: PD6
    {GPIOD_BASE_MORT, 0x20}, // LED2: PD5
    {GPIOD_BASE_MORT, 0x10}  // LED1: PD4
};

int main(void)
{
    uint32_t i;

    initTimer2();
    initFan();
    initMotor();
    initAirLEDs();

    while(1)
    {
        for(i = 0; i < 10; i++)
        {
            writeGpioOutput(testLEDs[i].port, testLEDs[i].mask, 1);
            delayMicroseconds(LED_TEST_TIME_US);
            writeGpioOutput(testLEDs[i].port, testLEDs[i].mask, 0);
        }
    }
}
