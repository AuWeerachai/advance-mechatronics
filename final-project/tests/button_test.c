#include "config_sensor.h"
#include "led.h"
#include "motor.h"
#include "serial.h"
#include "stm32f446xx_gpio_mort.h"
#include "stm32f446xx_rcc_mort.h"
#include "stm32f446xx_timer_mort.h"

#define PORTF_MODER_REGISTER (GPIOF_BASE_MORT + 0x00)
#define PORTF_PUPDR_REGISTER (GPIOF_BASE_MORT + 0x0C)
#define PORTF_IDR_REGISTER   (GPIOF_BASE_MORT + 0x10)
#define PORTF_PIN15_MODE_MASK ((uint32_t)0xC0000000)
#define PORTF_PIN15_PULL_MASK ((uint32_t)0xC0000000)
#define PORTF_PIN15_PULLUP    ((uint32_t)0x40000000)
#define PORTF_PIN15_INPUT_MASK ((uint32_t)0x8000)
#define BUTTON_PRINT_INTERVAL_US 1000000U

// D2 / PF15: switch to Nucleo GND. Released = 1; pressed = 0.
static void initButtonInput(void)
{
    volatile uint32_t * reg_pointer;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOF, ENABLE);
    reg_pointer = (volatile uint32_t *)PORTF_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTF_PIN15_MODE_MASK; // Input: bits 31:30 = 00.
    reg_pointer = (volatile uint32_t *)PORTF_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTF_PIN15_PULL_MASK;
    *reg_pointer = *reg_pointer | PORTF_PIN15_PULLUP; // Pull-up: bits 31:30 = 01.
}

static uint32_t readButtonInput(void)
{
    volatile uint32_t * reg_pointer;

    reg_pointer = (volatile uint32_t *)PORTF_IDR_REGISTER;
    if((*reg_pointer & PORTF_PIN15_INPUT_MASK) != 0)
    {
        return 1;
    }
    return 0;
}

int main(void)
{
    uint32_t now;
    uint32_t raw;
    uint32_t candidate;
    uint32_t stable = 1;
    uint32_t candidateTime;
    uint32_t previousPrint;
    uint32_t presses = 0;
    uint32_t printPending = 1;

    initTimer2();
    initFan(); // Start with fan drive OFF.
    initMotor(); // Start with motor drive OFF.
    initAirLEDs();
    initButtonInput();
    initSerial();
    candidate = readButtonInput();
    candidateTime = readTimer2();
    previousPrint = candidateTime;

    while(1)
    {
        now = readTimer2();
        raw = readButtonInput();
        if(raw != candidate)
        {
            candidate = raw;
            candidateTime = now;
        }
        // Accept a change only after the input stays unchanged for 30 ms.
        if(candidate != stable && now - candidateTime >= START_BUTTON_DEBOUNCE_US)
        {
            stable = candidate;
            if(stable == 0)
            {
                presses = presses + 1;
                writeAirLEDs(1); // LED1 ON while pressed.
            }
            else
            {
                writeAirLEDs(0);
            }
            printPending = 1;
        }
        if((printPending != 0 || now - previousPrint >= BUTTON_PRINT_INTERVAL_US)
           && beginSerialMessage() != 0)
        {
            writeSerialText("Button D2 / PF15 | Raw: ");
            writeSerialNumber(raw);
            if(stable == 0)
            {
                writeSerialText(" | PRESSED");
            }
            else
            {
                writeSerialText(" | RELEASED");
            }
            writeSerialText(" | Press count: ");
            writeSerialNumber(presses);
            writeSerialText("\r\n");
            previousPrint = now;
            printPending = 0;
        }
        serviceSerialOutput();
    }
}
