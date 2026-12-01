// Print the external ADC inputs with the fan and clock motor stopped.
#include "motor.h"
#include "serial.h"
#include "stm32f446xx_rcc_mort.h"
#include "stm32f446xx_timer_mort.h"

#define REG(address) (*(volatile uint32_t *)(address))
#define ADC1_BASE 0x40012000U
#define ADC3_BASE 0x40012200U

struct AnalogPin {
    const char *name;
    uint32_t port, pin, adc, channel;
};

static const struct AnalogPin pins[] = {
    {"PA0",GPIOA_BASE_MORT,0,ADC1_BASE,0}, {"PA1",GPIOA_BASE_MORT,1,ADC1_BASE,1},
    {"PA2",GPIOA_BASE_MORT,2,ADC1_BASE,2}, {"PA3",GPIOA_BASE_MORT,3,ADC1_BASE,3},
    {"PA4",GPIOA_BASE_MORT,4,ADC1_BASE,4}, {"PA5",GPIOA_BASE_MORT,5,ADC1_BASE,5},
    {"PA6",GPIOA_BASE_MORT,6,ADC1_BASE,6}, {"PA7",GPIOA_BASE_MORT,7,ADC1_BASE,7},
    {"PB0",GPIOB_BASE_MORT,0,ADC1_BASE,8}, {"PB1",GPIOB_BASE_MORT,1,ADC1_BASE,9},
    {"PC0",GPIOC_BASE_MORT,0,ADC1_BASE,10}, {"PC1",GPIOC_BASE_MORT,1,ADC1_BASE,11},
    {"PC2",GPIOC_BASE_MORT,2,ADC1_BASE,12}, {"PC3",GPIOC_BASE_MORT,3,ADC1_BASE,13},
    {"PC4",GPIOC_BASE_MORT,4,ADC1_BASE,14}, {"PC5",GPIOC_BASE_MORT,5,ADC1_BASE,15},
    {"PF3",GPIOF_BASE_MORT,3,ADC3_BASE,9}, {"PF4",GPIOF_BASE_MORT,4,ADC3_BASE,14},
    {"PF5",GPIOF_BASE_MORT,5,ADC3_BASE,15}, {"PF6",GPIOF_BASE_MORT,6,ADC3_BASE,4},
    {"PF7",GPIOF_BASE_MORT,7,ADC3_BASE,5}, {"PF8",GPIOF_BASE_MORT,8,ADC3_BASE,6},
    {"PF9",GPIOF_BASE_MORT,9,ADC3_BASE,7}, {"PF10",GPIOF_BASE_MORT,10,ADC3_BASE,8}
};
#define PIN_COUNT (sizeof(pins)/sizeof(pins[0]))
static volatile uint32_t readings[PIN_COUNT];

static void initADC(uint32_t base)
{
    REG(base + 0x0CU) = 0x00ffffffU; // 480 cycles per channel, 10 through 15.
    REG(base + 0x10U) = 0x3fffffffU; // 480 cycles per channel, 0 through 9.
    REG(base + 0x08U) = 1U;
}

static uint32_t convert(uint32_t base)
{
    REG(base + 0x08U) |= 0x40000000U;
    while((REG(base) & 2U) == 0) {}
    return REG(base + 0x4CU);
}

int main(void)
{
    initTimer2();
    initFan();
    writeFanDuty(0);
    initMotor();
    writeMotorPower(0);
    initSerial();
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_GPIOB |
                           RCC_AHB1Periph_GPIOC | RCC_AHB1Periph_GPIOF, ENABLE);
    for(uint32_t i = 0; i < PIN_COUNT; i++)
    {
        // PF6 is the motor enable. Keep it actively LOW during the scan.
        if(pins[i].port == GPIOF_BASE_MORT && pins[i].pin == 6U) continue;
        uint32_t mask = 3U << (2U * pins[i].pin);
        REG(pins[i].port) |= mask;
        REG(pins[i].port + 0x0CU) &= ~mask;
    }
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1 | RCC_APB2Periph_ADC3, ENABLE);
    REG(0x40012304U) = 0x10000U;
    initADC(ADC1_BASE);
    initADC(ADC3_BASE);
    delayMicroseconds(10);
    uint32_t lastRead = 0, lastPrint = 0;
    while(1)
    {
        uint32_t now = readTimer2();
        if(now - lastRead >= 10000U)
        {
            lastRead = now;
            for(uint32_t i = 0; i < PIN_COUNT; i++)
            {
                uint32_t adc = pins[i].adc;
                REG(adc + 0x34U) = pins[i].channel;
                convert(adc); // Discard first conversion after switching channels.
                readings[i] = convert(adc);
            }
        }
        if(now - lastPrint >= 250000U && beginSerialMessage())
        {
            lastPrint = now;
            writeSerialText("ADC ");
            for(uint32_t i = 0; i < PIN_COUNT; i++)
            {
                writeSerialText(pins[i].name);
                writeSerialText("=");
                writeSerialNumber(readings[i]);
                writeSerialText(" ");
            }
            writeSerialText("\r\n");
        }
        serviceSerialOutput();
    }
}
