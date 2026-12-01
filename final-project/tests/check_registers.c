#define _GNU_SOURCE
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <sys/mman.h>
#include "stm32f446xx_rcc_mort.h"
#include "stm32f446xx_gpio_mort.h"
#include "stm32f446xx_adc_mort.h"
#include "stm32f446xx_dma_controller_mort.h"
#include "stm32f446xx_timer_mort.h"
#include "sensors.h"
#include "ball_height_control.h"
#include "motor.h"
#include "fan_control.h"
#include "config_output.h"
#include "led.h"

#define REG(a) (*(volatile uint32_t *)(uintptr_t)(a))
static uint32_t ahbClock, apbClock, apb1Clock;
void RCC_AHB1PeriphClockCmd(uint32_t bits, FunctionalState_mort s) { assert(s == ENABLE); ahbClock |= bits; }
void RCC_APB2PeriphClockCmd(uint32_t bits, FunctionalState_mort s) { assert(s == ENABLE); apbClock |= bits; }
void RCC_APB1PeriphClockCmd(uint32_t bits, FunctionalState_mort s) { assert(s == ENABLE); apb1Clock |= bits; }
void delayMicroseconds(uint32_t time) { assert(time == 10); }
static uint16_t readings[3];

int main(void)
{
    assert(calculateSharpDistanceCm(3175)==20);
    assert(calculateSharpDistanceCm(2585)==26);
    assert(calculateSharpDistanceCm(2435)==30);
    assert(calculateSharpDistanceCm(1830)==40);
    assert(calculateSharpDistanceCm(1780)==45);
    assert(calculateSharpDistanceCm(1520)==50);
    assert(calculateSharpDistanceCm(1320)==55);
    assert(calculateSharpDistanceCm(1250)==60);
    assert(calculateSharpDistanceCm(1180)==65);
    assert(calculateSharpDistanceCm(1140)==70);
    assert(calculateSharpDistanceCm(2805)==24);
    assert(calculateSharpDistanceCm(2130)==35);
    assert(calculateSharpDistanceCm(1802)==43);
    assert(calculateSharpDistanceCm(1650)==48);
    assert(calculateSharpDistanceCm(1440)==52);
    assert(calculateSharpDistanceCm(1305)==56);
    assert(calculateSharpDistanceCm(1215)==63);
    assert(calculateSharpDistanceCm(1160)==68);
    assert(calculateSharpDistanceCm(1130)==70 && calculateSharpDistanceCm(3200)==20);
    assert(calculateSharpDistanceCm(1129)==0 && calculateSharpDistanceCm(3201)==0);
    assert(calculateSharpDistanceCm(0)==0 && calculateSharpDistanceCm(4095)==0);
    for(uint32_t reading=1130;reading<3200;reading++)
    {
        uint32_t distance=calculateSharpDistanceCm(reading);
        assert(distance>=20 && distance<=70);
        assert(calculateSharpDistanceCm(reading+1)<=distance);
    }
    assert(handToBallDistanceMm(calculateSharpDistanceCm(2585)) == 565);
    assert(handToBallDistanceMm(calculateSharpDistanceCm(1830)) == 400);
    assert(handToBallDistanceMm(calculateSharpDistanceCm(1320)) == 239);
    assert(handToBallDistanceMm(20) == 565);
    assert(handToBallDistanceMm(35) == 565 && handToBallDistanceMm(36) == 400);
    assert(handToBallDistanceMm(47) == 400 && handToBallDistanceMm(48) == 239);
    assert(handToBallDistanceMm(64) == 239);
    assert(handToBallDistanceMm(46) == 239 && handToBallDistanceMm(45) == 400);
    assert(handToBallDistanceMm(34) == 400 && handToBallDistanceMm(33) == 565);
    assert(handToBallDistanceMm(19) == 0 && handToBallDistanceMm(65) == 0);
    assert(handToBallDistanceMm(35) == 400); // Choose a fresh zone after hand removal.
    puts("PASS: hand ADC calibration, three ball commands, zone switching and limits.");
    assert(calculateBallDistanceMm(3295)==175);
    assert(calculateBallDistanceMm(2900)==239);
    assert(calculateBallDistanceMm(2130)==400);
    assert(calculateBallDistanceMm(1900)==565);
    assert(calculateBallDistanceMm(1250)==675);
    assert(calculateBallDistanceMm(2515)==320 && calculateBallDistanceMm(2015)==483);
    assert(calculateBallDistanceMm(3350)==166 && calculateBallDistanceMm(1200)==683);
    assert(calculateBallDistanceMm(3351)==0 && calculateBallDistanceMm(1199)==0);
    for(uint32_t reading=1200;reading<3350;reading++)
    {
        assert(calculateBallDistanceMm(reading+1)<=calculateBallDistanceMm(reading));
    }
    puts("PASS: ball face-distance calibration, interpolation and inclusive ADC limits.");
    assert(mmap((void *)0x40000000,0x30000,PROT_READ|PROT_WRITE,MAP_PRIVATE|MAP_ANONYMOUS|MAP_FIXED,-1,0) != MAP_FAILED);
    for(uint32_t seed=0;seed<128;seed++)
    {
        uint32_t value = seed * 1664525u + 1013904223u;
        REG(0x40020000)=value;REG(0x4002000C)=value;
        REG(0x40020800)=value;REG(0x4002080C)=value;
        REG(0x40021400)=value;REG(0x4002140C)=value;
        initGpioA3AsAnalog();initGpioF4AsAnalog();initGpioF5AsAnalog();
        assert(REG(0x40020000)==(value|0xC0));assert(REG(0x4002000C)==(value&~0xC0u));
        assert(REG(0x40020800)==value && REG(0x4002080C)==value);
        assert(REG(0x40021400)==(value|0xF00u));assert(REG(0x4002140C)==(value&~0xF00u)); // Only PF4 and PF5.
        REG(0x40020800)=value;REG(0x4002080C)=value;
        REG(0x40021400)=value;REG(0x4002140C)=value;
        initGpioC8AsInput();initGpioC9AsInput();
        assert(REG(0x40020800)==(value&~0x000F0000u));
        assert(REG(0x4002080C)==((value&~0x000F0000u)|0x00050000u));
        assert(REG(0x40021400)==value && REG(0x4002140C)==value); // Old PF14/PF15 inputs untouched.
        // START and END are separate bits in GPIOC's input register.
        REG(0x40020810)=value&~0x300u;
        assert(readClockStart()==0 && readClockEnd()==0);
        REG(0x40020810)=(value&~0x300u)|0x100u;
        assert(readClockStart()==1 && readClockEnd()==0);
        REG(0x40020810)=(value&~0x300u)|0x200u;
        assert(readClockStart()==0 && readClockEnd()==1);
        REG(0x40020810)=value|0x300u;
        assert(readClockStart()==1 && readClockEnd()==1);

        // Configure only PE9; preserve every other pin, including the air LEDs on PE2-PE4.
        REG(0x40021000)=value;REG(0x40021004)=value;
        REG(0x4002100C)=value;REG(0x40021024)=value;
        initGpioE9AsFanOutput();
        assert(REG(0x40021000)==((value&~0xC0000u)|0x80000u));
        assert(REG(0x40021004)==(value|0x200u));
        assert(REG(0x4002100C)==(value&~0xC0000u));
        assert(REG(0x40021024)==((value&~0xF0u)|0x10u));
    }
    initDMA2Stream0(readings,3);
    assert(REG(0x40026410)==0x04002D01);assert(REG(0x40026414)==3);
    assert(REG(0x40026418)==0x4001224C);assert(REG(0x4002641C)==(uint32_t)(uintptr_t)readings);
    initADC3();
    assert(REG(0x40012204)==0x100);assert(REG(0x40012208)==0x703);
    assert(REG(0x4001222C)==0x200000);assert(REG(0x40012234)==0x3DC3);
    assert(REG(0x40012210)==0xE00 && REG(0x4001220C)==0x3F000);
    startADC3();assert(REG(0x40012208)==0x40000703);
    assert(ahbClock&RCC_AHB1Periph_DMA2);assert(apbClock&RCC_APB2Periph_ADC3);
    initTimer2();
    assert(REG(0x40000028)==89 && REG(0x4000002C)==0xFFFFFFFF);
    assert(REG(0x40000014)==1 && REG(0x40000010)==0 && REG(0x40000000)==1);
    REG(0x40000024)=123456;
    assert(readTimer2()==123456);
    initSensors();
    REG(0x40021410) = 0x8000; // PF15 released HIGH, button inactive.
    assert(readStartButton() == 0);
    volatile uint16_t * samples = (volatile uint16_t *)(uintptr_t)REG(0x4002641C);
    samples[0]=1234;samples[1]=2345;samples[2]=170;
    assert(readBallSensor()==1234 && readHandSensor()==2345 && readLeverSensor()==170);
    assert(REG(0x40026414)==3 && REG(0x40026418)==0x4001224C);
    assert(REG(0x40012208)==0x40000703);
    puts("PASS: sensor GPIO preservation, motor sensor levels, ADC/DMA channel order and sample access, Timer 2 setup.");

    // Exercise the actual DMA buffer -> calibration -> controller -> fan PWM path.
    // PB0 and PD14/PD15 must remain untouched: the fan has no direction outputs.
    const uint32_t unusedGpio[] = {0x40020400,0x40020404,0x4002040C,0x40020420,
                                  0x40020C00,0x40020C04,0x40020C0C,0x40020C14,0x40020C24};
    for(uint32_t i=0;i<sizeof(unusedGpio)/sizeof(unusedGpio[0]);i++)
    {
        REG(unusedGpio[i])=0x5A5A1234;
    }
    initFan();
    assert(REG(0x40010034)==0); // Startup command is 0% duty.
    assert(REG(0x40010028)==0 && REG(0x4001002C)==7199); // 180 MHz / 7200 = 25 kHz.
    assert(REG(0x40010018)==0x68 && REG(0x40010020)==1); // PWM1, preload, CH1 enabled.
    assert(REG(0x40010000)==1 && REG(0x4001000C)==0);
    assert(REG(0x40010030)==0 && REG(0x40010044)==0x8000); // No repetition; main output enabled.
    assert(REG(0x40010014)==1 && REG(0x40010010)==0);
    assert(apbClock&RCC_APB2Periph_TIM1);
    assert(ahbClock&RCC_AHB1Periph_GPIOE);
    assert((apb1Clock&RCC_APB1Periph_TIM3)==0);
    assert((ahbClock&RCC_AHB1Periph_GPIOB)==0);
    assert(readTimer2()==123456 && REG(0x40000028)==89); // Fan init leaves the timebase alone.

    const uint16_t adc[] = {3175,2435,2008,1830,1780,1520,1400,1360,1320,1250,1180,1140,1130,3200,1129,3201,0,4095};
    const uint32_t duty[] = {531,668,765,806,875,944,986,1000,1000,1000,1000,1000,1000,531,0,0,0,0};
    for(uint32_t i=0;i<sizeof(adc)/sizeof(adc[0]);i++)
    {
        samples[1]=adc[i];
        uint32_t command = updateFanFromHand(calculateSharpDistanceCm(readHandSensor()), 100);
        assert(command == duty[i]);
        assert(REG(0x40010034)==command*7200/1000);
    }
    uint32_t previousDuty=1000;
    for(uint32_t raw=0;raw<=4095;raw++)
    {
        samples[0]=4095-raw;samples[1]=raw;samples[2]=(raw*7)%4096;
        uint32_t command=updateFanFromHand(calculateSharpDistanceCm(readHandSensor()), 100);
        assert(command<=1000 && REG(0x40010034)==command*7200/1000);
        if(raw<1130 || raw>3200)
        {
            assert(command==0);
        }
        else
        {
            assert(command<=previousDuty);
            previousDuty=command;
        }
    }

    for(uint32_t air = 0; air <= 100; air++)
    {
        uint32_t command = updateFanFromHand(70, air);
        assert(command == (air ? 1000U : 0U));
        assert(REG(0x40010034) == command * 7200 / 1000);
    }
    assert(updateFanFromHand(45, 30) == 875);
    assert(updateFanFromHand(45, 100) == 875);
    assert(updateFanFromHand(70, UINT32_MAX) == 1000);
    assert(updateFanFromHand(0, 100) == 0);

    writeFanDuty(500);assert(REG(0x40010034)==3600);
    writeFanDuty(1000);assert(REG(0x40010034)==7200);
    writeFanDuty(1001);assert(REG(0x40010034)==7200);
    writeFanDuty(UINT32_MAX);assert(REG(0x40010034)==7200);
    writeFanDuty(0);assert(REG(0x40010034)==0);
    for(uint32_t i=0;i<sizeof(unusedGpio)/sizeof(unusedGpio[0]);i++)
    {
        assert(REG(unusedGpio[i])==0x5A5A1234);
    }
    puts("PASS: PE9 open-drain AF1, 25 kHz fan PWM, calibrated ADC-to-duty mapping, invalid-input zero duty and no direction-pin writes.");
    // The optional tach pin must preserve PD8/PD9 serial and every other pin.
    REG(0x40020C00)=0x5A5A1234; REG(0x40020C0C)=0x5A5A1234; REG(0x40020C24)=0x5A5A1234;
    initGpioD12AsFanTachInput();
    assert(REG(0x40020C00)==(0x5A5A1234u & ~0x03000000u));
    assert(REG(0x40020C0C)==((0x5A5A1234u & ~0x03000000u) | 0x01000000u));
    assert(REG(0x40020C24)==0x5A5A1234u);
    assert((apb1Clock & RCC_APB1Periph_TIM4) == 0);
    assert(readTimer2()==123456 && REG(0x4001002C)==7199);
    puts("PASS: PD12 digital input preserves other pins and leaves fan PWM and timebase unchanged.");

    // Target GPIO setup preserves the fan and air LED pins on port E.
    REG(0x40021000)=0xA5A5A5A5; REG(0x40021004)=0xA5A5A5A5;
    REG(0x4002100C)=0xA5A5A5A5; REG(0x40021014)=0xA5A5A5A5;
    initTargetLEDs();
    assert(REG(0x40021000)==((0xA5A5A5A5u & ~0x33300000u) | 0x11100000u));
    assert(REG(0x40021004)==(0xA5A5A5A5u & ~0x5400u));
    assert(REG(0x4002100C)==(0xA5A5A5A5u & ~0x33300000u));
    assert(REG(0x40021014)==(0xA5A5A5A5u & ~0x5400u));
    const uint32_t targetMasks[] = {0x400, 0x1000, 0x4000};
    for(uint32_t i=0;i<3;i++)
    {
        writeTargetLED(i+1,1);
        assert(REG(0x40021014)==((0xA5A5A5A5u & ~0x5400u) | targetMasks[i]));
        writeTargetLED(i+1,0);
        assert(REG(0x40021014)==(0xA5A5A5A5u & ~0x5400u));
    }
    puts("PASS: PE10/PE12/PE14 target LEDs, initially OFF and other port E pins preserved.");

    // Air LED numbering follows the physical minimum-to-maximum order.
    const uint32_t ports[] = {0x40020C00, 0x40021000, 0x40021800};
    const uint32_t outputMasks[] = {0xF8, 0x1C, 0x0C};
    const uint32_t modeMasks[] = {0xFFC0, 0x3F0, 0xF0};
    const uint32_t modeOutput[] = {0x5540, 0x150, 0x50};
    const uint32_t ledPort[] = {0, 0, 0, 0, 1, 1, 1, 2, 2, 0};
    const uint32_t ledMask[] = {0x10, 0x20, 0x40, 0x80, 0x08, 0x10, 0x04, 0x08, 0x04, 0x08};
    uint32_t preserved = 0xA5A5A5A5;
    for(uint32_t port = 0; port < 3; port++)
    {
        REG(ports[port]) = preserved;
        REG(ports[port]+4) = preserved;
        REG(ports[port]+12) = preserved;
        REG(ports[port]+20) = preserved;
    }
    initAirLEDs();
    for(uint32_t port = 0; port < 3; port++)
    {
        assert(REG(ports[port]) == ((preserved & ~modeMasks[port]) | modeOutput[port]));
        assert(REG(ports[port]+4) == (preserved & ~outputMasks[port]));
        assert(REG(ports[port]+12) == (preserved & ~modeMasks[port]));
        assert(REG(ports[port]+20) == (preserved & ~outputMasks[port]));
    }
    for(uint32_t count = 0; count <= 11; count++)
    {
        uint32_t expected[3] = {0};
        writeAirLEDs(count);
        for(uint32_t led = 0; led < 10; led++)
            if(led < count) expected[ledPort[led]] |= ledMask[led];
        for(uint32_t port = 0; port < 3; port++)
            assert(REG(ports[port]+20) == ((preserved & ~outputMasks[port]) | expected[port]));
    }
    writeAirLEDs(3);
    assert((REG(ports[0]+20)&0xF8)==0x70 && (REG(ports[1]+20)&0x1C)==0 && (REG(ports[2]+20)&0x0C)==0);
    writeAirLEDs(0);
    puts("PASS: all 10 air LED assignments, ordered absolute updates, startup OFF and unrelated GPIO preservation.");

    // Motor setup must preserve the analog inputs, clock sensors, fan PWM and air LEDs.
    const uint32_t seed = 0x5A5A1234;
    REG(0x40020800)=seed;REG(0x40020804)=seed;REG(0x4002080C)=seed;REG(0x40020814)=seed;
    REG(0x40021400)=seed;REG(0x40021404)=seed;REG(0x4002140C)=seed;REG(0x40021420)=seed;
    uint32_t dMode=REG(0x40020C00),dType=REG(0x40020C04),dPull=REG(0x40020C0C),dOutput=REG(0x40020C14);
    initMotor();
    assert(REG(0x40020800)==((seed&~0x03000000u)|0x01000000u));
    assert(REG(0x40020804)==(seed&~0x1000u) && REG(0x4002080C)==(seed&~0x03000000u));
    assert(REG(0x40020814)==(seed&~0x1000u));
    assert(REG(0x40020C00)==((dMode&~0x30u)|0x10u));
    assert(REG(0x40020C04)==(dType&~0x04u) && REG(0x40020C0C)==(dPull&~0x30u));
    assert(REG(0x40020C14)==(dOutput&~0x04u));
    assert(REG(0x40021400)==((seed&~0x3000u)|0x2000u));
    assert(REG(0x40021404)==(seed&~0x40u) && REG(0x4002140C)==(seed&~0x3000u));
    assert(REG(0x40021420)==((seed&~0x0F000000u)|0x03000000u));
    assert(REG(0x40014428)==0 && REG(0x4001442C)==5999 && REG(0x40014434)==0);
    assert(REG(0x40014418)==0x68 && REG(0x40014420)==1 && REG(0x40014400)==1);
    assert(REG(0x4001440C)==0 && (apbClock&RCC_APB2Periph_TIM10));
    writeFanDuty(500);
    const int32_t powers[] = {250,-750,1001,-1001,INT32_MIN,0};
    const uint32_t duties[] = {250,750,1000,1000,1000,0};
    for(uint32_t i=0;i<6;i++)
    {
        writeMotorPower(powers[i]);
        assert(REG(0x40014434)==duties[i]*6 && REG(0x40014414)==1);
        assert((REG(0x40020814)&0x1000u)==(powers[i]>0 ? 0x1000u : 0));
        assert((REG(0x40020C14)&0x04u)==(powers[i]<0 ? 0x04u : 0));
        assert((REG(0x40020814)&~0x1000u)==(seed&~0x1000u));
        assert((REG(0x40020C14)&~0x04u)==(dOutput&~0x04u));
        assert(REG(0x40010034)==3600 && readTimer2()==123456);
    }
    writeMotorPower(-400); writeAirLEDs(10);
    assert((REG(0x40020C14)&0x04u)!=0 && REG(0x40014434)==2400);
    writeMotorPower(0);
    assert((REG(0x40020C14)&0xF8)==0xF8); // Motor stopping must not blank air LEDs.
    puts("PASS: PC12/PD2 direction, PF6 AF3/TIM10 PWM, signed limits, initial stop and shared-pin preservation.");
}
