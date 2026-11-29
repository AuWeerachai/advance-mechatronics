#include "motor_position_test.h"
#include "motor.h"
#include "led.h"
#include "serial.h"
#include "stm32f446xx_gpio_mort.h"
#include "stm32f446xx_timer_mort.h"
#include "stm32f446xx_rcc_mort.h"

// Standalone bench test: this interrupt handler replaces the game handler.
#define PORTC_MODER_REGISTER (GPIOC_BASE_MORT + 0x00)
#define PORTC_PUPDR_REGISTER (GPIOC_BASE_MORT + 0x0C)
#define PORTC_IDR_REGISTER (GPIOC_BASE_MORT + 0x10)
#define SYSCFG_EXTICR3_REGISTER (SYSCFG_BASE_MORT + 0x10)
#define EXTI_IMR_REGISTER (EXTI_BASE_MORT + 0x00)
#define EXTI_RTSR_REGISTER (EXTI_BASE_MORT + 0x08)
#define EXTI_FTSR_REGISTER (EXTI_BASE_MORT + 0x0C)
#define EXTI_PR_REGISTER (EXTI_BASE_MORT + 0x14)
#define NVIC_ISER1_REGISTER ((uint32_t)0xE000E104)

#define PORTC_MODE_ENCODER_MASK ((uint32_t)0x00F00000)
#define PORTC_PULL_ENCODER_MASK ((uint32_t)0x00F00000)
#define PORTC_IDR_ENCODER_A_MASK ((uint32_t)0x400)
#define PORTC_IDR_ENCODER_B_MASK ((uint32_t)0x800)
#define SYSCFG_EXTICR3_ENCODER_MASK ((uint32_t)0xFF00)
#define SYSCFG_EXTICR3_ENCODER_PORTC ((uint32_t)0x2200)
#define EXTI_ENCODER_MASK ((uint32_t)0xC00)
#define NVIC_ISER1_EXTI15_10_ENABLE ((uint32_t)0x100)

enum PositionTestState
{
    STOPPED,
    CALIBRATING,
    MOVING
};

static volatile int32_t encoderCount;
static uint32_t previousPins;
static enum PositionTestState state;
static int32_t originCount;
static int32_t travelCounts = POSITION_TRAVEL_COUNTS;
static int32_t encoderDirection; // Learn count sign during the confirmed forward drive.
static int32_t previousPosition;
static int32_t motorPower;
static int32_t stoppedPower;
static uint32_t calibrated = 1;
static uint32_t startTime;
static uint32_t previousControl;
static uint32_t lastMovementTime;
static uint32_t elapsedTime;
static uint32_t tuningProfile = 1; // Keep the original PD settings as the startup default.
static uint32_t tuningOutput;
static float positionKp = POSITION_KP;
static float positionKd = POSITION_KD;
static uint32_t velocityInterval = POSITION_CONTROL_INTERVAL_US;
static uint32_t previousVelocityTime;
static int32_t previousVelocityPosition;
static float measuredVelocity;
static float targetPosition;
static int32_t measuredPosition;
static const char * status = "Saved travel loaded; place arm at START, then m";

static uint32_t readEncoderPins(void)
{
    volatile uint32_t * reg_pointer;
    reg_pointer = (volatile uint32_t *)PORTC_IDR_REGISTER;
    return (*reg_pointer & (PORTC_IDR_ENCODER_A_MASK | PORTC_IDR_ENCODER_B_MASK)) / 0x400;
}

// Lab 5 quadrature sequence: 00, 01, 11, 10, 00 counts forward.
static void updateEncoderCount(uint32_t pins)
{
    if((previousPins == 0 && pins == 1) ||
       (previousPins == 1 && pins == 3) ||
       (previousPins == 3 && pins == 2) ||
       (previousPins == 2 && pins == 0))
    {
        encoderCount = encoderCount + 1;
    }
    else if((previousPins == 0 && pins == 2) ||
            (previousPins == 2 && pins == 3) ||
            (previousPins == 3 && pins == 1) ||
            (previousPins == 1 && pins == 0))
    {
        encoderCount = encoderCount - 1;
    }
    previousPins = pins;
}

static void initEncoder(void)
{
    volatile uint32_t * reg_pointer;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_SYSCFG, ENABLE);

    reg_pointer = (volatile uint32_t *)EXTI_IMR_REGISTER;
    *reg_pointer = *reg_pointer & ~EXTI_ENCODER_MASK;

    // PC10 = encoder A, PC11 = encoder B. The level shifter supplies 3.3 V signals.
    reg_pointer = (volatile uint32_t *)PORTC_MODER_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTC_MODE_ENCODER_MASK;
    reg_pointer = (volatile uint32_t *)PORTC_PUPDR_REGISTER;
    *reg_pointer = *reg_pointer & ~PORTC_PULL_ENCODER_MASK;
    reg_pointer = (volatile uint32_t *)SYSCFG_EXTICR3_REGISTER;
    *reg_pointer = *reg_pointer & ~SYSCFG_EXTICR3_ENCODER_MASK;
    *reg_pointer = *reg_pointer | SYSCFG_EXTICR3_ENCODER_PORTC;

    // Count both edges of both encoder signals, as in Lab 5.
    reg_pointer = (volatile uint32_t *)EXTI_RTSR_REGISTER;
    *reg_pointer = *reg_pointer | EXTI_ENCODER_MASK;
    reg_pointer = (volatile uint32_t *)EXTI_FTSR_REGISTER;
    *reg_pointer = *reg_pointer | EXTI_ENCODER_MASK;
    reg_pointer = (volatile uint32_t *)EXTI_PR_REGISTER;
    *reg_pointer = EXTI_ENCODER_MASK;
    encoderCount = 0;
    previousPins = readEncoderPins();
    reg_pointer = (volatile uint32_t *)EXTI_IMR_REGISTER;
    *reg_pointer = *reg_pointer | EXTI_ENCODER_MASK;
    reg_pointer = (volatile uint32_t *)NVIC_ISER1_REGISTER;
    *reg_pointer = NVIC_ISER1_EXTI15_10_ENABLE;
}

void EXTI15_10_IRQHandler(void)
{
    volatile uint32_t * reg_pointer;
    uint32_t pending;
    reg_pointer = (volatile uint32_t *)EXTI_PR_REGISTER;
    pending = *reg_pointer & EXTI_ENCODER_MASK;
    if(pending != 0)
    {
        *reg_pointer = pending;
        updateEncoderCount(readEncoderPins());
    }
}

static void stopPositionTest(const char * reason)
{
    stoppedPower = motorPower;
    writeMotorPower(0);
    motorPower = 0;
    state = STOPPED;
    status = reason;
}

static void handlePositionCommand(char command, uint32_t now,
                                  uint32_t startBlocked, uint32_t endBlocked)
{
    if(command == 't')
    {
        tuningOutput = 1;
    }
    else if(command == 'v')
    {
        tuningOutput = 0;
    }
    else if(command >= '1' && command <= '5' && state == STOPPED)
    {
        tuningProfile = (uint32_t)(command - '0');
        positionKp = POSITION_KP;
        positionKd = POSITION_KD;
        velocityInterval = POSITION_VELOCITY_INTERVAL_US;
        if(tuningProfile == 1)
        {
            velocityInterval = POSITION_CONTROL_INTERVAL_US;
        }
        else if(tuningProfile == 3)
        {
            positionKp = POSITION_KP_MEDIUM;
        }
        else if(tuningProfile == 4)
        {
            positionKp = POSITION_KP_LOW;
        }
        else if(tuningProfile == 5)
        {
            positionKp = POSITION_KP_MEDIUM;
            positionKd = POSITION_KD_HIGH;
        }
        status = "Tuning profile selected; m at START to run";
    }
    else if(command == 'x')
    {
        stopPositionTest("Stopped by x");
    }
    else if(command == 'c' && state == STOPPED)
    {
        if(startBlocked == 0 || endBlocked != 0)
        {
            status = "Calibration requires START blocked and END clear";
            return;
        }
        writeMotorPower(0);
        calibrated = 0;
        originCount = encoderCount;
        state = CALIBRATING;
        status = "Motor OFF: move arm by hand from START to END";
    }
    else if(command == 'm' && state == STOPPED)
    {
        if(calibrated == 0)
        {
            status = "Use c to measure START-to-END encoder counts first";
            return;
        }
        if(startBlocked == 0 || endBlocked != 0)
        {
            status = "Return arm to START before m";
            return;
        }
        originCount = encoderCount;
        previousPosition = 0;
        measuredPosition = 0;
        targetPosition = 0.0f;
        measuredVelocity = 0.0f;
        previousVelocityPosition = 0;
        previousVelocityTime = now;
        startTime = now;
        previousControl = now;
        lastMovementTime = now;
        elapsedTime = 0;
        stoppedPower = 0;
        state = MOVING;
        status = "Following timed position target";
    }
}

static void runPositionTest(uint32_t now, uint32_t startBlocked, uint32_t endBlocked)
{
    int32_t position;
    int32_t difference;
    float target;
    float velocity;
    float power;
    uint32_t interval;

    if(state == CALIBRATING && endBlocked != 0)
    {
        difference = encoderCount - originCount;
        if(startBlocked != 0 ||
           (difference < POSITION_MIN_CALIBRATION_COUNTS && difference > -POSITION_MIN_CALIBRATION_COUNTS))
        {
            stopPositionTest("Calibration failed: check encoder and sensor wiring");
            return;
        }
        encoderDirection = 1;
        if(difference < 0)
        {
            encoderDirection = -1;
            difference = -difference;
        }
        travelCounts = difference;
        calibrated = 1;
        stopPositionTest("Calibrated; return arm by hand to START, then m");
    }
    if(state != MOVING)
    {
        return;
    }

    elapsedTime = now - startTime;
    measuredPosition = (encoderCount - originCount) * encoderDirection;
    targetPosition = (float)travelCounts;
    if(elapsedTime < POSITION_TRAVEL_TIME_US)
    {
        targetPosition = (float)travelCounts * (float)elapsedTime / (float)POSITION_TRAVEL_TIME_US;
    }
    if(endBlocked != 0)
    {
        stopPositionTest("Reached END; check elapsed time");
        return;
    }
    if(elapsedTime >= POSITION_TRAVEL_TIME_US + POSITION_FINISH_TIMEOUT_US)
    {
        stopPositionTest("Position timeout: tuning required");
        return;
    }
    interval = now - previousControl;
    if(interval < POSITION_CONTROL_INTERVAL_US)
    {
        return;
    }
    previousControl = now;
    difference = encoderCount - originCount;
    // Positive motor drive was physically confirmed START to END. Only the
    // encoder sign is unknown after reset; learn it from the first movement.
    if(encoderDirection == 0 && difference != 0)
    {
        encoderDirection = 1;
        if(difference < 0)
        {
            encoderDirection = -1;
        }
    }
    position = difference * encoderDirection;
    measuredPosition = position;
    if(position < -POSITION_TOLERANCE_COUNTS)
    {
        stopPositionTest("Wrong direction: check calibration and wiring");
        return;
    }
    if(position != previousPosition)
    {
        lastMovementTime = now;
    }
    else if(motorPower > 0 && now - lastMovementTime >= POSITION_NO_MOVEMENT_TIMEOUT_US)
    {
        stopPositionTest("No encoder movement: check wiring or available drive");
        return;
    }

    target = (float)travelCounts;
    if(elapsedTime < POSITION_TRAVEL_TIME_US)
    {
        target = (float)travelCounts * (float)elapsedTime / (float)POSITION_TRAVEL_TIME_US;
    }
    else if(position >= travelCounts - POSITION_TOLERANCE_COUNTS)
    {
        stopPositionTest("Reached encoder target");
        return;
    }

    // A single count in 10 ms looks like 100 counts/s. The tuning profiles
    // also try counting over 400 ms to reduce that jump in measured speed.
    if(now - previousVelocityTime >= velocityInterval)
    {
        measuredVelocity = (float)(position - previousVelocityPosition) * 1000000.0f /
                           (float)(now - previousVelocityTime);
        previousVelocityPosition = position;
        previousVelocityTime = now;
    }
    velocity = measuredVelocity;
    previousPosition = position;
    power = positionKp * (target - (float)position) - positionKd * velocity;
    // Clock travel is forward only. Coast if ahead of the target.
    if(power < 0.0f)
    {
        power = 0.0f;
    }
    if(power > (float)POSITION_MAX_POWER)
    {
        power = (float)POSITION_MAX_POWER;
    }
    if(motorPower == 0)
    {
        lastMovementTime = now;
    }
    if((int32_t)power != motorPower)
    {
        motorPower = (int32_t)power;
        writeMotorPower(motorPower);
    }
}

static void printSignedNumber(int32_t value)
{
    if(value < 0)
    {
        writeSerialText("-");
        writeSerialNumber(0U - (uint32_t)value);
    }
    else
    {
        writeSerialNumber((uint32_t)value);
    }
}

static void printTuningSample(void)
{
    // CSV: profile,state,time_us,position,target_millicounts,PWM,start,end,status.
    writeSerialText("T,");
    writeSerialNumber(tuningProfile);
    writeSerialText(",");
    writeSerialNumber((uint32_t)state);
    writeSerialText(",");
    writeSerialNumber(elapsedTime);
    writeSerialText(",");
    printSignedNumber(measuredPosition);
    writeSerialText(",");
    printSignedNumber((int32_t)(targetPosition * 1000.0f));
    writeSerialText(",");
    printSignedNumber(motorPower);
    writeSerialText(",");
    writeSerialNumber(readGpioC8());
    writeSerialText(",");
    writeSerialNumber(readGpioC9());
    writeSerialText(",");
    writeSerialText(status);
    writeSerialText("\r\n");
}

int main(void)
{
    uint32_t now;
    uint32_t previousPrint;
    uint32_t startBlocked;
    uint32_t endBlocked;
    uint32_t printInterval;
    char command;
    initTimer2();
    initFan();
    initMotor();
    initAirLEDs();
    initGpioC8AsInput();
    initGpioC9AsInput();
    initEncoder();
    initSerial();
    previousPrint = readTimer2();
    if(beginSerialMessage() != 0)
    {
        writeSerialText("Position test: ");
        writeSerialNumber(POSITION_TRAVEL_DEGREES);
        writeSerialText(" degrees in ");
        writeSerialNumber(POSITION_TRAVEL_TIME_US / 1000000);
        writeSerialText(" s. c = hand calibration, m = run, x = stop. PWM limit /1000: ");
        writeSerialNumber(POSITION_MAX_POWER);
        writeSerialText("\r\n");
    }

    while(1)
    {
        now = readTimer2();
        startBlocked = readGpioC8();
        endBlocked = readGpioC9();
        if(readSerialCharacter(&command) != 0)
        {
            handlePositionCommand(command, now, startBlocked, endBlocked);
        }
        runPositionTest(now, startBlocked, endBlocked);
        printInterval = POSITION_PRINT_INTERVAL_US;
        if(tuningOutput != 0)
        {
            printInterval = POSITION_TUNING_PRINT_INTERVAL_US;
        }
        if(now - previousPrint >= printInterval && beginSerialMessage() != 0)
        {
            previousPrint = now;
            if(tuningOutput != 0)
            {
                printTuningSample();
                serviceSerialOutput();
                continue;
            }
            writeSerialText("Encoder: ");
            printSignedNumber(encoderCount);
            writeSerialText(" | AB: ");
            writeSerialNumber(readEncoderPins());
            writeSerialText(" | START: ");
            writeSerialNumber(startBlocked);
            writeSerialText(" | END: ");
            writeSerialNumber(endBlocked);
            writeSerialText(" | Travel counts: ");
            printSignedNumber(travelCounts);
            writeSerialText(" | PWM /1000: ");
            printSignedNumber(motorPower);
            writeSerialText(" | Stop PWM /1000: ");
            printSignedNumber(stoppedPower);
            writeSerialText(" | Time ms: ");
            writeSerialNumber(elapsedTime / 1000);
            writeSerialText(" | Profile: ");
            writeSerialNumber(tuningProfile);
            writeSerialText(" | ");
            writeSerialText(status);
            writeSerialText("\r\n");
        }
        serviceSerialOutput();
    }
}
