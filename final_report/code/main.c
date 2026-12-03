// pull in all the drivers and game modules
#include "stm32f446xx_timer_mort.h"
#include "sensors.h"
#include "motor.h"
#include "stm32f446xx_interruptcontroller_mort.h"
#include "serial.h"
#include "game_events.h"
#include "game_framework.h"
#include "game_services.h"
#include "game_stateMachine.h"
#include "led.h"
#include "speaker.h"
#include "sounds.h"

// set up every peripheral and the game logic once at boot
void initProject(void)
{
    // timer2 is our microsecond clock for everything
    initTimer2();
    // uart so we can print to the terminal
    initSerial();
    // fan pwm + tach
    initFan();
    // clock-arm motor driver
    initMotor();
    // adc sensors: hand, ball, lever
    initSensors();
    // encoder for the clock arm position
    initMotorEncoder();
    // air level leds
    initAirLEDs();
    // target leds
    initTargetLEDs();
    // speaker for the tunes
    initSpeaker();

    // empty the event queue
    initFramework();
    // reset the game services (fan, air, timers, etc)
    initServices();
    // put the state machines in start state, home arm if needed
    initAllStateMachines();
    // prime the event checkers
    initEvents();
    // print how-to-play on serial
    printGameInstruction();
}

// entry point
int main(void)
{
    // bring everything up
    initProject();
    // main loop, runs forever, nothing in here blocks
    while(1)
    {
        checkEvents();         // Detect changes and post events.
        sendEvent();   // Handle one event through its service/state machine.
        serviceSerialOutput(); // Send at most one character, only when USART3 is ready.
        updateSounds();        // Change the speaker note when its time is up (never waits).
    }
}
