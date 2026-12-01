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

void initProject(void)
{
    initTimer2();
    initSerial();
    initFan();
    initMotor();
    initSensors();
    initMotorEncoder();
    initAirLEDs();
    initTargetLEDs();
    initSpeaker();

    initFramework();
    initServices();
    initAllStateMachines();
    initEvents();
    printGameInstruction();
}

int main(void)
{
    initProject();
    while(1)
    {
        checkEvents();         // Detect changes and post events.
        sendEvent();   // Handle one event through its service/state machine.
        serviceSerialOutput(); // Send at most one character, only when USART3 is ready.
        updateSounds();        // Change the speaker note when its time is up (never waits).
    }
}
