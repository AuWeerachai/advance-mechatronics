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

// set up hardware and game state at power-up
void initProject(void)
{
    initTimer2();            // 1 tick per us
    initSerial();            // USART3 for the serial monitor (debugging)

    initFan();               // fan PWM starts at 0% duty
    initMotor();             // clock arm direction pins and PWM
    initSensors();           // ball, hand, lever, clock sensors, start button and fan tach
    initMotorEncoder();      // count clock arm steps on PC10 and PC11

    initAirLEDs();           // 10 air LEDs, start at all off
    initTargetLEDs();        // top, middle and bottom LEDs
    initSpeaker();

    initFramework();         // start with an empty event queue
    initServices();          // reset air, fan and game status
    initAllStateMachines();  // start in WELCOME, home the arm if needed
    initEvents();            // reset input checks and timestamps
    
    printGameInstruction();  // queue instructions for the serial monitor
}

// run game events, serial output and sound each loop
int main(void)
{
    initProject();

    while(1)
    {
        checkEvents();          // check inputs and timers, queue new events
        sendEvent();            // pass one event to its service
        serviceSerialOutput();  // send one character if USART3 is ready
        updateSounds();         // update tune or ball pitch
    }
}
