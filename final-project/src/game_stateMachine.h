#ifndef GAME_STATEMACHINE_H
#define GAME_STATEMACHINE_H

#include "game_events.h"

enum GameState
{
    WELCOME,
    SPOOLING, // START pressed: fan spinning up to 4000 RPM before the game clock starts.
    PLAYING,
    HOMING
};

// Pump progress is separate from the clock arm and game states.
enum PumpState
{
    PUMP_WAIT_FOR_MINIMUM,
    PUMP_WAIT_FOR_MAXIMUM,
    PUMP_WAIT_FOR_RETURN
};

enum RoundState
{
    ROUND_INACTIVE,
    REPOSITIONING,
    HOLDING
};

enum TargetLED
{
    targetLED_OFF,
    targetLED_1,
    targetLED_2,
    targetLED_3
};

struct TargetStatus
{
    uint32_t roundNumber;
    uint32_t roundsPassed;
    enum TargetLED activeLED;
    uint32_t distance;
    uint32_t repositionStartTime;
    uint32_t holdingStartTime;
    uint32_t timeInRange;
};

// Read-only target information for status output.
const struct TargetStatus * readTargetCurrent(void);

void initAllStateMachines(void);
void resetPumpStateMachine(void);
void runGameStateMachine(struct Event event);
uint32_t advancePumpStroke(enum PumpState *state, enum EventType limit);
void runPumpStateMachine(struct Event event);
void runCycleStateMachine(struct Event event);
enum GameState readGameState(void);
enum RoundState readCycleState(void);

#endif
