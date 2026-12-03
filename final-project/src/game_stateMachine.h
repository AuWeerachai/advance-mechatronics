#include "game_events.h"

#ifndef GAME_STATEMACHINE_H
#define GAME_STATEMACHINE_H

enum GameState
{
    WELCOME,
    SPOOLING,
    PLAYING,
    HOMING
};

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

void initAllStateMachines(void);
enum GameState readGameState(void);
void runGameStateMachine(struct Event event);

void runCycleStateMachine(struct Event event);
enum RoundState readCycleState(void);
const struct TargetStatus * readTargetCurrent(void);

void runPumpStateMachine(struct Event event);
uint32_t advancePumpStroke(enum PumpState *state, enum EventType limit);
void resetPumpStateMachine(void);

#endif
