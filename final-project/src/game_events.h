#include <stdint.h>

#ifndef GAME_EVENTS_H
#define GAME_EVENTS_H

enum EventType
{
    NO_EVENT,
    START_BUTTON_PRESSED,
    HAND_PRESENT,
    HAND_CHANGED,
    HAND_REMOVED,
    BALL_SAMPLE_READY,
    BALL_HEIGHT_READY,
    LEVER_REACHED_MINIMUM,
    LEVER_REACHED_MAXIMUM,
    PUMP_COMPLETE,
    MOTOR_CONTROL_TICK,
    MOTOR_FAULT,
    MOTOR_HOME_CHANGED,
    MOTOR_END_CHANGED,
    GAME_TIMEOUT,
    REPOSITION_TIMEOUT,
    HOLDING_TIMEOUT,
    ROUND_PASSED,
    ROUND_FAILED,
    FAN_RPM_READY,
    FAN_SPOOLED,
    FAN_SPOOL_FAILED,
    STATUS_TIMEOUT,
    STOP_REQUESTED,
    HELP_REQUESTED,
    QUEUE_OVERFLOW
};

struct Event
{
    enum EventType type;
    uint32_t value;
    uint32_t time;
};

void initEvents(void);
void checkEvents(void);
void refreshSensors(void);

void resetStartButton(void);

uint32_t readQualifiedHandDistance(void);

void resetLeverChecker(void);
enum EventType leverLimit(uint32_t reading);

void startRoundTimer(enum EventType event, uint32_t startTime, uint32_t duration);
void stopRoundTimer(void);

#endif
