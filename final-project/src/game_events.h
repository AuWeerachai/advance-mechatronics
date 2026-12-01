#ifndef GAME_EVENTS_H
#define GAME_EVENTS_H

#include <stdint.h>

enum EventType
{
    NO_EVENT,
    START_BUTTON_PRESSED,
    HAND_PRESENT,
    HAND_CHANGED,
    HAND_REMOVED,
    BALL_SAMPLE_READY,
    BALL_HEIGHT_READY, // Filtered ball distance in mm, or 0 outside calibration.
    LEVER_REACHED_MINIMUM,
    LEVER_REACHED_MAXIMUM,
    PUMP_COMPLETE,
    MOTOR_HOME_CHANGED,
    MOTOR_END_CHANGED,
    AIR_DECAY_TIMEOUT,
    GAME_TIMEOUT,
    REPOSITION_TIMEOUT,
    HOLDING_TIMEOUT,
    ROUND_PASSED,
    ROUND_FAILED,
    FAN_RPM_READY,
    STATUS_TIMEOUT,
    STOP_REQUESTED,
    HELP_REQUESTED,
    QUEUE_OVERFLOW
};

struct Event
{
    enum EventType type;
    uint32_t value; // Hand: cm; ball/timer events: confirmed target number (0-3); other events: level/count.
    // Ball events carry a snapshot, so queued readings keep their original status.
    uint32_t time;  // Timer 2 microseconds when the event was posted.
};

void initEvents(void);
void resetStartButton(void);
void checkEvents(void);
void startGameTimers(void);
void stopGameTimers(void);
enum EventType leverLimit(uint32_t reading);
void resetLeverChecker(void);
void refreshSensors(void);
uint32_t readQualifiedHandDistance(void);
void startRoundTimer(enum EventType event, uint32_t startTime, uint32_t duration);

#endif
