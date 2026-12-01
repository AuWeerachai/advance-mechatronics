#ifndef GAME_SERVICES_H
#define GAME_SERVICES_H

#include "game_events.h"

enum GameResult
{
    NOT_STARTED,
    IN_PROGRESS,
    WON,
    FAILED_REPOSITION,
    FAILED_HOLD,
    FAILED_TIME,
    STOPPED,
    EVENT_QUEUE_ERROR
};

struct GameStatus
{
    uint32_t handDistance;
    uint32_t ballDistance;
    uint32_t requestedBallMm;
    uint32_t pumpCount;
    uint32_t airLevel;
    uint32_t elapsedSeconds;
    uint32_t fanDuty;
    uint32_t motorAtHome;
    uint32_t motorAtEnd;
    uint32_t queueErrors;
    uint32_t fanRPM;
    enum GameResult result;
};

void initServices(void);
void showTarget(uint32_t number);
void executeService(struct Event event);
void startGame(void);
void stopGame(enum GameResult result);
void addAir(void);
void updateFan(uint32_t handDistance);
void decayAir(uint32_t seconds);
void printGameStatus(void);
void printGameInstruction(void);
const struct GameStatus * readGameStatus(void);

#endif
