#include "game_events.h"

#ifndef GAME_SERVICES_H
#define GAME_SERVICES_H

enum GameResult
{
    NOT_STARTED,
    IN_PROGRESS,
    WON,
    LOST,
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
    uint32_t fanRPM;
    enum GameResult result;
    uint32_t motorFault;
};

void initServices(void);
void executeService(struct Event event);

void addAir(void);
void updateFan(uint32_t handDistance);

void startSpoolUp(void);
void startHoming(void);
void startGame(uint32_t now);
void showTarget(uint32_t number);
void stopGame(enum GameResult result);

const struct GameStatus * readGameStatus(void);
void printGameStatus(void);
void printGameInstruction(void);

#endif
