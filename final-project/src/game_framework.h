#include "game_events.h"

#ifndef GAME_FRAMEWORK_H
#define GAME_FRAMEWORK_H

#define EVENT_QUEUE_SIZE ((uint32_t)32)

void initFramework(void);
void sendEvent(void);

uint32_t queEvent(enum EventType type, uint32_t value);
void clearEvent(void);

#endif
