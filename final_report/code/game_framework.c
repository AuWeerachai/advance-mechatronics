// queue types, services and timer2
#include "game_framework.h"
#include "game_services.h"
#include "stm32f446xx_timer_mort.h"

// ring buffer for pending events
static struct Event eventQueue[EVENT_QUEUE_SIZE];
// where we pop next
static uint32_t readIndex;
// where we push next
static uint32_t writeIndex;
// how many events are waiting
static uint32_t eventCount;
// set if we ever tried to push into a full queue
static uint32_t queueOverflow;

// wipe the queue back to empty
void clearEvent(void)
{
    // reset both indexes and the count
    readIndex = 0;
    writeIndex = 0;
    eventCount = 0;
}

// boot-time setup for the queue
void initFramework(void)
{
    // start with an empty queue
    clearEvent();
    // no overflow yet
    queueOverflow = 0;
}

// push an event, returns 1 if it fit, 0 if queue is full
uint32_t queEvent(enum EventType type, uint32_t value)
{
    // All producers run in the main loop; no interrupt modifies this queue.
    if(eventCount == EVENT_QUEUE_SIZE)
    {
        // flag it so sendEvent can end the game
        queueOverflow = 1;
        // didn't store it
        return 0;
    }

    // store type and value at the write slot
    eventQueue[writeIndex].type = type;
    eventQueue[writeIndex].value = value;
    // stamp it with the current time in us
    eventQueue[writeIndex].time = readTimer2();
    // move write index forward
    writeIndex = writeIndex + 1;
    // hit the end of the buffer?
    if(writeIndex == EVENT_QUEUE_SIZE)
    {
        // wrap back to slot 0
        writeIndex = 0;
    }
    // one more event waiting
    eventCount = eventCount + 1;
    // stored ok
    return 1;
}

// pop one event and hand it to the services
void sendEvent(void)
{
    // local copy of the event we're handling
    struct Event event;

    // queue overflowed at some point, inputs got lost
    if(queueOverflow != 0)
    {
        // Do not continue a game after losing its input sequence.
        clearEvent();
        // overflow handled, clear the flag
        queueOverflow = 0;
        // build a QUEUE_OVERFLOW event by hand
        event.type = QUEUE_OVERFLOW;
        event.value = 0;
        event.time = readTimer2();
        // let the services/state machines end the game
        executeService(event);
        // done for this loop pass
        return;
    }
    // nothing queued?
    if(eventCount == 0)
    {
        // then nothing to do
        return;
    }

    // grab the oldest event
    event = eventQueue[readIndex];
    // advance read index
    readIndex = readIndex + 1;
    // hit the end of the buffer?
    if(readIndex == EVENT_QUEUE_SIZE)
    {
        // wrap back to slot 0
        readIndex = 0;
    }
    // one less waiting
    eventCount = eventCount - 1;

    // Handle one event and return so inputs are checked again.
    executeService(event);
}
