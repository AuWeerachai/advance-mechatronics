#include "game_framework.h"
#include "game_services.h"
#include "stm32f446xx_timer_mort.h"

static struct Event eventQueue[EVENT_QUEUE_SIZE];  // pending events in arrival order, main loop only
static uint32_t readIndex;                         // slot holding the oldest event
static uint32_t writeIndex;                        // slot for the next event
static uint32_t eventCount;                        // number of events waiting
static uint32_t queueOverflow;                     // 1 if an event could not fit

// start with an empty event queue
void initFramework(void)
{
    clearEvent();
    queueOverflow = 0;  // clear the overflow flag at startup
}

// pass the oldest event to its service, one per main loop
void sendEvent(void)
{
    struct Event event;

    if(queueOverflow != 0)             // # IF a full queue dropped an event
    {
        clearEvent();                  // discard the incomplete event sequence
        queueOverflow = 0;             // acknowledge the overflow

        event.type = QUEUE_OVERFLOW;
        event.value = 0;               // overflow needs no sensor value
        event.time = readTimer2();     // time overflow is reported, in us
        executeService(event);         // report overflow directly to the service
        return;                        // resume input checks next loop
    }

    if(eventCount == 0)                // # IF the queue is empty
    {
        return;                        // skip service dispatch this loop
    }

    event = eventQueue[readIndex];     // copy the oldest event
    readIndex = readIndex + 1;
    if(readIndex == EVENT_QUEUE_SIZE)  // # IF the last slot was just read
    {
        readIndex = 0;                 // next read starts at slot 0
    }

    eventCount = eventCount - 1;       // free one queue slot
    executeService(event);             // handle the event we just removed
}

// add an event to the queue, return 1 on success or 0 if full
uint32_t queEvent(enum EventType type, uint32_t value)
{
    if(eventCount == EVENT_QUEUE_SIZE)           // # IF every slot is occupied
    {
        queueOverflow = 1;                       // tell sendEvent() an event was lost
        return 0;                                // keep the queued events in place
    }

    eventQueue[writeIndex].type = type;
    eventQueue[writeIndex].value = value;
    eventQueue[writeIndex].time = readTimer2();  // time the event entered the queue, in us

    writeIndex = writeIndex + 1;
    if(writeIndex == EVENT_QUEUE_SIZE)           // # IF the last slot was just written
    {
        writeIndex = 0;                          // next write starts at slot 0
    }

    eventCount = eventCount + 1;                 // one more event ready to send
    return 1;                                    // event stored
}

// discard all pending events and start again at slot 0
void clearEvent(void)
{
    readIndex = 0;
    writeIndex = 0;
    eventCount = 0;  // old slots no longer count as pending
}
