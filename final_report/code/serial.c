// serial api and usart3 register defs
#include "serial.h"
#include "stm32f446xx_mort.h"
#include "stm32f446xx_usart3_mort.h"

// Use the existing USART3 pins and initialization. Runtime transfers do not wait.
#define USART3_SR_REGISTER (USART3_BASE_MORT + 0x00)
// usart3 data register
#define USART3_DR_REGISTER (USART3_BASE_MORT + 0x04)

// rx has data / tx empty flag bits
#define USART3_SR_RX_READY_MASK ((uint32_t)0x20)
#define USART3_SR_TX_READY_MASK ((uint32_t)0x80)

// outgoing message buffer
static char message[SERIAL_MESSAGE_SIZE];
// chars queued so far
static uint32_t messageLength;
// next char to send
static uint32_t nextCharacter;

// set up usart3 and empty the buffer
void initSerial(void)
{
    // uart hw init
    initUSART3();
    // empty buffer
    messageLength = 0;
    nextCharacter = 0;
}

// non-blocking read, returns 1 if we got a char
uint32_t readSerialCharacter(char * character)
{
    // register pointer
    volatile uint32_t * reg_pointer;

    // point at status register
    reg_pointer = (volatile uint32_t *)USART3_SR_REGISTER;
    // nothing received
    if((*reg_pointer & USART3_SR_RX_READY_MASK) == 0)
    {
        // no char
        return 0;
    }
    // point at data register
    reg_pointer = (volatile uint32_t *)USART3_DR_REGISTER;
    // grab the low byte
    *character = (char)(*reg_pointer & (uint32_t)0xFF);
    // got one
    return 1;
}

// start a new message, fails if the old one is still sending
uint32_t beginSerialMessage(void)
{
    // still sending
    if(nextCharacter != messageLength)
    {
        // busy
        return 0;
    }
    // clear the buffer
    messageLength = 0;
    nextCharacter = 0;
    // ready
    return 1;
}

// append text to the message
void writeSerialText(const char * text)
{
    // Copy at most one fixed-size message; no waiting for the UART here.
    while(*text != '\0' && messageLength < SERIAL_MESSAGE_SIZE)
    {
        // copy one char
        message[messageLength] = *text;
        // grow the message
        messageLength = messageLength + 1;
        // next char
        text = text + 1;
    }
}

// append a number in decimal
void writeSerialNumber(uint32_t number)
{
    // digits, stored backwards
    char digits[10];
    // how many digits
    uint32_t count;

    // start empty
    count = 0;
    // at least one digit, even for 0
    do
    {
        // lowest digit as ascii
        digits[count] = '0' + number % 10;
        // count it
        count = count + 1;
        // drop that digit
        number = number / 10;
    } while(number != 0);

    // copy digits out in the right order
    while(count != 0 && messageLength < SERIAL_MESSAGE_SIZE)
    {
        // step back one
        count = count - 1;
        // append it
        message[messageLength] = digits[count];
        // grow the message
        messageLength = messageLength + 1;
    }
}

// send one queued char if the uart is free
void serviceSerialOutput(void)
{
    // register pointer
    volatile uint32_t * reg_pointer;

    // nothing left to send
    if(nextCharacter == messageLength)
    {
        // done
        return;
    }
    // point at status register
    reg_pointer = (volatile uint32_t *)USART3_SR_REGISTER;
    // tx still busy
    if((*reg_pointer & USART3_SR_TX_READY_MASK) == 0)
    {
        return; // Try again next main-loop iteration.
    }
    // point at data register
    reg_pointer = (volatile uint32_t *)USART3_DR_REGISTER;
    // send the next char
    *reg_pointer = (uint32_t)(unsigned char)message[nextCharacter];
    // move on
    nextCharacter = nextCharacter + 1;
}
