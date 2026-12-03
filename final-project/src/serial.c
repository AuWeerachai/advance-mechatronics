#include "serial.h"
#include "stm32f446xx_mort.h"
#include "stm32f446xx_usart3_mort.h"

// REGISTER ADDRESS
#define USART3_SR_REGISTER (USART3_BASE_MORT + 0x00)  // status register
#define USART3_DR_REGISTER (USART3_BASE_MORT + 0x04)  // data register

// FLAGS
#define USART3_SR_RX_READY_MASK ((uint32_t)0x20)  // bit 5, received character ready to read
#define USART3_SR_TX_READY_MASK ((uint32_t)0x80)  // bit 7, room for the next character

static char message[SERIAL_MESSAGE_SIZE];  // outgoing characters
static uint32_t messageLength;             // number of characters in this message
static uint32_t nextCharacter;             // index of the next character to send

// set up USART3 and start with an empty outgoing message
void initSerial(void)
{
    initUSART3();
    messageLength = 0;
    nextCharacter = 0;
}

// send one buffered character to the serial monitor when USART3 is ready
void serviceSerialOutput(void)
{
    volatile uint32_t * reg_pointer;

    if(nextCharacter == messageLength)                               // # IF all buffered characters have been sent to USART3
    {
        return;                                                      // nothing left to send
    }

    reg_pointer = (volatile uint32_t *)USART3_SR_REGISTER;
    if((*reg_pointer & USART3_SR_TX_READY_MASK) == 0)                // # IF the transmit register is busy
    {
        return;                                                      // leave this character for the next main loop pass
    }

    reg_pointer = (volatile uint32_t *)USART3_DR_REGISTER;
    *reg_pointer = (uint32_t)(unsigned char)message[nextCharacter];  // give USART3 the next character
    nextCharacter = nextCharacter + 1;                               // advance only after writing the character
}

// start a new outgoing message when the previous one has been handed to USART3
uint32_t beginSerialMessage(void)
{
    if(nextCharacter != messageLength)  // # IF the buffer has characters left to send
    {
        return 0;                       // keep the previous message
    }

    messageLength = 0;                  // reuse the buffer from the beginning
    nextCharacter = 0;
    return 1;                           // ready to append text or numbers
}

// append text to the outgoing message until the string ends or the buffer fills
void writeSerialText(const char * text)
{
    while(*text != '\0' && messageLength < SERIAL_MESSAGE_SIZE)
    {
        message[messageLength] = *text;
        messageLength = messageLength + 1;
        text = text + 1;
    }
}

// append an unsigned number to the outgoing message as decimal digits
void writeSerialNumber(uint32_t number)
{
    char digits[10];                             // up to 10 decimal digits in a 32-bit number
    uint32_t count;

    count = 0;

    do                                           // run once even for 0
    {
        digits[count] = '0' + number % 10;       // save the rightmost digit as a character
        count = count + 1;
        number = number / 10;                    // drop that digit from the number
    } while(number != 0);

    while(count != 0 && messageLength < SERIAL_MESSAGE_SIZE)
    {
        count = count - 1;
        message[messageLength] = digits[count];  // copy the saved digits back in display order
        messageLength = messageLength + 1;
    }
}


// read one character from the serial monitor, return 1 if received or 0 if none
uint32_t readSerialCharacter(char * character)
{
    volatile uint32_t * reg_pointer;

    reg_pointer = (volatile uint32_t *)USART3_SR_REGISTER;
    if((*reg_pointer & USART3_SR_RX_READY_MASK) == 0)    // # IF the receive register has no new character
    {
        return 0;                                        // let the game continue without a serial command
    }

    reg_pointer = (volatile uint32_t *)USART3_DR_REGISTER;
    *character = (char)(*reg_pointer & (uint32_t)0xFF);  // copy the low byte into the caller’s character
    return 1;
}

