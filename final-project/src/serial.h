#include <stdint.h>

#ifndef SERIAL_H
#define SERIAL_H

#define SERIAL_MESSAGE_SIZE 384

void initSerial(void);
void serviceSerialOutput(void);

uint32_t beginSerialMessage(void);
void writeSerialText(const char * text);
void writeSerialNumber(uint32_t number);

uint32_t readSerialCharacter(char * character);

#endif
