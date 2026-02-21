#ifndef BEEP_H
#define BEEP_H

#include <stdint.h>

void buzzerInit(void);
void buzzerHandle(void);
void beepOnTime(uint16_t time);
void buzzerOn(void);
void buzzerOff(void);

#endif