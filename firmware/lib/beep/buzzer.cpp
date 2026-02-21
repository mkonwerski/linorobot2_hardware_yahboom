#include "buzzer.h"
#include <Arduino.h>
#include "config.h"

#define BUZZER_ACTIVE_LEVEL 1

enum
{
    BUZZER_STATE_OFF,
    BUZZER_STATE_ON_ALWAYS,
    BUZZER_STATE_ON_DELAY
};

static uint8_t buzzer_state = BUZZER_STATE_OFF;
static uint16_t buzzer_on_time = 0;

void buzzerOn()
{
    buzzer_state = BUZZER_STATE_ON_ALWAYS;
    buzzer_on_time = 0;
    digitalWrite(BUZZER_PIN, BUZZER_ACTIVE_LEVEL);
}

void buzzerOff()
{
    buzzer_state = BUZZER_STATE_OFF;
    buzzer_on_time = 0;
    digitalWrite(BUZZER_PIN, !BUZZER_ACTIVE_LEVEL);
}

void beepOnTime(uint16_t time)
{
    if (time == 0)
        buzzerOff();
    else if (time == 1)
        buzzerOn();
    else
    {
        if (time < 10)
            time = 10;
        if (time > 10000)
            time = 10000;
        buzzer_state = BUZZER_STATE_ON_DELAY;
        buzzer_on_time = time / 10;
        digitalWrite(BUZZER_PIN, BUZZER_ACTIVE_LEVEL);
    }
}

void buzzerHandle()
{
    if (buzzer_state == BUZZER_STATE_ON_DELAY)
    {
        if (buzzer_on_time > 0)
            buzzer_on_time--;
        else
            buzzerOff();
    }
}

void buzzerInit(void)
{
    pinMode(BUZZER_PIN, OUTPUT);
    buzzerOff();
}