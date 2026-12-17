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
static uint32_t buzzer_off_at = 0; // millis() at which a timed beep ends

void buzzerOn()
{
    buzzer_state = BUZZER_STATE_ON_ALWAYS;
    digitalWrite(BUZZER_PIN, BUZZER_ACTIVE_LEVEL);
}

void buzzerOff()
{
    buzzer_state = BUZZER_STATE_OFF;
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
        buzzer_off_at = millis() + time;
        digitalWrite(BUZZER_PIN, BUZZER_ACTIVE_LEVEL);
    }
}

// Call often (every loop() pass); ends a timed beep once its duration elapses.
void buzzerHandle()
{
    if (buzzer_state == BUZZER_STATE_ON_DELAY && (int32_t)(millis() - buzzer_off_at) >= 0)
        buzzerOff();
}

void buzzerInit(void)
{
    pinMode(BUZZER_PIN, OUTPUT);
    buzzerOff();
}