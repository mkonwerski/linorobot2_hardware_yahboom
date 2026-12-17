#include "alarm.h"
#include <Arduino.h>
#include "buzzer.h"

static uint8_t alarm_step = 0;
static uint32_t alarm_next = 0; // millis() at which the pattern takes its next step
static alarm_type_t current_alarm = ALARM_NONE;

static uint8_t alarmPriority(alarm_type_t type)
{
    switch (type)
    {
    case ALARM_ERROR:
        return 3;
    case ALARM_LOW_BATTERY:
        return 2;
    case ALARM_ROS_LOST:
        return 1;
    case ALARM_START:
        return 0;
    default:
        return 0;
    }
}

void alarmSet(alarm_type_t type)
{
    if (alarmPriority(type) >= alarmPriority(current_alarm))
    {
        current_alarm = type;
        alarm_next = millis();
        alarm_step = 0;
    }
}

void alarmClear(alarm_type_t type)
{
    if (current_alarm == type)
    {
        current_alarm = ALARM_NONE;
        alarm_next = millis();
        alarm_step = 0;
        beepOnTime(0);
    }
}

// Call often (every loop() pass), whatever the agent connection state.
void alarmHandle(void)
{
    if ((int32_t)(millis() - alarm_next) < 0)
        return;
    switch (current_alarm)
    {
    case ALARM_NONE:
        if (alarm_step != 0)
        {
            beepOnTime(0);
            alarm_step = 0;
        }
        break;
    case ALARM_START:
        beepOnTime(100);
        current_alarm = ALARM_NONE;
        break;
    case ALARM_LOW_BATTERY:
        beepOnTime(100);
        alarm_next = millis() + 2000;
        break;
    case ALARM_ROS_LOST:
        if (alarm_step == 0)
        {
            beepOnTime(80);
            alarm_next = millis() + 200;
            alarm_step = 1;
        }
        else
        {
            beepOnTime(80);
            alarm_next = millis() + 3000;
            alarm_step = 0;
        }
        break;
    case ALARM_ERROR:
        if (alarm_step == 0)
        {
            beepOnTime(1);
            alarm_step = 1;
        }
        break;
    }
}
