#include "alarm.h"
#include "buzzer.h"

#define ALARM_TICK_MS 10
#define MS_TO_TICKS(x) ((x) / ALARM_TICK_MS)

static uint8_t alarm_step = 0;
static uint16_t alarm_timer = 0;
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
        alarm_timer = 0;
        alarm_step = 0;
    }
}

void alarmHandle(void)
{
    if (alarm_timer > 0)
    {
        alarm_timer--;
        return;
    }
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
        alarm_timer = MS_TO_TICKS(2000);
        break;
    case ALARM_ROS_LOST:
        if (alarm_step == 0)
        {
            beepOnTime(80);
            alarm_timer = MS_TO_TICKS(200);
            alarm_step = 1;
        }
        else
        {
            beepOnTime(80);
            alarm_timer = MS_TO_TICKS(3000);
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
