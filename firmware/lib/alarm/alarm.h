#pragma once

typedef enum
{
    ALARM_NONE = 0,
    ALARM_START,
    ALARM_LOW_BATTERY,
    ALARM_ROS_LOST,
    ALARM_ERROR
} alarm_type_t;

void alarmSet(alarm_type_t type);
// Clear the alarm if it is the active one (bypasses priority), silencing the buzzer.
void alarmClear(alarm_type_t type);
void alarmHandle(void);