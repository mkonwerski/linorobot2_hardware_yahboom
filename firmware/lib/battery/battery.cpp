#include <Arduino.h>
#include <sensor_msgs/msg/battery_state.h>
#include "config.h"

void initBattery()
{
    analogReadResolution(12);
}

double readVoltage(int pin)
{
    int reading = 0;
    int i;
    for (i = 0; i < 4; i++) // smoothing
        reading += analogRead(pin);
    reading /= i;
    return BATTERY_ADJUST(reading);
}

sensor_msgs__msg__BatteryState battery_msg_ = {.current = NAN, .charge = NAN, .capacity = NAN, .design_capacity = NAN, .percentage = NAN, .present = true};
sensor_msgs__msg__BatteryState getBattery()
{
    battery_msg_.voltage = readVoltage(BATTERY_PIN);
    return battery_msg_;
}

static inline float sigmoidal(float voltage, float minVoltage, float maxVoltage)
{
    float result = 105 - (105 / (1 + pow(1.724 * (voltage - minVoltage) / (maxVoltage - minVoltage), 5.5)));
    return result >= 100 ? 100 : result;
}

static inline float asigmoidal(float voltage, float minVoltage, float maxVoltage)
{
    float result = 101 - (101 / pow(1 + pow(1.33 * (voltage - minVoltage) / (maxVoltage - minVoltage), 4.5), 3));
    return result >= 100 ? 100 : result;
}

void getBatteryPercentage(sensor_msgs__msg__BatteryState *msg)
{
#if defined(BATTERY_MIN) && defined(BATTERY_MAX)
    msg->percentage = sigmoidal(msg->voltage, BATTERY_MIN, BATTERY_MAX) / 100;
#ifdef BATTERY_CAP
    msg->design_capacity = BATTERY_CAP;
    msg->capacity = BATTERY_CAP * msg->percentage;
#endif
#endif
}
