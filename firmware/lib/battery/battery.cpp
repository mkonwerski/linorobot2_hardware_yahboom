#include <Arduino.h>
#include <sensor_msgs/msg/battery_state.h>
#include "config.h"

void initBattery()
{
    analogReadResolution(12);
}

float readVoltage(int pin)
{
    int sum = 0;
    for (int i = 0; i < 4; ++i)
        sum += analogRead(pin);

    float adc_voltage = sum / 4.0f / 4095.0f * 3300;
    return adc_voltage / 1000.0f * 4.03f;
}

sensor_msgs__msg__BatteryState battery_msg_ = {.current = NAN, .charge = NAN, .capacity = NAN, .design_capacity = NAN, .percentage = NAN, .present = true};

void getBattery(sensor_msgs__msg__BatteryState *msg)
{
    msg->voltage = readVoltage(BATTERY_PIN);
}

static inline float sigmoidal(float voltage, float minVoltage, float maxVoltage)
{
    float result = 105 - (105 / (1 + pow(1.724 * (voltage - minVoltage) / (maxVoltage - minVoltage), 5.5)));
    return fmin(result, 100.0f);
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
