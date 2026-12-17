#include <Arduino.h>
#include <sensor_msgs/msg/battery_state.h>
#include "config.h"

void initBattery()
{
    analogReadResolution(12);
}

float readVoltage(int pin)
{
    int reading = 0;
    int i;
    for (i = 0; i < 4; i++)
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
    // pow() of a negative base is NaN, which would hide a flat battery from the
    // low-battery checks, so clamp outside [minVoltage, maxVoltage].
    if (maxVoltage <= minVoltage || voltage <= minVoltage)
        return 0.0f;
    if (voltage >= maxVoltage)
        return 100.0f;
    float result = 105 - (105 / (1 + pow(1.724 * (voltage - minVoltage) / (maxVoltage - minVoltage), 5.5)));
    return fmin(result, 100.0f);
}

void getBatteryPercentage(sensor_msgs__msg__BatteryState *msg)
{
    msg->percentage = sigmoidal(msg->voltage, BATTERY_MIN, BATTERY_MAX) / 100;
    msg->design_capacity = BATTERY_CAP;
    msg->capacity = BATTERY_CAP * msg->percentage;
}
