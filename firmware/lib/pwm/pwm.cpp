#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include "config.h"
#include "syslog.h"
#include "pwm.h"

// Keep GPIO->LEDC mapping within valid bounds for ESP32-S3 pin numbers.
#define MAX_PWM_PIN_INDEX 64

#ifndef LEDC_MAX_CHANNELS
#ifdef SOC_LEDC_CHANNEL_NUM
#define LEDC_MAX_CHANNELS SOC_LEDC_CHANNEL_NUM
#else
#define LEDC_MAX_CHANNELS 8
#endif
#endif

static int pin_to_channel[MAX_PWM_PIN_INDEX];
static int next_channel = 0;

void initPwm()
{
    for (int i = 0; i < MAX_PWM_PIN_INDEX; ++i)
    {
        pin_to_channel[i] = -1;
    }
    next_channel = 0;
}

void setupPwm(int pin, int freq, int bits)
{
    if (pin < 0)
        return;
    if (pin >= MAX_PWM_PIN_INDEX)
    {
        syslog(LOG_ERR, "setupPwm: invalid GPIO %d (max index %d)", pin, MAX_PWM_PIN_INDEX - 1);
        return;
    }
    if (pin_to_channel[pin] >= 0)
    {
        return;
    }
    if (next_channel >= LEDC_MAX_CHANNELS)
    {
        syslog(LOG_ERR, "setupPwm: no free LEDC channel for GPIO %d (used %d/%d)", pin, next_channel, LEDC_MAX_CHANNELS);
        return;
    }

    pinMode(pin, OUTPUT);
    digitalWrite(pin, 0);
    int st = ledcSetup(next_channel, freq, bits);
    if (st == 0)
    {
        syslog(LOG_ERR, "setupPwm: ledcSetup failed for GPIO %d (ch=%d, freq=%d, bits=%d)", pin, next_channel, freq, bits);
        return;
    }
    ledcAttachPin(pin, next_channel);
    pin_to_channel[pin] = next_channel;
    setPwm(pin, 0);
    next_channel++;
}

void setPwm(int pin, int value)
{
    if (pin < 0)
        return;
    if (pin >= MAX_PWM_PIN_INDEX)
        return;

    int chn = pin_to_channel[pin];
    if (chn < 0)
    {
        return;
    }
    ledcWrite(chn, value);
}

void setLevel(int pin, int value)
{
    if (pin < 0)
        return;
    digitalWrite(pin, value);
}

void setMicro(int pin, int value)
{
    if (pin < 0)
        return;
    int pulse = value * (float)SERVO_FREQ * (1 << SERVO_BITS) / 1000000;
    setPwm(pin, pulse);
}
