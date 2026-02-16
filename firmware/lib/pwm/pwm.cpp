#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include "config.h"
#include "syslog.h"
#include "pwm.h"

static int pin_to_channel[16];
static int next_channel = 0;

void initPwm()
{
}

void setupPwm(int pin, int freq, int bits)
{
    if (pin < 0)
        return;

    pinMode(pin, OUTPUT);
    digitalWrite(pin, 0);
    pin_to_channel[pin] = next_channel;
    int st = ledcSetup(next_channel, freq, bits);
    ledcAttachPin(pin, next_channel);
    setPwm(pin, 0);
    next_channel++;
}

void setPwm(int pin, int value)
{
    if (pin < 0)
        return;

    int chn;
    ledcWrite(chn = pin_to_channel[pin], value);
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
