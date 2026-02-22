#ifndef LED_WS2812_H
#define LED_WS2812_H

#include <FastLED.h>
#include <config.h>
#include <std_msgs/msg/color_rgba.h>

extern CRGB leds[LED_WS_COUNT];

void WS2812Init();
void setLedClear();
void setLedReadColor();
void setLedGreenColor();
void setLedColor(const std_msgs__msg__ColorRGBA *msg);

#endif