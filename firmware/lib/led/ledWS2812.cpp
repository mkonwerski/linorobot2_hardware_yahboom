#include "ledWS2812.h"
#include <config.h>

CRGB leds[LED_WS_COUNT];

void WS2812Init()
{
#ifdef LED_WS_PIN
    FastLED.addLeds<LED_TYPE, LED_WS_PIN, COLOR_ORDER>(leds, LED_WS_COUNT);
    FastLED.setBrightness(DEFAULT_BRIGHTNESS);
    FastLED.clear(true);

    fill_solid(leds, LED_WS_COUNT, CRGB::Red);
    FastLED.show();
    delay(1000);
    FastLED.clear(true);
#endif
}

void setLedClear()
{
    FastLED.clear(true);
    FastLED.show();
}

void setLedReadColor()
{
    fill_solid(leds, LED_WS_COUNT, CRGB::Red);
    FastLED.show();
}

void setLedGreenColor()
{
    fill_solid(leds, LED_WS_COUNT, CRGB::Green1);
    FastLED.show();
}

void setLedColor(const std_msgs__msg__ColorRGBA *msg)
{
    float r_f = constrain(msg->r, 0.0f, 1.0f);
    float g_f = constrain(msg->g, 0.0f, 1.0f);
    float b_f = constrain(msg->b, 0.0f, 1.0f);
    float a_f = constrain(msg->a, 0.0f, 1.0f);

    uint8_t r = (uint8_t)(r_f * 255.0f);
    uint8_t g = (uint8_t)(g_f * 255.0f);
    uint8_t b = (uint8_t)(b_f * 255.0f);
    uint8_t brightness = (uint8_t)(a_f * 255.0f);

    FastLED.setBrightness(brightness);
    fill_solid(leds, LED_WS_COUNT, CRGB(r, g, b));
    FastLED.show();
}
