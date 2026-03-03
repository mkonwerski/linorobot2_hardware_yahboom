/* Encoder Library, for measuring quadrature encoded signals
 * http://www.pjrc.com/teensy/td_libs_Encoder.html
 * Copyright (c) 2011,2013 PJRC.COM, LLC - Paul Stoffregen <paul@pjrc.com>
 *
 * Version 1.2 - fix -2 bug in C-only code
 * Version 1.1 - expand to support boards with up to 60 interrupts
 * Version 1.0 - initial release
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 */

#ifndef ENCODER_H_
#define ENCODER_H_

#include "Arduino.h"
#include "driver/pcnt.h"

class Encoder
{
private:
    static int next_unit;
    pcnt_unit_t unit_;
    int counts_per_rev_;
    int16_t last_count_ = 0;
    uint32_t last_time_us_ = 0;

public:
    Encoder(int pinA, int pinB, int counts_per_rev, bool invert = false)
    {
        counts_per_rev_ = counts_per_rev;

        if (invert)
            std::swap(pinA, pinB);

        unit_ = (pcnt_unit_t)next_unit;
        next_unit++;

        if (next_unit > PCNT_UNIT_3)
            next_unit = PCNT_UNIT_3;

        pcnt_config_t pcnt_config = {};
        pcnt_config.pulse_gpio_num = pinA;
        pcnt_config.ctrl_gpio_num = pinB;
        pcnt_config.unit = unit_;
        pcnt_config.channel = PCNT_CHANNEL_0;

        pcnt_config.pos_mode = PCNT_COUNT_INC;
        pcnt_config.neg_mode = PCNT_COUNT_DEC;
        pcnt_config.lctrl_mode = PCNT_MODE_KEEP;
        pcnt_config.hctrl_mode = PCNT_MODE_REVERSE;

        pcnt_config.counter_h_lim = 32767;
        pcnt_config.counter_l_lim = -32768;

        pcnt_unit_config(&pcnt_config);

        pcnt_set_filter_value(unit_, 100);
        pcnt_filter_enable(unit_);

        pcnt_counter_pause(unit_);
        pcnt_counter_clear(unit_);
        pcnt_counter_resume(unit_);

        last_time_us_ = micros();
        pcnt_get_counter_value(unit_, &last_count_);
    }

    float getRPM()
    {
        int16_t count;
        pcnt_get_counter_value(unit_, &count);

        uint32_t now = micros();
        uint32_t dt = now - last_time_us_;
        if (dt == 0)
            return 0;

        int16_t delta = count - last_count_;
        last_count_ = count;
        last_time_us_ = now;

        double dt_min = dt / 60000000.0;
        return (delta / (double)counts_per_rev_) / dt_min;
    }

    int32_t read()
    {
        int16_t count;
        pcnt_get_counter_value(unit_, &count);
        return count;
    }

    void write(int32_t value)
    {
        pcnt_counter_pause(unit_);
        pcnt_counter_clear(unit_);
        pcnt_counter_resume(unit_);
    }
};

int Encoder::next_unit = 0;

#endif
