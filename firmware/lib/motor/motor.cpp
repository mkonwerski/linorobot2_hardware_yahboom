// Copyright (c) 2021 Juan Miguel Jimeno
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "motor.h"
#include <Arduino.h>
#include "config.h"
#include "pwm.h"

Motor::Motor(float pwm_frequency, int pwm_bits, bool invert, int in_a_pin, int in_b_pin) : invert_(invert),
                                                                                             pwm_frequency_(pwm_frequency),
                                                                                             pwm_bits_(pwm_bits),
                                                                                             in_a_pin_(in_a_pin),
                                                                                             in_b_pin_(in_b_pin)
{
}

void Motor::forward(int pwm)
{
    if (in_a_pin_ < 0)
        return;
#ifdef USE_SHORT_BRAKE
    setPwm(in_a_pin_, pwm_max_ - abs(pwm));
    setPwm(in_b_pin_, pwm_max_); // short brake
#else
    setPwm(in_a_pin_, 0);
    setPwm(in_b_pin_, abs(pwm));
#endif
}

void Motor::reverse(int pwm)
{
    if (in_a_pin_ < 0)
        return;
#ifdef USE_SHORT_BRAKE
    setPwm(in_b_pin_, pwm_max_ - abs(pwm));
    setPwm(in_a_pin_, pwm_max_); // short brake
#else
    setPwm(in_b_pin_, 0);
    setPwm(in_a_pin_, abs(pwm));
#endif
}

void Motor::begin()
{
    if (in_a_pin_ < 0)
        return;
    pwm_max_ = (1 << pwm_bits_) - 1;
    setupPwm(in_a_pin_, pwm_frequency_, pwm_bits_);
    setupPwm(in_b_pin_, pwm_frequency_, pwm_bits_);
    // ensure that the motor is in neutral state during bootup
    setPwm(in_a_pin_, 0);
    setPwm(in_b_pin_, 0);
}

void Motor::brake()
{
    if (in_a_pin_ < 0)
        return;
#ifdef USE_SHORT_BRAKE
    setPwm(in_a_pin_, pwm_max_);
    setPwm(in_b_pin_, pwm_max_); // short brake
#else
    setPwm(in_b_pin_, 0);
    setPwm(in_a_pin_, 0);
#endif
}

void Motor::spin(int pwm)
{
    if (invert_)
        pwm *= -1;

    if (pwm > 0)
        forward(pwm);
    else if (pwm < 0)
        reverse(pwm);
    else
        brake();
}
