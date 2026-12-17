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

#ifndef DEFAULT_MOTOR
#define DEFAULT_MOTOR

// Board's AT8236 H-bridge: two PWM inputs per motor (IN_A/IN_B), no enable pin.
class Motor
{
public:
    Motor(float pwm_frequency, int pwm_bits, bool invert, int in_a_pin, int in_b_pin);
    void begin();
    void brake();
    void spin(int pwm);

private:
    void forward(int pwm);
    void reverse(int pwm);

    bool invert_;
    int in_a_pin_;
    int in_b_pin_;
    int pwm_bits_;
    int pwm_max_;
    float pwm_frequency_;
};

#endif
