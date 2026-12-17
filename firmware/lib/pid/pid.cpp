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

#include <math.h>
#include "Arduino.h"
#include "pid.h"

PID::PID(float min_val, float max_val, float kp, float ki, float kd) : min_val_(min_val),
                                                                       max_val_(max_val),
                                                                       kp_(kp),
                                                                       ki_(ki),
                                                                       kd_(kd)
{
}

double PID::compute(float setpoint, float measured_value)
{
    if (!isfinite(setpoint) || !isfinite(measured_value))
    {
        reset();
        return 0.0;
    }

    double error = setpoint - measured_value;
    derivative_ = error - prev_error_;

    if (setpoint == 0 && error == 0)
    {
        integral_ = 0;
        derivative_ = 0;
    }

    // Anti-windup: only commit this step's integration if doing so keeps the
    // output within range; otherwise hold the integral at its previous value.
    double pid_unclamped = (kp_ * error) + (ki_ * (integral_ + error)) + (kd_ * derivative_);
    double pid = constrain(pid_unclamped, (double)min_val_, (double)max_val_);

    if (pid == pid_unclamped)
        integral_ += error;
    else
        pid = constrain(pid_unclamped - (ki_ * error), (double)min_val_, (double)max_val_);

    prev_error_ = error;

    return pid;
}

void PID::reset()
{
    integral_ = 0.0;
    derivative_ = 0.0;
    prev_error_ = 0.0;
}

void PID::updateConstants(float kp, float ki, float kd)
{
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
}
