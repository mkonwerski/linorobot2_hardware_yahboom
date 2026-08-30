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

#ifndef IMU_CONFIG_H
#define IMU_CONFIG_H

#include <sensor_msgs/msg/imu.h>
#include "config.h"
#include <ICM42670P.h>

#ifndef ACCEL_COV
#define ACCEL_COV {0.00001, 0.00001, 0.00001}
#endif
#ifndef GYRO_COV
#define GYRO_COV {0.00001, 0.00001, 0.00001}
#endif
#ifndef ORI_COV
#define ORI_COV {0.00001, 0.00001, 0.00001}
#endif

class IMU
{
public:
    IMU();
    bool init();
    sensor_msgs__msg__Imu getData();

private:
    bool startSensor();
    geometry_msgs__msg__Vector3 readAccelerometer();
    geometry_msgs__msg__Vector3 readGyroscope();
    void calibrateGyro();

    sensor_msgs__msg__Imu imu_msg_;
    const float g_to_accel_ = 9.81;
    const float deg_to_rad_ = 0.01745329251;

    const float accel_cov[3] = ACCEL_COV;
    const float gyro_cov[3] = GYRO_COV;
    const float ori_cov[3] = ORI_COV;
    const int sample_size_ = 40;

    geometry_msgs__msg__Vector3 gyro_cal_;
    geometry_msgs__msg__Vector3 accel_;
    geometry_msgs__msg__Vector3 gyro_;

    ICM42670 *imu_;
    inv_imu_sensor_event_t evt_;
};

#endif
