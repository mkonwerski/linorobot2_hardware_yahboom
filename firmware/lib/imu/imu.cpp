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

#include "imu.h"
#include <Wire.h>
#include <micro_ros_utilities/string_utilities.h>

IMU::IMU()
{
    imu_ = nullptr;
    imu_msg_.header.frame_id = micro_ros_string_utilities_set(imu_msg_.header.frame_id, "imu_link");
}

bool IMU::init()
{
    bool sensor_ok = startSensor();
    if (sensor_ok)
        calibrateGyro();

    return sensor_ok;
}

sensor_msgs__msg__Imu IMU::getData()
{
    imu_msg_.angular_velocity = readGyroscope();

    if (imu_msg_.angular_velocity.x > -0.01 && imu_msg_.angular_velocity.x < 0.01)
        imu_msg_.angular_velocity.x = 0;

    if (imu_msg_.angular_velocity.y > -0.01 && imu_msg_.angular_velocity.y < 0.01)
        imu_msg_.angular_velocity.y = 0;

    if (imu_msg_.angular_velocity.z > -0.01 && imu_msg_.angular_velocity.z < 0.01)
        imu_msg_.angular_velocity.z = 0;

    imu_msg_.angular_velocity_covariance[0] = gyro_cov[0];
    imu_msg_.angular_velocity_covariance[4] = gyro_cov[1];
    imu_msg_.angular_velocity_covariance[8] = gyro_cov[2];

    imu_msg_.linear_acceleration = readAccelerometer();
    imu_msg_.linear_acceleration_covariance[0] = accel_cov[0];
    imu_msg_.linear_acceleration_covariance[4] = accel_cov[1];
    imu_msg_.linear_acceleration_covariance[8] = accel_cov[2];

    imu_msg_.orientation_covariance[0] = ori_cov[0];
    imu_msg_.orientation_covariance[4] = ori_cov[1];
    imu_msg_.orientation_covariance[8] = ori_cov[2];

    return imu_msg_;
}

bool IMU::startSensor()
{
    Wire.begin(SDA_PIN, SCL_PIN);

    if (imu_ == nullptr)
    {
        static ICM42670 imu_device(Wire, false, 400000);
        imu_ = &imu_device;
    }

    int status = imu_->begin();
    if (status != 0)
    {
        imu_ = nullptr;
        return false;
    }

    imu_->startAccel(100, 16);
    imu_->startGyro(100, 2000);
    delay(100);
    return true;
}

geometry_msgs__msg__Vector3 IMU::readAccelerometer()
{
    if (imu_ == nullptr)
    {
        accel_.x = 0.0;
        accel_.y = 0.0;
        accel_.z = 0.0;
        return accel_;
    }

    imu_->getDataFromRegisters(evt_);
    float accel_scale = 16.0 / 32768.0;
    accel_.x = evt_.accel[0] * accel_scale * g_to_accel_;
    accel_.y = evt_.accel[1] * accel_scale * g_to_accel_;
    accel_.z = evt_.accel[2] * accel_scale * g_to_accel_;

    return accel_;
}

geometry_msgs__msg__Vector3 IMU::readGyroscope()
{
    if (imu_ == nullptr)
    {
        gyro_.x = 0.0;
        gyro_.y = 0.0;
        gyro_.z = 0.0;
        return gyro_;
    }

    imu_->getDataFromRegisters(evt_);
    gyro_.x = evt_.gyro[0] * deg_to_rad_ - gyro_cal_.x;
    gyro_.y = evt_.gyro[1] * deg_to_rad_ - gyro_cal_.y;
    gyro_.z = evt_.gyro[2] * deg_to_rad_ - gyro_cal_.z;
    return gyro_;
}

void IMU::calibrateGyro()
{
    geometry_msgs__msg__Vector3 gyro;

    gyro_cal_.x = 0.0f;
    gyro_cal_.y = 0.0f;
    gyro_cal_.z = 0.0f;

    for (int i = 0; i < sample_size_; i++)
    {
        gyro = readGyroscope();
        gyro_cal_.x += gyro.x;
        gyro_cal_.y += gyro.y;
        gyro_cal_.z += gyro.z;

        delay(50);

        WDT_RESET();
    }

    gyro_cal_.x = gyro_cal_.x / (float)sample_size_;
    gyro_cal_.y = gyro_cal_.y / (float)sample_size_;
    gyro_cal_.z = gyro_cal_.z / (float)sample_size_;
}
