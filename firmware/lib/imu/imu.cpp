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
#include "syslog.h"

static inline void zeroSmallAngle(double &value)
{
    if (value > -0.01 && value < 0.01)
        value = 0;
}

IMU::IMU() : imu_(Wire, false, 400000), sensor_ok_(false)
{
    imu_msg_.header.frame_id = micro_ros_string_utilities_set(imu_msg_.header.frame_id, "imu_link");
}

bool IMU::init()
{
    bool sensor_ok = startSensor();
    if (sensor_ok)
    {
        calibrateGyro();
        logGyroCalibration();
    }

    return sensor_ok;
}

sensor_msgs__msg__Imu IMU::getData()
{
    imu_msg_.angular_velocity = readGyroscope();

    zeroSmallAngle(imu_msg_.angular_velocity.x);
    zeroSmallAngle(imu_msg_.angular_velocity.y);
    zeroSmallAngle(imu_msg_.angular_velocity.z);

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

    sensor_ok_ = (imu_.begin() == 0);
    if (!sensor_ok_)
        return false;

    imu_.startAccel(100, 16);
    imu_.startGyro(100, 2000);
    delay(100);
    return true;
}

geometry_msgs__msg__Vector3 IMU::readAccelerometer()
{
    if (!sensor_ok_)
    {
        accel_.x = 0.0;
        accel_.y = 0.0;
        accel_.z = 0.0;
        return accel_;
    }

    imu_.getDataFromRegisters(evt_);
    float accel_scale = 16.0 / 32768.0;
    accel_.x = evt_.accel[0] * accel_scale * g_to_accel_;
    accel_.y = evt_.accel[1] * accel_scale * g_to_accel_;
    accel_.z = evt_.accel[2] * accel_scale * g_to_accel_;

    return accel_;
}

geometry_msgs__msg__Vector3 IMU::readGyroscope()
{
    if (!sensor_ok_)
    {
        gyro_.x = 0.0;
        gyro_.y = 0.0;
        gyro_.z = 0.0;
        return gyro_;
    }

    imu_.getDataFromRegisters(evt_);
    float gyro_scale = 2000.0 / 32768.0; // raw LSB -> dps, matches startGyro(100, 2000) FSR
    gyro_.x = evt_.gyro[0] * gyro_scale * deg_to_rad_ - gyro_cal_.x;
    gyro_.y = evt_.gyro[1] * gyro_scale * deg_to_rad_ - gyro_cal_.y;
    gyro_.z = evt_.gyro[2] * gyro_scale * deg_to_rad_ - gyro_cal_.z;
    return gyro_;
}

// Log the boot calibration and the residual right after it (mean of 20 samples
// over ~1 s, robot still): the residual should be ~0 on every axis.
void IMU::logGyroCalibration()
{
    const int n = 20;
    double rx = 0, ry = 0, rz = 0;
    for (int i = 0; i < n; i++)
    {
        geometry_msgs__msg__Vector3 g = readGyroscope();
        rx += g.x;
        ry += g.y;
        rz += g.z;
        delay(50);
        WDT_RESET();
    }
    syslog(LOG_INFO, "%s cal %.5f %.5f %.5f rad/s, residual %.5f %.5f %.5f rad/s", __FUNCTION__,
           gyro_cal_.x, gyro_cal_.y, gyro_cal_.z, rx / n, ry / n, rz / n);
}

void IMU::calibrateGyro()
{
    // Sum into locals: readGyroscope() subtracts gyro_cal_, so accumulating in
    // gyro_cal_ itself fed the running sum back into every sample and left only
    // 1/sample_size_ of the bias calibrated out (~0.015 rad/s yaw drift).
    double sx = 0, sy = 0, sz = 0;

    gyro_cal_.x = 0.0f;
    gyro_cal_.y = 0.0f;
    gyro_cal_.z = 0.0f;

    for (int i = 0; i < sample_size_; i++)
    {
        geometry_msgs__msg__Vector3 gyro = readGyroscope();
        sx += gyro.x;
        sy += gyro.y;
        sz += gyro.z;

        delay(50);

        WDT_RESET();
    }

    gyro_cal_.x = sx / sample_size_;
    gyro_cal_.y = sy / sample_size_;
    gyro_cal_.z = sz / sample_size_;
}
