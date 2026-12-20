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
#include <Arduino.h>
#include <esp_timer.h>

#if !defined(ARDUINO_ARCH_ESP32) && !defined(ESP32)
#error "This firmware targets ESP32 only."
#endif

#include <micro_ros_platformio.h>
#include <i2cdetect.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <nav_msgs/msg/odometry.h>
#include <sensor_msgs/msg/imu.h>
#include <sensor_msgs/msg/joint_state.h>
#include <sensor_msgs/msg/magnetic_field.h>
#include <sensor_msgs/msg/battery_state.h>
#include <sensor_msgs/msg/range.h>
#include <geometry_msgs/msg/twist.h>
#include <geometry_msgs/msg/vector3.h>
#include <std_msgs/msg/int8.h>
#include <std_msgs/msg/u_int16.h>
#include <std_msgs/msg/color_rgba.h>
#include <rmw_microros/rmw_microros.h>

#include "config.h"
#include "syslog.h"
#include "led.h"
#include "motor.h"
#include "kinematics.h"
#include "pid.h"
#include "odometry.h"
#include "imu.h"
#define ENCODER_USE_INTERRUPTS
#define ENCODER_OPTIMIZE_INTERRUPTS
#include "encoder.h"
#include "battery.h"
#include "range.h"
#include "lidar.h"
#include "wifis.h"
#include "pwm.h"
#include "buzzer.h"
#include "alarm.h"
#include "servo.h"
#include "ledWS2812.h"

#ifndef TOPIC_PREFIX
#define TOPIC_PREFIX
#endif
#ifndef PUBLISH_SESSION_TIMEOUT_MS
#define PUBLISH_SESSION_TIMEOUT_MS 50 // max wait for a reliable publish ack (an odom msg takes ~10 ms at 921600)
#endif
#ifndef RANGE_TIMER
#define RANGE_TIMER 100 // 10Hz
#endif
// Stall guard: a wheel driven at >= STALL_PWM while turning slower than STALL_RPM
// for STALL_MS stops the whole base (latched, ALARM_ERROR) to protect the
// low-current AT8236 drivers. A zero cmd_vel clears it. STALL_MS 0 disables it.
#ifndef STALL_MS
#define STALL_MS 500
#endif
#ifndef STALL_PWM
#define STALL_PWM (PWM_MAX * 8 / 10)
#endif
#ifndef STALL_RPM
#define STALL_RPM 3.0f
#endif
// Agent liveness (ported from upstream c714144): a single lost ping no longer drops
// the session; only AGENT_LOSS_MS of continuous ping failures does. Motors don't
// depend on this: moveBase() brakes 200 ms after the last cmd_vel either way.
#ifndef AGENT_PING_INTERVAL_MS
#define AGENT_PING_INTERVAL_MS 200
#endif
#ifndef AGENT_PING_TIMEOUT_MS
#define AGENT_PING_TIMEOUT_MS 100
#endif
#ifndef AGENT_PING_ATTEMPTS
#define AGENT_PING_ATTEMPTS 1
#endif
#ifndef AGENT_LOSS_MS
#define AGENT_LOSS_MS 1000
#endif
#ifndef TIME_RESYNC_MS
#define TIME_RESYNC_MS 30000 // periodic agent clock resync; 0 disables
#endif

#ifndef RCSOFTCHECK
#define RCSOFTCHECK(fn)              \
    {                                \
        rcl_ret_t temp_rc = fn;      \
        if ((temp_rc != RCL_RET_OK)) \
        {                            \
        }                            \
    }
#endif
#define EXECUTE_EVERY_N_MS(MS, X)          \
    do                                     \
    {                                      \
        static volatile int64_t init = -1; \
        if (init == -1)                    \
        {                                  \
            init = uxr_millis();           \
        }                                  \
        if (uxr_millis() - init > MS)      \
        {                                  \
            X;                             \
            init = uxr_millis();           \
        }                                  \
    } while (0)

rcl_publisher_t odom_publisher;
rcl_publisher_t imu_publisher;
rcl_publisher_t battery_publisher;
rcl_publisher_t range_publisher;
rcl_subscription_t twist_subscriber;
rcl_subscription_t buzzer_subscriber;
rcl_subscription_t servo1_subscriber;
rcl_subscription_t servo2_subscriber;
rcl_subscription_t WS2812_subscriber;

nav_msgs__msg__Odometry odom_msg;
sensor_msgs__msg__Imu imu_msg;
sensor_msgs__msg__BatteryState battery_msg;
sensor_msgs__msg__Range range_msg;
geometry_msgs__msg__Twist twist_msg;
std_msgs__msg__ColorRGBA led_msg;
std_msgs__msg__Int8 servo_angle_msg;
std_msgs__msg__Int8 servo1_msg;
std_msgs__msg__Int8 servo2_msg;
std_msgs__msg__UInt16 buzzer_msg;

rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_timer_t control_timer;

unsigned long prev_cmd_time = 0;
unsigned long prev_odom_update = 0;
bool battery_cutoff = false; // set below 10% charge, cleared above 20%
volatile bool stall_latched = false; // set by checkStall(), cleared by a zero cmd_vel
float prev_voltage;
static bool ping_failing = false;
static unsigned long ping_fail_since_ms = 0;

enum states
{
    WAITING_AGENT,
    AGENT_AVAILABLE,
    AGENT_CONNECTED,
    AGENT_DISCONNECTED
} volatile state;

Encoder motor1_encoder(MOTOR1_ENCODER_A, MOTOR1_ENCODER_B, COUNTS_PER_REV1, MOTOR1_ENCODER_INV);
Encoder motor2_encoder(MOTOR2_ENCODER_A, MOTOR2_ENCODER_B, COUNTS_PER_REV2, MOTOR2_ENCODER_INV);
Encoder motor3_encoder(MOTOR3_ENCODER_A, MOTOR3_ENCODER_B, COUNTS_PER_REV3, MOTOR3_ENCODER_INV);
Encoder motor4_encoder(MOTOR4_ENCODER_A, MOTOR4_ENCODER_B, COUNTS_PER_REV4, MOTOR4_ENCODER_INV);

Motor motor1_controller(PWM_FREQUENCY, PWM_BITS, MOTOR1_INV, MOTOR1_IN_A, MOTOR1_IN_B);
Motor motor2_controller(PWM_FREQUENCY, PWM_BITS, MOTOR2_INV, MOTOR2_IN_A, MOTOR2_IN_B);
Motor motor3_controller(PWM_FREQUENCY, PWM_BITS, MOTOR3_INV, MOTOR3_IN_A, MOTOR3_IN_B);
Motor motor4_controller(PWM_FREQUENCY, PWM_BITS, MOTOR4_INV, MOTOR4_IN_A, MOTOR4_IN_B);

PID motor1_pid(PWM_MIN, PWM_MAX, K_P, K_I, K_D);
PID motor2_pid(PWM_MIN, PWM_MAX, K_P, K_I, K_D);
PID motor3_pid(PWM_MIN, PWM_MAX, K_P, K_I, K_D);
PID motor4_pid(PWM_MIN, PWM_MAX, K_P, K_I, K_D);

Kinematics kinematics(
    Kinematics::LINO_BASE,
    MOTOR_MAX_RPM,
    MAX_RPM_RATIO,
    MOTOR_OPERATING_VOLTAGE,
    MOTOR_POWER_MAX_VOLTAGE,
    WHEEL_DIAMETER,
    LR_WHEELS_DISTANCE);

Odometry odometry;
IMU imu;

void fullStop()
{
    twist_msg.linear.x = 0.0;
    twist_msg.linear.y = 0.0;
    twist_msg.angular.z = 0.0;

    motor1_pid.reset();
    motor2_pid.reset();
    motor3_pid.reset();
    motor4_pid.reset();

    motor1_controller.brake();
    motor2_controller.brake();
    motor3_controller.brake();
    motor4_controller.brake();
}

void rclErrorLoop()
{
    fullStop(); // never sit in the error loop with motors still driven
    while (true)
    {
        flashLED(2); // flash 2 times
        runWifis();
        WDT_RESET();
        delay(1);
    }
}

// Called each control cycle with the PWM just applied and the measured rpm.
void checkStall(const int pwm[4], const float rpm[4])
{
#if STALL_MS > 0
    static unsigned long since[4] = {0, 0, 0, 0}; // 0 = not stalling
    unsigned long now = millis();
    for (int i = 0; i < 4; i++)
    {
        if (abs(pwm[i]) < STALL_PWM || fabsf(rpm[i]) >= STALL_RPM)
        {
            since[i] = 0;
            continue;
        }
        if (since[i] == 0)
            since[i] = now ? now : 1;
        else if (now - since[i] >= STALL_MS)
        {
            stall_latched = true;
            fullStop();
            alarmSet(ALARM_ERROR);
            syslog(LOG_ERR, "%s motor %d stalled: pwm %d rpm %.1f for %lu ms, base stopped until zero cmd_vel",
                   __FUNCTION__, i + 1, pwm[i], rpm[i], now - since[i]);
            for (int j = 0; j < 4; j++)
                since[j] = 0;
            return;
        }
    }
#endif
}

void moveBase()
{
    // No cmd_vel for 200 ms (agent lost, publisher gone): hard stop too. Regulating to
    // zero through the PID is not enough here: the integral left over from driving
    // pushes the wheels forward again once they slow down, and with a dead agent the
    // control loop runs at only a few Hz, so that integral took ~1.5 s to decay.
    bool cmd_timeout = (millis() - prev_cmd_time) >= 200;
    // hard stop (brake, no PID) on battery cutoff, a stalled wheel, a non-finite command or a command timeout
    bool hard_stop = battery_cutoff || stall_latched || cmd_timeout || !isfinite(twist_msg.linear.x) ||
                     !isfinite(twist_msg.linear.y) || !isfinite(twist_msg.angular.z);
    if (hard_stop)
        fullStop();
    // brake if there's no command received, or when it's only the first command sent
    if (cmd_timeout)
    {
        twist_msg.linear.x = 0.0;
        twist_msg.linear.y = 0.0;
        twist_msg.angular.z = 0.0;
        setLed(HIGH);
    }
    // get the required rpm for each motor based on required velocities, and base used
    Kinematics::rpm req_rpm = kinematics.getRPM(
        twist_msg.linear.x,
        twist_msg.linear.y,
        twist_msg.angular.z);

    // get the current speed of each motor
    float current_rpm1 = motor1_encoder.getRPM();
    float current_rpm2 = motor2_encoder.getRPM();
    float current_rpm3 = motor3_encoder.getRPM();
    float current_rpm4 = motor4_encoder.getRPM();

    // the required rpm is capped at -/+ MAX_RPM to prevent the PID from having too much error
    // the PWM value sent to the motor driver is the calculated PID based on required RPM vs measured RPM
    int pwm1 = 0, pwm2 = 0, pwm3 = 0, pwm4 = 0;
    if (!hard_stop)
    {
        pwm1 = motor1_pid.compute(req_rpm.motor1, current_rpm1);
        pwm2 = motor2_pid.compute(req_rpm.motor2, current_rpm2);
        pwm3 = motor3_pid.compute(req_rpm.motor3, current_rpm3);
        pwm4 = motor4_pid.compute(req_rpm.motor4, current_rpm4);
        motor1_controller.spin(pwm1);
        motor2_controller.spin(pwm2);
        motor3_controller.spin(pwm3);
        motor4_controller.spin(pwm4);
        const int pwm[4] = {pwm1, pwm2, pwm3, pwm4};
        const float rpm[4] = {current_rpm1, current_rpm2, current_rpm3, current_rpm4};
        checkStall(pwm, rpm);
    }
#ifdef WHEEL_LOG
    // per-wheel diagnostics over syslog, 10 Hz while commanded or still turning:
    // required rpm, measured rpm, PID output (PWM) and raw encoder count of each motor
    {
        static unsigned long last_wl = 0;
        bool active = !hard_stop || fabsf(current_rpm1) + fabsf(current_rpm2) + fabsf(current_rpm3) + fabsf(current_rpm4) > 1.0f;
        if (active && millis() - last_wl >= 100)
        {
            last_wl = millis();
            syslog(LOG_INFO, "WL %lu req %.1f %.1f %.1f %.1f rpm %.1f %.1f %.1f %.1f pwm %d %d %d %d tick %ld %ld %ld %ld",
                   last_wl, req_rpm.motor1, req_rpm.motor2, req_rpm.motor3, req_rpm.motor4,
                   current_rpm1, current_rpm2, current_rpm3, current_rpm4, pwm1, pwm2, pwm3, pwm4,
                   (long)motor1_encoder.read(), (long)motor2_encoder.read(), (long)motor3_encoder.read(), (long)motor4_encoder.read());
        }
    }
#endif

    Kinematics::velocities current_vel = kinematics.getVelocities(
        current_rpm1,
        current_rpm2,
        current_rpm3,
        current_rpm4);

    unsigned long now = millis();
    float vel_dt = (now - prev_odom_update) / 1000.0;
    prev_odom_update = now;
    if (vel_dt > 0.5f) // stale timestamp after a reconnect or stall: skip this step
        vel_dt = 0.0f;
    odometry.update(
        vel_dt,
        current_vel.linear_x,
        current_vel.linear_y,
        current_vel.angular_z);
}

// Message timestamps are the monotonic esp_timer clock plus an offset to the agent's
// epoch (ported from upstream c714144). The offset is set at connect and refreshed
// every TIME_RESYNC_MS so crystal drift doesn't accumulate over long sessions;
// CLOCK_REALTIME is never touched.
#define TIME_EPOCH_MIN_S 1700000000LL // 2023-11: reject an unsynced/implausible agent clock
static int64_t epoch_offset_us = 0;
static bool time_synced = false;

bool syncTime(int timeout_ms)
{
    if (rmw_uros_sync_session(timeout_ms) != RMW_RET_OK || !rmw_uros_epoch_synchronized())
        return false;
    const int64_t epoch_us = rmw_uros_epoch_nanos() / 1000;
    const int64_t now_us = esp_timer_get_time();
    const int64_t epoch_s = epoch_us / 1000000;
    if (epoch_s < TIME_EPOCH_MIN_S || epoch_s > INT32_MAX)
    {
        syslog(LOG_WARNING, "%s implausible epoch %lld s refused %lu", __FUNCTION__, (long long)epoch_s, millis());
        return false;
    }
    epoch_offset_us = epoch_us - now_us;
    time_synced = true;
    return true;
}

// Called from loop() while connected: retry every second until the first sync
// succeeds, then refresh every TIME_RESYNC_MS. Short timeout keeps loop() responsive.
void resyncTime()
{
    if (!time_synced)
    {
        EXECUTE_EVERY_N_MS(1000, { syncTime(50); });
    }
    else if (TIME_RESYNC_MS > 0)
    {
        EXECUTE_EVERY_N_MS(TIME_RESYNC_MS, { syncTime(50); });
    }
}

struct timespec getTime()
{
    struct timespec tp = {0};
    const int64_t us = esp_timer_get_time() + epoch_offset_us;
    tp.tv_sec = (time_t)(us / 1000000);
    tp.tv_nsec = (long)((us % 1000000) * 1000);
    return tp;
}

void twistCallback(const void *msgin)
{
    if (!isfinite(twist_msg.linear.x) || !isfinite(twist_msg.linear.y) || !isfinite(twist_msg.angular.z))
    {
        fullStop(); // reject the command; prev_cmd_time not refreshed, so the timeout holds
        return;
    }
    setLed(!getLed());

    if (stall_latched && twist_msg.linear.x == 0.0 && twist_msg.linear.y == 0.0 && twist_msg.angular.z == 0.0)
    {
        stall_latched = false;
        if (!battery_cutoff)
            alarmClear(ALARM_ERROR);
        syslog(LOG_INFO, "%s stall cleared by zero cmd_vel", __FUNCTION__);
    }
    prev_cmd_time = millis();
}

void buzzerCallback(const void *msgin)
{
    const std_msgs__msg__UInt16 *msg = (const std_msgs__msg__UInt16 *)msgin;
    beepOnTime(msg->data);
}

void ledCallback(const void *msgin)
{
    const std_msgs__msg__ColorRGBA *msg = (const std_msgs__msg__ColorRGBA *)msgin;
    setLedColor(msg);
}

void servo1Callback(const void *msgin)
{
    const std_msgs__msg__Int8 *msg = (const std_msgs__msg__Int8 *)msgin;
    int8_t angle = msg->data;

    if (angle < SERVO_S1_MIN_ANGLE)
        angle = SERVO_S1_MIN_ANGLE;
    if (angle > SERVO_S1_MAX_ANGLE)
        angle = SERVO_S1_MAX_ANGLE;

    servoSetAngle(SERVO_ID_S1, angle);
}

void servo2Callback(const void *msgin)
{
    const std_msgs__msg__Int8 *msg = (const std_msgs__msg__Int8 *)msgin;
    int8_t angle = msg->data;

    if (angle < SERVO_S2_MIN_ANGLE)
        angle = SERVO_S2_MIN_ANGLE;
    if (angle > SERVO_S2_MAX_ANGLE)
        angle = SERVO_S2_MAX_ANGLE;

    servoSetAngle(SERVO_ID_S2, angle);
}

#ifdef JOINT_STATE_SUBSCRIBER

rcl_subscription_t joint_subscriber;
sensor_msgs__msg__JointState joint_msg;

void jointCallback(const void *msgin)
{
    syslog(LOG_INFO, "%s %lu", __FUNCTION__, millis());
}
#endif

void publishData()
{
    static unsigned skip_dip = 0;
    odom_msg = odometry.getData();
    imu_msg = imu.getData();

    struct timespec time_stamp = getTime();

    odom_msg.header.stamp.sec = time_stamp.tv_sec;
    odom_msg.header.stamp.nanosec = time_stamp.tv_nsec;

    imu_msg.header.stamp.sec = time_stamp.tv_sec;
    imu_msg.header.stamp.nanosec = time_stamp.tv_nsec;

    RCSOFTCHECK(rcl_publish(&imu_publisher, &imu_msg, NULL));
    RCSOFTCHECK(rcl_publish(&odom_publisher, &odom_msg, NULL));
    battery_msg = getBattery();
    battery_msg.header.stamp.sec = time_stamp.tv_sec;
    battery_msg.header.stamp.nanosec = time_stamp.tv_nsec;
#ifdef BATTERY_DIP
    if (!skip_dip && battery_msg.voltage > 1.0 && battery_msg.voltage < prev_voltage * BATTERY_DIP)
    {
        RCSOFTCHECK(rcl_publish(&battery_publisher, &battery_msg, NULL));
        syslog(LOG_WARNING, "%s voltage dip %.2f", __FUNCTION__, battery_msg.voltage);
        skip_dip = 5;
    }
    if (skip_dip)
        skip_dip--;
#endif
    battery_msg.voltage = prev_voltage = battery_msg.voltage * 0.1 + prev_voltage * 0.9;
    static bool low_battery_active = false;
    EXECUTE_EVERY_N_MS(BATTERY_TIMER, {
        getBatteryPercentage(&battery_msg);
        if (!isnan(battery_msg.percentage))
        {
            if (battery_msg.percentage < 0.10f)
            {
                if (!battery_cutoff)
                    syslog(LOG_ERR, "%s battery cutoff %.2fV", __FUNCTION__, battery_msg.voltage);
                battery_cutoff = true; // latched: moveBase() keeps motors stopped
                fullStop();
                alarmSet(ALARM_ERROR);
            }
            else if (!low_battery_active && battery_msg.percentage < 0.15f)
            {
                alarmSet(ALARM_LOW_BATTERY);
                low_battery_active = true;
            }
            else if (low_battery_active && battery_msg.percentage > 0.20f)
            {
                low_battery_active = false;
            }
            if (battery_cutoff && battery_msg.percentage > 0.20f)
                battery_cutoff = false; // recovered well above the cutoff (e.g. charged)
        }
        RCSOFTCHECK(rcl_publish(&battery_publisher, &battery_msg, NULL));
    });

#ifdef ECHO_PIN
    EXECUTE_EVERY_N_MS(RANGE_TIMER, {
        range_msg = getRange();
        range_msg.header.stamp.sec = time_stamp.tv_sec;
        range_msg.header.stamp.nanosec = time_stamp.tv_nsec;
        RCSOFTCHECK(rcl_publish(&range_publisher, &range_msg, NULL)) });
#endif
}

void controlCallback(rcl_timer_t *timer, int64_t last_call_time)
{
    RCLC_UNUSED(last_call_time);
    if (timer != NULL)
    {
        moveBase();
        publishData();
    }
}

bool createEntities()
{
    syslog(LOG_INFO, "%s %lu", __FUNCTION__, millis());
    allocator = rcl_get_default_allocator();
    // create init_options
    RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
    // create node
    RCCHECK(rclc_node_init_default(&node, NODE_NAME, "", &support));
    // create odometry publisher
    RCCHECK(rclc_publisher_init_default(
        &odom_publisher,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
        TOPIC_PREFIX "odom/unfiltered"));
    // create IMU publisher
    RCCHECK(rclc_publisher_init_default(
        &imu_publisher,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
        TOPIC_PREFIX "imu/data"));
    // create battery pyblisher
    RCCHECK(rclc_publisher_init_default(
        &battery_publisher,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, BatteryState),
        TOPIC_PREFIX "battery"));
#ifdef ECHO_PIN
    // create range pyblisher
    RCCHECK(rclc_publisher_init_default(
        &range_publisher,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range),
        TOPIC_PREFIX "sonar"));
#endif
    // Reliable publishes wait for the agent's ack, by default up to 1000 ms each
    // (RMW_UXRCE_PUBLISH_RELIABLE_TIMEOUT). With the agent gone that stalled every
    // control cycle for ~2 s, so moveBase() and its cmd_vel timeout did not run and
    // the motors kept the last PWM. Wait at most PUBLISH_SESSION_TIMEOUT_MS instead.
    RCCHECK(rmw_uros_set_publisher_session_timeout(rcl_publisher_get_rmw_handle(&odom_publisher), PUBLISH_SESSION_TIMEOUT_MS));
    RCCHECK(rmw_uros_set_publisher_session_timeout(rcl_publisher_get_rmw_handle(&imu_publisher), PUBLISH_SESSION_TIMEOUT_MS));
    RCCHECK(rmw_uros_set_publisher_session_timeout(rcl_publisher_get_rmw_handle(&battery_publisher), PUBLISH_SESSION_TIMEOUT_MS));
#ifdef ECHO_PIN
    RCCHECK(rmw_uros_set_publisher_session_timeout(rcl_publisher_get_rmw_handle(&range_publisher), PUBLISH_SESSION_TIMEOUT_MS));
#endif
    // create twist command subscriber
    RCCHECK(rclc_subscription_init_default(
        &twist_subscriber,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
        TOPIC_PREFIX "cmd_vel"));
#ifdef JOINT_STATE_SUBSCRIBER
    // create joint command subscriber
    RCCHECK(rclc_subscription_init_default(
        &joint_subscriber,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState),
        TOPIC_PREFIX JOINT_STATE_SUBSCRIBER));
#endif
#ifdef LED_WS_PIN
    // create WS2012 command subscriber
    RCCHECK(rclc_subscription_init_default(
        &WS2812_subscriber,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, ColorRGBA),
        TOPIC_PREFIX "led_color"));
#endif
    // create buzzer command subscriber
    RCCHECK(rclc_subscription_init_default(
        &buzzer_subscriber,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt16),
        TOPIC_PREFIX "buzzer"));
// create Servo1 command subscriber
#ifdef SERVO_GPIO_S1
    RCCHECK(rclc_subscription_init_default(
        &servo1_subscriber,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int8),
        "/servo1"));
#endif
    // create Servo2 command subscriber
#ifdef SERVO_GPIO_S2
    RCCHECK(rclc_subscription_init_default(
        &servo2_subscriber,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int8),
        "/servo2"));
#endif
    // create timer for actuating the motors at 50 Hz (1000/20)
    const unsigned int control_timeout = CONTROL_TIMER;
    RCCHECK(rclc_timer_init_default2(
        &control_timer,
        &support,
        RCL_MS_TO_NS(control_timeout),
        controlCallback,
        true));
    RCCHECK(rclc_executor_init(&executor, &support.context, 7, &allocator));
    RCCHECK(rclc_executor_add_subscription(
        &executor,
        &twist_subscriber,
        &twist_msg,
        &twistCallback,
        ON_NEW_DATA));
#ifdef LED_WS_PIN
    RCCHECK(rclc_executor_add_subscription(
        &executor,
        &WS2812_subscriber,
        &led_msg,
        &ledCallback,
        ON_NEW_DATA));
#endif
    RCCHECK(rclc_executor_add_subscription(
        &executor,
        &buzzer_subscriber,
        &buzzer_msg,
        &buzzerCallback,
        ON_NEW_DATA));
#ifdef SERVO_GPIO_S1
    RCCHECK(rclc_executor_add_subscription(
        &executor,
        &servo1_subscriber,
        &servo1_msg,
        &servo1Callback,
        ON_NEW_DATA));
#endif
#ifdef SERVO_GPIO_S2
    RCCHECK(rclc_executor_add_subscription(
        &executor,
        &servo2_subscriber,
        &servo2_msg,
        &servo2Callback,
        ON_NEW_DATA));
#endif
#ifdef JOINT_STATE_SUBSCRIBER
    RCCHECK(rclc_executor_add_subscription(
        &executor,
        &joint_subscriber,
        &joint_msg,
        &jointCallback,
        ON_NEW_DATA));
#endif
    RCCHECK(rclc_executor_add_timer(&executor, &control_timer));

    // synchronize time with the agent (if this fails, resyncTime() retries from loop())
    time_synced = false;
    syncTime(1000);
    prev_odom_update = millis();
    setLed(HIGH);

    return true;
}

bool destroyEntities()
{
    syslog(LOG_INFO, "%s %lu", __FUNCTION__, millis());
    rmw_context_t *rmw_context = rcl_context_get_rmw_context(&support.context);
    (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);

    RCSOFTCHECK(rcl_publisher_fini(&odom_publisher, &node));
    RCSOFTCHECK(rcl_publisher_fini(&imu_publisher, &node));
    RCSOFTCHECK(rcl_publisher_fini(&battery_publisher, &node));
#ifdef ECHO_PIN
    RCSOFTCHECK(rcl_publisher_fini(&range_publisher, &node));
#endif
    RCSOFTCHECK(rcl_subscription_fini(&twist_subscriber, &node));
#ifdef JOINT_STATE_SUBSCRIBER
    RCSOFTCHECK(rcl_subscription_fini(&joint_subscriber, &node));
#endif
    RCSOFTCHECK(rcl_timer_fini(&control_timer));
    RCSOFTCHECK(rclc_executor_fini(&executor));
    RCSOFTCHECK(rcl_node_fini(&node));
    RCSOFTCHECK(rclc_support_fini(&support));

    setLed(HIGH);

    return true;
}

void setup()
{
    Serial.setRxBufferSize(1024);
    Serial.begin(BAUDRATE);
    BOARD_INIT
#ifdef LED_WS_PIN
    WS2812Init();
    setLedReadColor();
#endif

#ifdef WDT_TIMEOUT
    esp_task_wdt_init(WDT_TIMEOUT, true); // enable panic so ESP32 restarts
    esp_task_wdt_add(NULL);               // add current thread to WDT watch
#endif
    initWifis();
    lidarResolveServer(); // lidar UDP destination by mDNS name (fallback: LIDAR_SERVER)
    i2cdetect();
    initPwm();
    initLed();
    buzzerInit();
    alarmSet(ALARM_START);
    servoInit();
    motor1_controller.begin();
    motor2_controller.begin();
    motor3_controller.begin();
    motor4_controller.begin();
    bool imu_ok = imu.init();
    if (!imu_ok) // take IMU failure as fatal
    {
        Serial.println("IMU init failed");
        syslog(LOG_INFO, "%s IMU init failed %lu", __FUNCTION__, millis());
        while (1)
        {
            flashLED(3); // flash 3 times
            runWifis();
            WDT_RESET();
            delay(1);
        }
    }

    initBattery();
    initRange();
    initLidar();
    battery_msg = getBattery();
    prev_voltage = battery_msg.voltage;
#ifdef JOINT_STATE_SUBSCRIBER
    // allocate dynamic msg memory
    static micro_ros_utilities_memory_conf_t conf = {0};
    conf.max_string_capacity = 20;
    conf.max_ros2_type_sequence_capacity = 10;
    conf.max_basic_type_sequence_capacity = 10;
    bool success = micro_ros_utilities_create_message_memory(
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState),
        &joint_msg,
        conf);
    syslog(LOG_INFO, "%s %lu allocate msg %d", __FUNCTION__, millis(), success);
#endif

    set_microros_serial_transports(Serial);

    syslog(LOG_INFO, "%s Ready %lu", __FUNCTION__, millis());

#ifdef LED_WS_PIN
    setLedGreenColor();
    delay(1000);
    setLedClear();
#endif
}

void loop()
{
    switch (state)
    {
    case WAITING_AGENT:
        EXECUTE_EVERY_N_MS(500, state = (RMW_RET_OK == rmw_uros_ping_agent(100, 1)) ? AGENT_AVAILABLE : WAITING_AGENT;);
        break;
    case AGENT_AVAILABLE:
        // The agent answering means the RPi is up (it may boot after this board),
        // and motors are stopped, so a blocking mDNS lookup is harmless here.
        syslogResolveServer();
        lidarResolveServer();
        syslog(LOG_INFO, "%s agent available %lu", __FUNCTION__, millis());
        ping_failing = false;
        state = (true == createEntities()) ? AGENT_CONNECTED : WAITING_AGENT;
        if (state == AGENT_CONNECTED)
        {
            alarmClear(ALARM_ROS_LOST); // reconnected: stop the "ROS lost" double beep
        }
        if (state == WAITING_AGENT)
        {
            alarmSet(ALARM_NONE);
            destroyEntities();
        }
        break;
    case AGENT_CONNECTED:
        resyncTime();
        EXECUTE_EVERY_N_MS(AGENT_PING_INTERVAL_MS, {
            if (RMW_RET_OK == rmw_uros_ping_agent(AGENT_PING_TIMEOUT_MS, AGENT_PING_ATTEMPTS))
            {
                if (ping_failing)
                    syslog(LOG_INFO, "%s agent ping recovered after %lu ms", __FUNCTION__, millis() - ping_fail_since_ms);
                ping_failing = false;
            }
            else if (!ping_failing)
            {
                ping_failing = true;
                ping_fail_since_ms = millis();
            }
            else if (millis() - ping_fail_since_ms >= (unsigned long)(AGENT_LOSS_MS))
            {
                ping_failing = false;
                state = AGENT_DISCONNECTED;
            }
        });
        if (state == AGENT_CONNECTED)
        {
            rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));
        }
        break;
    case AGENT_DISCONNECTED:
        syslog(LOG_INFO, "%s agent disconnected %lu", __FUNCTION__, millis());
        ping_failing = false;
        fullStop();
        alarmSet(ALARM_ROS_LOST);
        destroyEntities();
        state = WAITING_AGENT;
        break;
    default:
        break;
    }
    // Run here, not in controlCallback: the control timer only fires while the
    // agent is connected, and alarms (e.g. ALARM_ROS_LOST) must sound without it.
    buzzerHandle();
    alarmHandle();
    runWifis();
    WDT_RESET();
}
