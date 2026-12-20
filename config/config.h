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
#ifndef CONFIG_H
#define CONFIG_H

// ============================================================================
// 1. ROBOT SPECIFICATION
// Defines the robot chassis type, motor ratings, wheel dimensions, and encoder
// specifications. These parameters are fundamental for kinematics calculation
// and odometry tracking.
// ============================================================================

// A) Motor direction inversion: true = reverse polarity, false = normal
#define MOTOR1_INV false
#define MOTOR2_INV true
#define MOTOR3_INV false
#define MOTOR4_INV true

// B) Encoder direction inversion: compensate for reverse wiring
#define MOTOR1_ENCODER_INV false
#define MOTOR2_ENCODER_INV false
#define MOTOR3_ENCODER_INV false
#define MOTOR4_ENCODER_INV false

#define LINO_BASE SKID_STEER            // Choose: DIFFERENTIAL_DRIVE, SKID_STEER, MECANUM
#define MOTOR_MAX_RPM 150               // Maximum motor RPM at rated voltage
#define MAX_RPM_RATIO 0.85              // Safety limiter: max RPM allowed = MOTOR_MAX_RPM * MAX_RPM_RATIO
#define MOTOR_OPERATING_VOLTAGE 12      // Nominal motor operating voltage
#define MOTOR_POWER_MAX_VOLTAGE 12      // Maximum battery voltage (for PWM scaling)
#define MOTOR_POWER_MEASURED_VOLTAGE 12 // Measured motor supply voltage; used only by the Teensy calibration utility (calibration/), ignored by the ESP32 firmware
#define COUNTS_PER_REV1 293             // Encoder ticks per revolution (wheel 1)
#define COUNTS_PER_REV2 293             // Encoder ticks per revolution (wheel 2)
#define COUNTS_PER_REV3 293             // Encoder ticks per revolution (wheel 3)
#define COUNTS_PER_REV4 293             // Encoder ticks per revolution (wheel 4)
#define WHEEL_DIAMETER 0.0676           // Wheel diameter in meters; calibrated 2026-12-19 from three 1 m tape-measured runs (105.4/106.2/106.5 cm vs odom 102.7/102.9/103.4)
#define LR_WHEELS_DISTANCE 0.199        // Effective left-right wheel distance; calibrated 2026-12-19 from 360 deg left turns at 0.5 rad/s, odom vs gyro (0.224: 365.5/427.7; 0.191: 365.0/351.2; 0.199: 365.0/372.4; 0.196: 362.8/355.4), run-to-run scatter ~2%
#define PWM_BITS 10                     // PWM resolution: 12 bits = 4096 steps (0-4095)
#define PWM_FREQUENCY 20000             // PWM frequency in Hz (20kHz)
#define SERVO_BITS 12                   // Servo PWM resolution (if using servo actuators)
#define SERVO_FREQ 50                   // Standard servo frequency (50Hz)

// ============================================================================
// 2. CONTROL & MOTOR TUNING
// PID controller gains for motor speed control. Tune these values based on
// motor response and desired performance characteristics.
// ============================================================================

#define K_P 0.35        // Proportional gain (quick response)
#define K_I 0.25        // Integral gain (steady-state error correction)
#define K_D 1.0         // Derivative gain (damping, reduces overshoot)
#define USE_SHORT_BRAKE // Enable short braking mode for faster stopping

/*
ROBOT MOTOR ORIENTATION
         FRONT
    MOTOR1  MOTOR2  (2WD/ACKERMANN)
    MOTOR3  MOTOR4  (4WD/MECANUM)
         BACK
*/

// ============================================================================
// 3. SENSORS & IMU CONFIGURATION
// Sensor model selection and covariance matrices for sensor fusion (Kalman filter).
// Lower covariance = higher trust in that sensor measurement.
// ============================================================================

// Sensor measurement noise covariance (lower = more confident in sensor)
#define ACCEL_COV {0.01, 0.01, 0.01}                         // Accelerometer noise covariance
#define GYRO_COV {0.001, 0.001, 0.001}                       // Gyroscope noise covariance
#define ORI_COV {0.01, 0.01, 0.01}                           // Orientation estimate covariance
#define MAG_COV {1e-12, 1e-12, 1e-12}                        // Magnetometer covariance
#define POSE_COV {0.001, 0.001, 0.001, 0.001, 0.001, 0.001}  // Position/orientation covariance
#define TWIST_COV {0.001, 0.001, 0.001, 0.003, 0.003, 0.003} // Velocity covariance

// ============================================================================
// 4. GPIO PIN CONFIGURATION
// Hardware pin assignments for ESP32-S3. Verify these match your PCB schematic.
// ============================================================================

#define LED_PIN 45    // RGB LED control pin
#define BUZZER_PIN 46 // Piezo buzzer control pin
#define TRIG_PIN 35   // Ultrasonic trigger pin
#define ECHO_PIN 36   // Ultrasonic echo pin
#define SDA_PIN 40    // I2C data line (IMU, sensors)
#define SCL_PIN 39    // I2C clock line
#define BATTERY_PIN 3 // ADC pin for battery voltage measurement

// I2C initialization: configure Wire with custom SDA/SCL pins and 400kHz clock
#define BOARD_INIT                    \
    {                                 \
        Wire.begin(SDA_PIN, SCL_PIN); \
        Wire.setClock(400000);        \
    }

// Motor 1 encoder pins (left front)
#define MOTOR1_ENCODER_A 6
#define MOTOR1_ENCODER_B 7

// Motor 2 encoder pins (right front)
#define MOTOR2_ENCODER_A 11
#define MOTOR2_ENCODER_B 12

// Motor 3 encoder pins (left rear)
#define MOTOR3_ENCODER_A 47
#define MOTOR3_ENCODER_B 48

// Motor 4 encoder pins (right rear)
#define MOTOR4_ENCODER_A 1
#define MOTOR4_ENCODER_B 2


// Motor driver: on-board AT8236 H-bridge, one per motor, two PWM inputs each
// (IN_A/IN_B), no enable pin. IN_A=IN_B=high brakes (USE_SHORT_BRAKE), both low
// coasts. Low-current part (a few A, not BTS7960-class), mind stalled wheels.

// Motor 1 control pins
#define MOTOR1_IN_A 4 // Motor 1 direction control A
#define MOTOR1_IN_B 5 // Motor 1 direction control B

// Motor 2 control pins
#define MOTOR2_IN_A 9
#define MOTOR2_IN_B 10

// Motor 3 control pins
#define MOTOR3_IN_A 15
#define MOTOR3_IN_B 16

// Motor 4 control pins
#define MOTOR4_IN_A 13
#define MOTOR4_IN_B 14

// PWM output range (calculated from PWM_BITS)
#define PWM_MAX ((1 << PWM_BITS) - 1)
#define PWM_MIN (-PWM_MAX)

// ============================================================================
// 5. BATTERY MANAGEMENT
// Battery voltage measurement and protection thresholds. The BATTERY_ADJUST
// macro converts raw ADC readings to actual battery voltage using the
// voltage divider formula: V_battery = ADC_raw * multiplier
// ============================================================================

// Voltage divider: nominally 10kΩ (R13) + 3.3kΩ (R16), giving multiplier
// (R13 + R16) / R16 = 4.03. Calibrated 2026-09-02 against a multimeter
// (firmware read 12.96V vs 12.43V actual) — actual divider ratio measured
// at 3.865, consistent with R13 tolerance (~9.45kΩ instead of nominal 10kΩ).
#define BATTERY_ADJUST(v) ((v) * (3.3 / 4096 * 3.865))

#define BATTERY_DIP 0.98 // Alert threshold: 98% of nominal voltage (11.76V for 12V)

// Optional battery monitoring (uncomment to enable)
#define BATTERY_CAP 1.86 // Battery capacity in Amp-hours
#define BATTERY_MIN 9.0  // 3S pack empty: 3.0V/cell (0%)
#define BATTERY_MAX 12.6 // 3S pack full: 4.2V/cell (100%)
// Below 10% (~10.4V on this curve) motors are cut off and stay off until the
// charge reads above 20% again; below 15% (~10.5V) a low-battery beep sounds.

// ============================================================================
// 6. COMMUNICATION & SERIAL
// Serial port settings for debug output and data logging.
// ============================================================================

#define BAUDRATE 921600 // Serial baud rate (ESP32 typically runs at 115200 or 921600)

// ============================================================================
// 7. ROS NODE CONFIGURATION
// Micro-ROS node settings, topic prefixes, and control timing parameters.
// ============================================================================

#define NODE_NAME "YB_board" // ROS node name on the microcontroller
// #define TOPIC_PREFIX "esp32s3/" // Optional topic prefix (e.g., "/esp32s3/cmd_vel")
#define CONTROL_TIMER 20   // Control loop period in milliseconds (50Hz = 20ms)
#define BATTERY_TIMER 2000 // Battery sampling period in milliseconds

// Optional ROS features
// #define JOINT_STATE_SUBSCRIBER "joint_states" // Subscribe to joint state commands

// ============================================================================
// 8. NETWORK & COMMUNICATION
// WiFi and logging server configuration. ROS 2 agent communication is
// USB/serial only — there is no WiFi transport for micro-ROS.
// ============================================================================

// Optional WiFi configuration. Credentials live in config/wifi_secrets.h
// (gitignored, never commit it); WiFi stays off if that file is missing:
//   #define WIFI_AP_LIST {{"SSID_1", "PASSWORD_1"}, {"SSID_2", "PASSWORD_2"}, {NULL}}
#if __has_include("wifi_secrets.h")
#include "wifi_secrets.h"
#endif
#define WIFI_MONITOR 2 // WiFi signal strength sampling period (seconds)

// Syslog remote logging (uncomment to enable)
#define USE_SYSLOG
#define SYSLOG_SERVER {192, 168, 18, 121} // Syslog server IP address (RPi) — fallback if mDNS lookup fails
#define SYSLOG_SERVER_MDNS "ros" // mDNS hostname of the syslog server (RPi = ros.local, needs avahi); resolved once at WiFi init
#define SYSLOG_PORT 5140                  // Syslog port (unprivileged listener on RPi)
#define WHEEL_LOG // per-wheel req/rpm/pwm/ticks "WL ..." syslog lines at 10 Hz while moving (diagnostics)
#define DEVICE_HOSTNAME "YB_board"       // Device identifier in logs
#define APP_NAME "hardware"              // Application name in logs

// LiDAR sensor configuration (optional)
// LD19P (D300) on the board's lidar header (5V, GND, TX, RX). The LD19 plug
// order (Tx, PWM, GND, P5V) does NOT match the header: a re-pinned cable is
// needed. Verified on hardware: lidar Tx lands on GPIO17 (header "TX"), not
// GPIO18 as Yahboom's MS200 docs suggest; PWM is left unconnected (lidar
// self-regulates ~10 Hz). Raw bytes are forwarded over WiFi UDP to the RPi,
// where ldlidar_stl_ros2 (comm_mode udp_server) turns them into /scan.
#define USE_LIDAR_UDP                     // Forward LiDAR serial data over WiFi UDP
#define LIDAR_RXD 17                      // LiDAR serial RX pin (lidar TX)
#define LIDAR_SERIAL 1                    // UART port number for LiDAR
#define LIDAR_BAUDRATE 230400             // LiDAR serial baud rate
#define LIDAR_SERVER {192, 168, 18, 121}  // RPi receiving the UDP data — fallback if mDNS lookup fails
#define LIDAR_SERVER_MDNS "ros"           // mDNS hostname of the lidar UDP receiver (RPi = ros.local, needs avahi); resolved at WiFi init and on agent connect
#define LIDAR_PORT 8889                 // Network port for UDP data

// ============================================================================
// 9. ADVANCED CONFIGURATION & DEBUGGING
// Watchdog timer and error handling macros.
// ============================================================================

// Watchdog timeout (uncomment to enable hardware watchdog)
// #define WDT_TIMEOUT 60 // Watchdog timer timeout in seconds

// Shared watchdog-feed helper for blocking loops (WAITING_AGENT, error/retry loops, calibration delays)
#ifdef WDT_TIMEOUT
#include <esp_task_wdt.h>
#define WDT_RESET() esp_task_wdt_reset()
#else
#define WDT_RESET()
#endif

// ============================================================================
// 10. Servo Configuration
// Parameters for controlling servo motors (e.g., camera gimbal). Adjust pin
// ============================================================================

// #define SERVO_GPIO_S1 8  // ESP32 GPIO8÷
#define SERVO_GPIO_S2 21 // ESP32 GPIO21

// ===== PWM FREQUENCY =====
// Standard servo frequency is 50Hz. Change only if using non-standard servos
#define SERVO_FREQUENCY_HZ 50

// ===== PWM PULSE WIDTH LIMITS =====
// These are standard servo pulse width values
// Min 500µs = -90°, Max 2500µs = 90°
// Some servos may have slightly different ranges (e.g., 1000-2000)
#define SERVO_MIN_PULSEWIDTH_US 500
#define SERVO_MAX_PULSEWIDTH_US 2500

// ===== SERVO S1 (PAN) CONFIGURATION =====
// Pan servo for horizontal camera movement
#define SERVO_S1_DEF_ANGLE 0        // Default position (center)
#define SERVO_S1_MIN_ANGLE -90      // Leftmost position for 90-degree servo
#define SERVO_S1_MAX_ANGLE 55       // Rightmost position for 90-degree servo
#define SERVO_S1_INVERT_ANGLE false // Invert angle direction if servo is mounted in reverse
// #define SERVO_MAX_HD_ANGLE             90     // Maximum Angle for 270-degree serv

// ===== SERVO S2 (TILT) CONFIGURATION =====
// Tilt servo for vertical camera movement
#define SERVO_S2_DEF_ANGLE 0       // Default position (looking down)
#define SERVO_S2_MIN_ANGLE -20     // Lowest position
#define SERVO_S2_MAX_ANGLE 50      // Highest position
#define SERVO_S2_INVERT_ANGLE true // Invert angle direction if servo is mounted in reverse

// ============================================================================
// 11. LED WS2812 CONFIGURATION
// Parameters for controlling WS2812 RGB LEDs (Neopixels). Adjust pin and count.
// ============================================================================

#define LED_WS_PIN 8
#define LED_WS_COUNT 6
#define LED_TYPE WS2812B
#define COLOR_ORDER GRB
#define DEFAULT_BRIGHTNESS 128

// ============================================================================
// 12. ERROR HANDLING MACROS
// Conditional error checking based on logging configuration.
// ============================================================================

#ifdef USE_SYSLOG
// With syslog: Print error details and halt execution
#define RCCHECK(fn)                                                         \
    {                                                                       \
        rcl_ret_t temp_rc = fn;                                             \
        if ((temp_rc != RCL_RET_OK))                                        \
        {                                                                   \
            syslog(LOG_ERR, "%s RCCHECK failed %d", __FUNCTION__, temp_rc); \
            return false;                                                   \
        }                                                                   \
    }
#else
// Without syslog: Flash LED and halt execution silently
#define RCCHECK(fn)                  \
    {                                \
        rcl_ret_t temp_rc = fn;      \
        if ((temp_rc != RCL_RET_OK)) \
        {                            \
            flashLED(3);             \
            return false;            \
        }                            \
    }
#endif

#endif
