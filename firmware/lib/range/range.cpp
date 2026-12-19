#include <Arduino.h>
#include <micro_ros_utilities/string_utilities.h>
#include <sensor_msgs/msg/range.h>
#include "config.h"

// define sound speed in m/uS
#define SOUND_SPEED 0.000343
#define TIMEOUT 10000        // uS (~1.6 m max range; blocks control loop at most 10 ms every RANGE_TIMER)
#define FOV (15 * 0.0174533) // field of view rad
#define MIN_RANGE 0.05       // 2cm
#define MAX_RANGE (SOUND_SPEED * TIMEOUT / 2 * 0.95)

sensor_msgs__msg__Range range_msg_;
sensor_msgs__msg__Range getRange()
{
#ifdef TRIG_PIN
    unsigned long duration;

    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(2);

    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);

    duration = pulseIn(ECHO_PIN, HIGH, TIMEOUT);

    float distance = duration ? (duration * SOUND_SPEED / 2.0f) : INFINITY;

    if (distance < MIN_RANGE)
        distance = MIN_RANGE;

    range_msg_.range = distance;

#endif
    return range_msg_;
}

void initRange()
{
#ifdef TRIG_PIN
    range_msg_.header.frame_id = micro_ros_string_utilities_set(range_msg_.header.frame_id, "sonar_link");

    range_msg_.radiation_type = sensor_msgs__msg__Range__ULTRASOUND;
    range_msg_.field_of_view = FOV;
    range_msg_.min_range = MIN_RANGE;
    range_msg_.max_range = MAX_RANGE;
    range_msg_.variance = 0.0;

    pinMode(TRIG_PIN, OUTPUT);
    pinMode(ECHO_PIN, INPUT);
#endif
}