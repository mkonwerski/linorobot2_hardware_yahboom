#ifndef SERVO_H
#define SERVO_H

#include <stdint.h>

typedef enum
{
    SERVO_ID_S1 = 0,
    SERVO_ID_S2 = 1
} servo_id_t;

void servoInit(void);
void servoSetAngle(servo_id_t id, int8_t angle);
int8_t servoGetAngle(servo_id_t id); // returns the commanded angle after MIN/MAX clamp (pre-invert for S2), not the raw request or the inverted hardware angle

#endif
