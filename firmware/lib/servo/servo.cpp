#include "servo.h"
#include "config.h"
#include "syslog.h"
#include <Arduino.h>
#include <driver/mcpwm.h>
#include <stdint.h>

#define SERVO_MIN_HD_ANGLE -90
#define SERVO_MAX_HD_ANGLE 90

#define SERVO_UNIT MCPWM_UNIT_0

static int8_t servo_current_angle[2] = {0, 0};
static uint32_t Servo_Angle_To_Microseconds(int16_t angle)
{
    if (angle > SERVO_MAX_HD_ANGLE)
        angle = SERVO_MAX_HD_ANGLE;
    if (angle < SERVO_MIN_HD_ANGLE)
        angle = SERVO_MIN_HD_ANGLE;

    int32_t pulse = ((int32_t)(angle - SERVO_MIN_HD_ANGLE) *
                     (SERVO_MAX_PULSEWIDTH_US - SERVO_MIN_PULSEWIDTH_US)) /
                        (SERVO_MAX_HD_ANGLE - SERVO_MIN_HD_ANGLE) +
                    SERVO_MIN_PULSEWIDTH_US;

    return (uint32_t)pulse;
}

static void servoInitChannel(mcpwm_timer_t timer, mcpwm_operator_t op, int gpio, int16_t def_angle)
{
    mcpwm_io_signals_t signal;

    if (timer == MCPWM_TIMER_0)
        signal = (op == MCPWM_OPR_A) ? MCPWM0A : MCPWM0B;
    else if (timer == MCPWM_TIMER_1)
        signal = (op == MCPWM_OPR_A) ? MCPWM1A : MCPWM1B;
    else
        signal = (op == MCPWM_OPR_A) ? MCPWM2A : MCPWM2B;

    mcpwm_gpio_init(SERVO_UNIT, signal, gpio);

    mcpwm_config_t cfg = {};
    cfg.frequency = SERVO_FREQUENCY_HZ;
    cfg.cmpr_a = 0;
    cfg.cmpr_b = 0;
    cfg.counter_mode = MCPWM_UP_COUNTER;
    cfg.duty_mode = MCPWM_DUTY_MODE_0;

    mcpwm_init(SERVO_UNIT, timer, &cfg);

    uint32_t pulse = Servo_Angle_To_Microseconds(def_angle);
    mcpwm_set_duty_in_us(SERVO_UNIT, timer, op, pulse);
}

void servoInit(void)
{
#ifdef SERVO_GPIO_S1
    syslog(LOG_INFO, "Init Servo S1 GPIO %d", SERVO_GPIO_S1);
    servoInitChannel(MCPWM_TIMER_0, MCPWM_OPR_A,
                     SERVO_GPIO_S1, SERVO_S1_DEF_ANGLE);
    servo_current_angle[0] = SERVO_S1_DEF_ANGLE;
#endif

#ifdef SERVO_GPIO_S2
    syslog(LOG_INFO, "Init Servo S2 GPIO %d", SERVO_GPIO_S2);
    servoInitChannel(MCPWM_TIMER_0, MCPWM_OPR_B,
                     SERVO_GPIO_S2, SERVO_S2_DEF_ANGLE);
    servo_current_angle[1] = SERVO_S2_DEF_ANGLE;
#endif
}

void servoSetAngle(servo_id_t id, int8_t angle)
{
    int16_t requested = angle;
    int16_t actual = angle;

    if (id == SERVO_ID_S1)
    {
#ifdef SERVO_GPIO_S1

        requested = constrain(requested, SERVO_S1_MIN_ANGLE, SERVO_S1_MAX_ANGLE);
        actual = requested;
        uint32_t pulse = Servo_Angle_To_Microseconds(actual);
        mcpwm_set_duty_in_us(SERVO_UNIT, MCPWM_TIMER_0, MCPWM_OPR_A, pulse);

        servo_current_angle[0] = (int8_t)requested;
#endif
        return;
    }

    if (id == SERVO_ID_S2)
    {
#ifdef SERVO_GPIO_S2
        requested = constrain(requested, SERVO_S2_MIN_ANGLE, SERVO_S2_MAX_ANGLE);
        actual = SERVO_S2_INVERT_ANGLE ? -requested : requested;
        actual = constrain(actual, SERVO_S2_MIN_ANGLE, SERVO_S2_MAX_ANGLE);

        uint32_t pulse = Servo_Angle_To_Microseconds(actual);

        mcpwm_set_duty_in_us(SERVO_UNIT, MCPWM_TIMER_0, MCPWM_OPR_B, pulse);

        servo_current_angle[1] = (int8_t)requested;
#endif
        return;
    }
}

int8_t servoGetAngle(servo_id_t id)
{
    if (id == SERVO_ID_S1)
        return servo_current_angle[0];

    if (id == SERVO_ID_S2)
        return servo_current_angle[1];

    return 0;
}
