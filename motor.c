
#include <REG52.H>
#include "motor.h"
#include "timer.h"

sbit AIN1 = P1^4;
sbit AIN2 = P1^5;
sbit BIN1 = P1^2;
sbit BIN2 = P1^1;
sbit STBY = P1^3;

#define MOTOR_MAX_DUTY 90

void motor_init(void)
{
    STBY = 0;

    pwm_set_duty(0, 0);

    AIN1 = 0;
    AIN2 = 0;
    BIN1 = 0;
    BIN2 = 0;

    STBY = 1;
}

void motor_left(int speed)
{
    unsigned char duty;
    unsigned char right_duty;

    if (speed > MOTOR_MAX_DUTY)
        speed = MOTOR_MAX_DUTY;

    if (speed < -MOTOR_MAX_DUTY)
        speed = -MOTOR_MAX_DUTY;

    right_duty = pwm_get_right();

    if (speed < 0)
    {
        duty = (unsigned char)(-speed);
    }
    else
    {
        duty = (unsigned char)speed;
    }

    /* 先关闭左轮PWM */
    pwm_set_duty(0, right_duty);

    /* 设置方向 */
    if (speed > 0)
    {
        AIN1 = 1;
        AIN2 = 0;
    }
    else if (speed < 0)
    {
        AIN1 = 0;
        AIN2 = 1;
    }
    else
    {
        AIN1 = 0;
        AIN2 = 0;
    }

    /* 恢复目标PWM */
    pwm_set_duty(duty, right_duty);
}

void motor_right(int speed)
{
    unsigned char duty;
    unsigned char left_duty;

    if (speed > MOTOR_MAX_DUTY)
        speed = MOTOR_MAX_DUTY;

    if (speed < -MOTOR_MAX_DUTY)
        speed = -MOTOR_MAX_DUTY;

    left_duty = pwm_get_left();

    if (speed < 0)
    {
        duty = (unsigned char)(-speed);
    }
    else
    {
        duty = (unsigned char)speed;
    }

    /* 先关闭右轮PWM */
    pwm_set_duty(left_duty, 0);

    /* 设置方向 */
    if (speed > 0)
    {
        BIN1 = 1;
        BIN2 = 0;
    }
    else if (speed < 0)
    {
        BIN1 = 0;
        BIN2 = 1;
    }
    else
    {
        BIN1 = 0;
        BIN2 = 0;
    }

    /* 恢复目标PWM */
    pwm_set_duty(left_duty, duty);
}

void motor_run(int left, int right)
{
    motor_left(left);
    motor_right(right);
}

void motor_stop(void)
{
    pwm_set_duty(0, 0);

    /* 短接刹车，避免惯性滑行 */
    AIN1 = 1;
    AIN2 = 1;
    BIN1 = 1;
    BIN2 = 1;
}
