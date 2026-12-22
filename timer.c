#include <REG52.H>
#include "timer.h"
#include "sensor.h"

sbit PWMA = P1^6;
sbit PWMB = P1^0;

#define T0_RELOAD_H 0xFF
#define T0_RELOAD_L 0xA4

#define PWM_STEPS 100

/* 11.0592 MHz、12T 下约 200 ms：2004 * 99.826 us。 */
#define PWM_TIMEOUT_TICKS 2004

volatile unsigned char pwm_tick = 0;
volatile unsigned char left_duty = 0;
volatile unsigned char right_duty = 0;

static volatile unsigned int pwm_refresh_age = 0;
static volatile unsigned char pwm_timed_out = 0;

void pwm_set_duty(unsigned char left,
                  unsigned char right)
{
    unsigned char old_ea;

    if (left > 100) left = 100;
    if (right > 100) right = 100;

    /* 占空比和超时计数必须成对、原子地更新。 */
    old_ea = EA;
    EA = 0;

    if (!pwm_timed_out)
    {
        left_duty = left;
        right_duty = right;
        pwm_refresh_age = 0;

        /* 立即拉低物理引脚，不能只等下一次中断。 */
        if (left == 0)
            PWMA = 0;

        if (right == 0)
            PWMB = 0;
    }

    EA = old_ea;
}

unsigned char pwm_get_left(void)
{
    return left_duty;
}

unsigned char pwm_get_right(void)
{
    return right_duty;
}

void timer0_init(void)
{
    TR0 = 0;
    ET0 = 0;

    PWMA = 0;
    PWMB = 0;
    pwm_tick = 0;
    left_duty = 0;
    right_duty = 0;
    pwm_refresh_age = 0;
    pwm_timed_out = 0;

    TMOD &= 0xF0;
    TMOD |= 0x01;

    TH0 = T0_RELOAD_H;
    TL0 = T0_RELOAD_L;

    ET0 = 1;
    EA = 1;
    TR0 = 1;
}

void timer0_isr(void) interrupt 1
{
    TH0 = T0_RELOAD_H;
    TL0 = T0_RELOAD_L;

    sensor_timer_tick();

    /* 主循环约 200 ms 没有刷新输出，就锁存关闭 PWM。 */
    if (!pwm_timed_out)
    {
        if (pwm_refresh_age < 0xFFFF)
            pwm_refresh_age++;

        if (pwm_refresh_age >= PWM_TIMEOUT_TICKS)
        {
            pwm_timed_out = 1;
            left_duty = 0;
            right_duty = 0;
            PWMA = 0;
            PWMB = 0;
        }
    }

    pwm_tick++;

    if (pwm_tick >= PWM_STEPS)
        pwm_tick = 0;

    if (!pwm_timed_out)
    {
        PWMA = (pwm_tick < left_duty);
        PWMB = (pwm_tick < right_duty);
    }
    else
    {
        PWMA = 0;
        PWMB = 0;
    }
}