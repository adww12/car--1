#ifndef __TIMER_H__
#define __TIMER_H__

void timer0_init(void);

void pwm_set_duty(unsigned char left,
                  unsigned char right);

unsigned char pwm_get_left(void);

unsigned char pwm_get_right(void);

#endif