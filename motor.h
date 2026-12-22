#ifndef __MOTOR_H__
#define __MOTOR_H__

void motor_init(void);

void motor_left(int speed);

void motor_right(int speed);

void motor_run(int left, int right);

void motor_stop(void);

#endif