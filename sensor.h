#ifndef __SENSOR_H__
#define __SENSOR_H__

void sensor_init(void);

unsigned char sensor_read(void);

/* 由 Timer0 中断调用，用于上电屏蔽计时。 */
void sensor_timer_tick(void);

bit sensor_position(unsigned char sensor_value,
                    int *position);

#endif