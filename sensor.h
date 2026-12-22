#ifndef __SENSOR_H__
#define __SENSOR_H__

void sensor_init(void);

unsigned char sensor_read(void);

bit sensor_position(unsigned char sensor_value,
                    int *position);

#endif