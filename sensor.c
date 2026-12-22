#include <REG52.H>
#include "sensor.h"

/* 黑线电平：已经确认正确 */
#define BLACK_LEVEL 0

/* 六路传感器 */
sbit S0 = P2^0;
sbit S1 = P2^1;
sbit S2 = P2^2;
sbit S3 = P2^3;
sbit S4 = P2^4;
sbit S5 = P2^5;

/*
 * 每一路保存最近三次采样
 * bit0：最新采样
 * bit1：上一次采样
 * bit2：上上次采样
 */
static unsigned char history[6];

/* 上电后的采样计数，前两拍直接透传原始值 */
static unsigned char sample_count = 0;

/* 初始化 */
void sensor_init(void)
{
    unsigned char i;

    P2 |= 0x3F;

    for (i = 0; i < 6; i++)
    {
        history[i] = 0;
    }

    sample_count = 0;
}

/* 判断三次采样是否至少两次为黑线 */
static unsigned char majority_filter(unsigned char h)
{
    if (((h & 0x03) == 0x03) ||
        ((h & 0x05) == 0x05) ||
        ((h & 0x06) == 0x06))
    {
        return 1;
    }

    return 0;
}

/* 读取六路传感器并进行滤波 */
unsigned char sensor_read(void)
{
    unsigned char raw;
    unsigned char value = 0;
    unsigned char i;

    raw = 0;

    /* 统一转换：检测到黑线记为1 */
    if (S0 == BLACK_LEVEL) raw |= 0x01;
    if (S1 == BLACK_LEVEL) raw |= 0x02;
    if (S2 == BLACK_LEVEL) raw |= 0x04;
    if (S3 == BLACK_LEVEL) raw |= 0x08;
    if (S4 == BLACK_LEVEL) raw |= 0x10;
    if (S5 == BLACK_LEVEL) raw |= 0x20;

    if (sample_count < 3)
        sample_count++;

    /* 每一路独立更新历史记录 */
    for (i = 0; i < 6; i++)
    {
        history[i] <<= 1;

        if (raw & (1 << i))
            history[i] |= 0x01;

        history[i] &= 0x07;

        if (sample_count < 3)
        {
            /* 前两拍直接透传，避免多数表决恒输出0 */
            if (raw & (1 << i))
                value |= (1 << i);
        }
        else if (majority_filter(history[i]))
        {
            /* 多数表决 */
            value |= (1 << i);
        }
    }

    return value;
}

/*
 * 位置计算
 * 最左P2.5 = -500
 * 最右P2.0 = +500
 */
bit sensor_position(unsigned char sensor_value, int *position)
{
    int sum = 0;
    unsigned char count = 0;

    if (sensor_value & 0x20)
    {
        sum -= 500;
        count++;
    }

    if (sensor_value & 0x10)
    {
        sum -= 300;
        count++;
    }

    if (sensor_value & 0x08)
    {
        sum -= 100;
        count++;
    }

    if (sensor_value & 0x04)
    {
        sum += 100;
        count++;
    }

    if (sensor_value & 0x02)
    {
        sum += 300;
        count++;
    }

    if (sensor_value & 0x01)
    {
        sum += 500;
        count++;
    }

    if (count == 0)
    {
        *position = 0;
        return 0;
    }

    *position = sum / count;

    return 1;
}
