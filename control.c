
#include "control.h"
#include "sensor.h"
#include "motor.h"

/* ===== 速度 ===== */
#define BASE_SPEED          17
#define CURVE_SPEED         16
#define SHARP_SPEED         15

/* 允许内侧轮反转，急弯才能转过去 */
#define MIN_SPEED          -24
#define MAX_SPEED           38

/* ===== PD ===== */
#define KP                  10
#define KD                   4
#define MAX_CORRECTION      40

/* ===== 平滑 ===== */
#define CORRECTION_SLEW      8
#define MOTOR_SLEW           6

/* ===== 弯道阈值 ===== */
#define CURVE_THRESHOLD    120
#define SHARP_THRESHOLD   300

/* ===== 丢线保护 ===== */
#define LOST_HOLD_COUNT     2
#define LOST_FORWARD_LIMIT 40
#define LOST_SEARCH_LIMIT 180

/* 直道丢线：慢速直行找线；有方向丢线：原地转向找线 */
#define LOST_FORWARD_SPEED  20
#define SEARCH_INNER       -20
#define SEARCH_OUTER        34

/* ===== Y 字左支：左转进入 ===== */
#define Y_TURN_TIME        200
#define Y_TURN_MIN          25
#define Y_TURN_INNER       -22
#define Y_TURN_OUTER        30
#define Y_FOLLOW_TIME      240
#define Y_CONFIRM_COUNT      3
#define Y_COOLDOWN_TIME    120

/* ===== 状态 ===== */
static int filtered_position = 0;
static int previous_position = 0;
static int applied_correction = 0;

static int current_left_speed = 0;
static int current_right_speed = 0;

static signed char last_side = 0;
static int last_clean_position = 0;

static unsigned char filter_ready = 0;
static unsigned char lost_count = 0;
static unsigned char searching = 0;

static unsigned char y_turn_timer = 0;
static unsigned char y_follow_timer = 0;
static unsigned char y_candidate_count = 0;
static unsigned char y_cooldown_timer = 0;

static unsigned char faulted = 0;


/* ===== 绝对值 ===== */
static int abs_value(int value)
{
    return value < 0 ? -value : value;
}


/* ===== 平滑 ===== */
static int slew_toward(int current, int target, int step)
{
    if (target > current + step)
        return current + step;

    if (target < current - step)
        return current - step;

    return target;
}


/* ===== 限制纠偏 ===== */
static int limit_correction(int value)
{
    if (value > MAX_CORRECTION)
        value = MAX_CORRECTION;

    if (value < -MAX_CORRECTION)
        value = -MAX_CORRECTION;

    return value;
}


/* 严重故障锁存：只有重新上电或复位才能解除。 */
static void control_fault_stop(void)
{
    faulted = 1;
    searching = 0;
    y_turn_timer = 0;
    y_follow_timer = 0;

    current_left_speed = 0;
    current_right_speed = 0;
    motor_stop();
}


/* 全黑或左右最外侧同时黑，不作为可循迹线型。 */
static bit invalid_sensor_pattern(unsigned char value)
{
    if (value == 0x3F)
        return 1;

    if ((value & 0x21) == 0x21)
        return 1;

    return 0;
}


/* ===== 初始化 ===== */
void control_init(void)
{
    filtered_position = 0;
    previous_position = 0;
    applied_correction = 0;

    current_left_speed = 0;
    current_right_speed = 0;

    last_side = 0;
    last_clean_position = 0;

    filter_ready = 0;
    lost_count = 0;
    searching = 0;

    y_turn_timer = 0;
    y_follow_timer = 0;
    y_candidate_count = 0;
    y_cooldown_timer = 0;

    faulted = 0;

    motor_stop();
}


/* ===== 主控制 ===== */
void control_run(void)
{
    unsigned char sensor_value;

    int position;
    int abs_position;
    int derivative;

    int base_speed;
    int target_correction;

    int left_target;
    int right_target;

    unsigned char i;
    unsigned char groups;
    unsigned char black_count;
    unsigned char in_block;

    if (faulted)
    {
        motor_stop();
        return;
    }

    if (y_cooldown_timer > 0)
        y_cooldown_timer--;

    sensor_value = sensor_read();

    if (invalid_sensor_pattern(sensor_value))
    {
        control_fault_stop();
        return;
    }

    /* 左转进左支后的保护期：右侧主线还在视野里就屏蔽它，只跟左支 */
    if (y_follow_timer > 0)
    {
        if ((sensor_value & 0x03) == 0)
        {
            y_follow_timer = 0;
        }
        else if ((sensor_value & 0x3C) != 0)
        {
            sensor_value &= ~0x03;
            y_follow_timer--;
        }
        else
        {
            y_follow_timer = 0;
        }
    }

    /* ===== 丢线保护 ===== */
    if (!sensor_position(sensor_value, &position))
    {
        if (lost_count < 255)
            lost_count++;

        y_candidate_count = 0;

        if (y_turn_timer > 0)
            y_cooldown_timer = Y_COOLDOWN_TIME;

        y_turn_timer = 0;
        y_follow_timer = 0;

        if (lost_count <= LOST_HOLD_COUNT)
        {
            motor_run(current_left_speed,
                      current_right_speed);
            return;
        }

        searching = 1;

        /* 上电还没有检测到有效黑线时保持停车，但不锁死。 */
        if (!filter_ready)
        {
            motor_stop();
            current_left_speed = 0;
            current_right_speed = 0;
            return;
        }

        /* 搜索超时属于严重故障，不能因一次噪声采样自动恢复。 */
        if (lost_count > LOST_SEARCH_LIMIT)
        {
            control_fault_stop();
            return;
        }

        /* 居中丢线：先慢速直行冲过断线；超时后改为原地转找线 */
        if (lost_count <= LOST_FORWARD_LIMIT &&
            filtered_position >= -120 &&
            filtered_position <= 120)
        {
            current_left_speed =
                slew_toward(current_left_speed,
                            LOST_FORWARD_SPEED, MOTOR_SLEW);

            current_right_speed =
                slew_toward(current_right_speed,
                            LOST_FORWARD_SPEED, MOTOR_SLEW);
        }
        else
        {
            signed char dir;

            if (filtered_position < -120)
                dir = -1;
            else if (filtered_position > 120)
                dir = 1;
            else if (last_clean_position < -120)
                dir = -1;
            else if (last_clean_position > 120)
                dir = 1;
            else
                dir = last_side;

            if (dir == 0)
                dir = 1;

            if (dir < 0)
            {
                current_left_speed =
                    slew_toward(current_left_speed,
                                SEARCH_INNER, MOTOR_SLEW);

                current_right_speed =
                    slew_toward(current_right_speed,
                                SEARCH_OUTER, MOTOR_SLEW);
            }
            else
            {
                current_left_speed =
                    slew_toward(current_left_speed,
                                SEARCH_OUTER, MOTOR_SLEW);

                current_right_speed =
                    slew_toward(current_right_speed,
                                SEARCH_INNER, MOTOR_SLEW);
            }
        }

        motor_run(current_left_speed,
                  current_right_speed);
        return;
    }

    /* ===== 找回黑线 ===== */
    lost_count = 0;

    /* ===== 统计黑线特征（Y 字判定用） ===== */
    groups = 0;
    black_count = 0;
    in_block = 0;

    for (i = 0; i < 6; i++)
    {
        if (sensor_value & (1 << i))
        {
            if (!in_block)
            {
                groups++;
                in_block = 1;
            }

            black_count++;
        }
        else
        {
            in_block = 0;
        }
    }

    /* ===== Y 字左支：连续三拍满足条件才允许固定左转 ===== */
    if (y_turn_timer == 0 &&
        y_follow_timer == 0 &&
        y_cooldown_timer == 0 &&
        (black_count >= 4 || groups >= 2) &&
        (sensor_value & 0x30) != 0 &&
        (sensor_value & 0x03) == 0 &&
        abs_value(last_clean_position) <= 150 &&
        abs_value(filtered_position) <= 180 &&
        abs_value(applied_correction) <= 12)
    {
        if (y_candidate_count < Y_CONFIRM_COUNT)
            y_candidate_count++;

        if (y_candidate_count >= Y_CONFIRM_COUNT)
        {
            y_turn_timer = Y_TURN_TIME;
            y_follow_timer = 0;
            y_candidate_count = 0;
        }
    }
    else if (y_turn_timer == 0)
    {
        y_candidate_count = 0;
    }

    /* 只有正常单线时才更新基准位置 */
    if (black_count <= 2 && groups <= 1)
        last_clean_position = position;

    if (!filter_ready || searching)
    {
        filtered_position = position;
        previous_position = position;
        applied_correction = 0;

        derivative = 0;

        filter_ready = 1;
        searching = 0;
    }
    else
    {
        previous_position = filtered_position;

        filtered_position =
            (filtered_position + position * 3) / 4;

        derivative =
            filtered_position - previous_position;
    }

    abs_position = abs_value(filtered_position);

    /* ===== Y 字左转：转到左支回到中间，或超时退出 ===== */
    if (y_turn_timer > 0)
    {
        if (y_turn_timer <= Y_TURN_TIME - Y_TURN_MIN &&
            (sensor_value & 0x30) == 0 &&
            (sensor_value & 0x0C) != 0)
        {
            y_turn_timer = 0;
            y_follow_timer = Y_FOLLOW_TIME;
            y_cooldown_timer = Y_COOLDOWN_TIME;
            y_candidate_count = 0;
            searching = 1;
        }
        else
        {
            if (y_turn_timer == 1)
            {
                y_cooldown_timer = Y_COOLDOWN_TIME;
                y_candidate_count = 0;
            }

            y_turn_timer--;

            current_left_speed =
                slew_toward(current_left_speed,
                            Y_TURN_INNER, MOTOR_SLEW);

            current_right_speed =
                slew_toward(current_right_speed,
                            Y_TURN_OUTER, MOTOR_SLEW);

            motor_run(current_left_speed,
                      current_right_speed);
            return;
        }
    }

    /* 记录最后偏侧，丢线且居中时用来决定转向 */
    if (filtered_position < -60)
        last_side = -1;
    else if (filtered_position > 60)
        last_side = 1;

    /* ===== 提前降速 ===== */
    if (abs_position >= SHARP_THRESHOLD)
        base_speed = SHARP_SPEED;
    else if (abs_position >= CURVE_THRESHOLD)
        base_speed = CURVE_SPEED;
    else
        base_speed = BASE_SPEED;

    /* ===== PD ===== */
    target_correction =
        (filtered_position * KP +
         derivative * KD) / 100;

    target_correction =
        limit_correction(target_correction);

    /* 小误差不追逐 */
    if (abs_position <= 25)
        target_correction = 0;

    applied_correction =
        slew_toward(applied_correction,
                    target_correction,
                    CORRECTION_SLEW);

    /* ===== 左右轮差速 ===== */
    left_target =
        base_speed + applied_correction;

    right_target =
        base_speed - applied_correction;

    if (left_target < MIN_SPEED)
        left_target = MIN_SPEED;

    if (right_target < MIN_SPEED)
        right_target = MIN_SPEED;

    if (left_target > MAX_SPEED)
        left_target = MAX_SPEED;

    if (right_target > MAX_SPEED)
        right_target = MAX_SPEED;

    /* ===== 输出 ===== */
    current_left_speed =
        slew_toward(current_left_speed,
                    left_target,
                    MOTOR_SLEW);

    current_right_speed =
        slew_toward(current_right_speed,
                    right_target,
                    MOTOR_SLEW);

    motor_run(current_left_speed,
              current_right_speed);
}
