#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include "stdint.h"
#include "motor.h"

// 小车底盘轮子间距，单位:m
// Car chassis wheel spacing, unit :m#pragma once
#define ROBOT_WIDTH                 (0.126f)
#define ROBOT_LENGTH                (0.228f)

/* 两驱差速：半轮距 = 轮距 / 2 */
#define ROBOT_APB                   (ROBOT_WIDTH / 2.0f)

/* 半径 0.4 m 时，MOTION_RIGHT 的角速度比例 */
#define ROBOT_SPIN_SCALE            (2.5f)

typedef enum _motion_state {
    MOTION_STOP = 0,
    MOTION_RUN,
    MOTION_BACK,
    MOTION_LEFT,
    MOTION_RIGHT,
    MOTION_SPIN_LEFT,
    MOTION_SPIN_RIGHT,
    MOTION_BRAKE,
    MOTION_MAX_STATE
} motion_state_t;

typedef struct _car_motion {
    float Vx;
    float Vy;
    float Wz;
} car_motion_t;

void Motion_Stop(uint8_t brake);
void Motion_Ctrl(float V_x, float V_y, float V_z);
void Motion_Ctrl_State(uint8_t state, float speed);
void Motion_Get_Speed(car_motion_t *car);
void Motion_Init(void);

#ifdef __cplusplus
}
#endif
