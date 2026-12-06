#include <stdio.h>
#include <stdint.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "car_motion.h"
#include "motor.h"

static const char *TAG = "MAIN";

/*
 * 标定：Motion_Ctrl 的 1.0 指令对应多少物理量。
 *
 * 如果 Vx=1.0 对应 1 m/s，则填 1.0；
 * 如果 Vx=1.0 对应 0.5 m/s，则填 0.5。
 *
 * 如果 Vz=1.0 对应 1 rad/s，则填 1.0；
 * 如果 Vz=1.0 对应 5 rad/s，则填 5.0。
 */
#define VX_PER_CMD_MPS     1.0f
#define VZ_PER_CMD_RADPS   1.0f

#define PI_F               3.1415926f

/* 代码约定：正 Vz 左转，因此右转取负 */
#define RIGHT_TURN_SIGN    (-1.0f)

#define CMD_VX(v_mps)      ((v_mps) / VX_PER_CMD_MPS)
#define CMD_VZ(w_radps)    ((w_radps) / VZ_PER_CMD_RADPS)

/*
 * 保持一个运动段运行指定时间。
 * 不在段与段之间停车，避免反复加减速影响路径。
 */
static void run_segment(float vx_cmd, float wz_cmd, uint32_t duration_ms)
{
    Motion_Ctrl(vx_cmd, 0.0f, wz_cmd);
    vTaskDelay(pdMS_TO_TICKS(duration_ms));
}

void app_main(void)
{
    const float v = 0.5f;          /* 线速度，m/s */
    const float R = 0.4f;          /* 转弯半径，m */
    const float omega = v / R;     /* 角速度，rad/s，1.25 */

    const uint32_t t_forward_ms =
        (uint32_t)(1000.0f * 1.0f / v + 0.5f);      /* 2000 ms */

    const uint32_t t_turn_ms =
        (uint32_t)(1000.0f * PI_F / omega + 0.5f);  /* 2513 ms */

    Motor_Init();
    vTaskDelay(pdMS_TO_TICKS(1000));

    Motion_Stop(STOP_BRAKE);
    vTaskDelay(pdMS_TO_TICKS(200));

    /* 1. 前进 1 m */
    ESP_LOGI(TAG, "1) forward 1.0 m, v=%.2f m/s", v);
    run_segment(CMD_VX(v), 0.0f, t_forward_ms);

    /* 2. 右转半圈，半径 0.4 m */
    ESP_LOGI(TAG, "2) right half circle, R=%.2f m, omega=%.2f rad/s",
             R, omega);
    run_segment(CMD_VX(v),
                CMD_VZ(RIGHT_TURN_SIGN * omega),
                t_turn_ms);

    /* 3. 再前进 1 m */
    ESP_LOGI(TAG, "3) forward 1.0 m");
    run_segment(CMD_VX(v), 0.0f, t_forward_ms);

    /* 4. 再右转半圈 */
    ESP_LOGI(TAG, "4) right half circle");
    run_segment(CMD_VX(v),
                CMD_VZ(RIGHT_TURN_SIGN * omega),
                t_turn_ms);

    /* 5. 停止 */
    Motion_Stop(STOP_BRAKE);
    ESP_LOGI(TAG, "sequence done, expected back to start");

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
