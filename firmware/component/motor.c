#include "motor.h"

#include "stdio.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "driver/pulse_cnt.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "pwm_motor.h"
#include "encoder.h"
#include "pid_ctrl.h"

static const char *TAG = "MOTOR";

/* 两驱映射：0=左轮 M1，1=右轮 M3 */
static const motor_id_t motor_index[MOTOR_MAX_NUM] = {
    MOTOR_ID_M1,
    MOTOR_ID_M3,
};

static const encoder_id encoder_index[MOTOR_MAX_NUM] = {
    ENCODER_ID_M1,
    ENCODER_ID_M3,
};

static float speed_count[MOTOR_MAX_NUM] = {0};

pid_ctrl_parameter_t pid_runtime_param = {0};
pid_ctrl_block_handle_t pid_motor[MOTOR_MAX_NUM];

static float new_pid_output[MOTOR_MAX_NUM] = {0};
static portMUX_TYPE motor_mux = portMUX_INITIALIZER_UNLOCKED;

static volatile float pid_target[MOTOR_MAX_NUM] = {0};
static volatile float pid_enable = 0;

static volatile float read_speed[MOTOR_MAX_NUM] = {0};
static float Motor_Limit_Speed(float speed)
{
    if (speed > MOTOR_MAX_SPEED) {
        return MOTOR_MAX_SPEED;
    }

    if (speed < -MOTOR_MAX_SPEED) {
        return -MOTOR_MAX_SPEED;
    }

    return speed;
}

static void Motor_PID_Ctrl(void)
{
    static int last_count[MOTOR_MAX_NUM] = {0};
    static int cur_count[MOTOR_MAX_NUM] = {0};
    static float real_pulse[MOTOR_MAX_NUM] = {0};
    static float new_speed[MOTOR_MAX_NUM] = {0};

    float target[MOTOR_MAX_NUM];
    float enable;

    taskENTER_CRITICAL(&motor_mux);
    for (int i = 0; i < MOTOR_MAX_NUM; i++) {
        target[i] = pid_target[i];
    }
    enable = pid_enable;
    taskEXIT_CRITICAL(&motor_mux);

    for (int i = 0; i < MOTOR_MAX_NUM; i++) {
        cur_count[i] = Encoder_Get_Count(encoder_index[i]);

        real_pulse[i] = cur_count[i] - last_count[i];
        last_count[i] = cur_count[i];

        read_speed[i] =
            real_pulse[i] *
            (MOTOR_WHEEL_CIRCLE / MOTOR_ENCODER_CIRCLE / MOTOR_PID_PERIOD);

        if (enable) {
            pid_compute(pid_motor[i],
                        target[i] - real_pulse[i],
                        &new_speed[i]);

            PwmMotor_Set_Speed(motor_index[i], (int)new_speed[i]);
            new_pid_output[i] = new_speed[i];
        }
    }
}

static void Motor_Task(void *arg)
{
    ESP_LOGI(TAG, "Start Motor_Task with core:%d", xPortGetCoreID());

    pid_runtime_param.kp = 1.0;
    pid_runtime_param.ki = 0.2;
    pid_runtime_param.kd = 0.2;
    pid_runtime_param.cal_type = PID_CAL_TYPE_INCREMENTAL;
    pid_runtime_param.max_output = PWM_MOTOR_MAX_VALUE;
    pid_runtime_param.min_output = -PWM_MOTOR_MAX_VALUE;
    pid_runtime_param.max_integral = 1000;
    pid_runtime_param.min_integral = -1000;

    pid_ctrl_config_t pid_config = {
        .init_param = pid_runtime_param,
    };

    for (int i = 0; i < MOTOR_MAX_NUM; i++) {
        ESP_ERROR_CHECK(pid_new_control_block(&pid_config, &pid_motor[i]));
    }

    vTaskDelay(pdMS_TO_TICKS(100));

    TickType_t lastWakeTime = xTaskGetTickCount();

    while (1) {
        Motor_PID_Ctrl();
        vTaskDelayUntil(&lastWakeTime, MOTOR_PID_PERIOD);
    }
}

/*
 * speed_left  : 左轮 M1
 * speed_right : 右轮 M3
 */
void Motor_Set_Speed(float speed_left, float speed_right)
{
    static float speed_m[MOTOR_MAX_NUM] = {0};
    float target[MOTOR_MAX_NUM];

    speed_m[0] = Motor_Limit_Speed(speed_left);
    speed_m[1] = Motor_Limit_Speed(speed_right);

    for (int i = 0; i < MOTOR_MAX_NUM; i++) {
        speed_count[i] =
            speed_m[i] /
            (MOTOR_WHEEL_CIRCLE / MOTOR_ENCODER_CIRCLE / MOTOR_PID_PERIOD);

        target[i] = speed_count[i];
    }

    taskENTER_CRITICAL(&motor_mux);
    pid_target[0] = target[0];
    pid_target[1] = target[1];
    pid_enable = 1;
    taskEXIT_CRITICAL(&motor_mux);
}

void Motor_Get_Speed(float *speed_left, float *speed_right)
{
    if (speed_left != NULL) {
        *speed_left = read_speed[0];
    }

    if (speed_right != NULL) {
        *speed_right = read_speed[1];
    }
}

void Motor_Stop(bool brake)
{
    Motor_Set_Speed(0.0f, 0.0f);

    taskENTER_CRITICAL(&motor_mux);
    pid_enable = 0;
    taskEXIT_CRITICAL(&motor_mux);

    PwmMotor_Stop(MOTOR_ID_ALL, brake);
}

void Motor_Update_PID_Parm(float pid_p, float pid_i, float pid_d)
{
    pid_runtime_param.kp = pid_p;
    pid_runtime_param.ki = pid_i;
    pid_runtime_param.kd = pid_d;

    for (int i = 0; i < MOTOR_MAX_NUM; i++) {
        pid_update_parameters(pid_motor[i], &pid_runtime_param);
    }
}

void Motor_Read_PID_Parm(float *out_p, float *out_i, float *out_d)
{
    *out_p = pid_runtime_param.kp;
    *out_i = pid_runtime_param.ki;
    *out_d = pid_runtime_param.kd;
}

void Motor_Init(void)
{
    Encoder_Init();
    PwmMotor_Init();

    xTaskCreatePinnedToCore(Motor_Task,
                            "Motor_Task",
                            10 * 1024,
                            NULL,
                            10,
                            NULL,
                            1);
}
