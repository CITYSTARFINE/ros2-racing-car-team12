#include "pwm_motor.h"

#include "stdio.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "esp_log.h"
#include "driver/mcpwm_prelude.h"

#include "bdc_motor.h"

static const char *TAG = "PWM_MOTOR";

bdc_motor_handle_t motor_m1 = NULL;
bdc_motor_handle_t motor_m3 = NULL;

static bool stop_brake = false;

static int PwmMotor_Ignore_Dead_Zone(int speed)
{
    if (speed > 0) {
        return speed + PWM_MOTOR_DEAD_ZONE;
    }

    if (speed < 0) {
        return speed - PWM_MOTOR_DEAD_ZONE;
    }

    return 0;
}

static int PwmMotor_Limit_Speed(int speed)
{
    if (speed > PWM_MOTOR_DUTY_TICK_MAX) {
        return PWM_MOTOR_DUTY_TICK_MAX;
    }

    if (speed < -PWM_MOTOR_DUTY_TICK_MAX) {
        return -PWM_MOTOR_DUTY_TICK_MAX;
    }

    return speed;
}

static void PwmMotor_Init_M1(void)
{
    bdc_motor_config_t motor_config = {
        .pwm_freq_hz = PWM_MOTOR_FREQ_HZ,
        .pwma_gpio_num = PWM_GPIO_M1B,
        .pwmb_gpio_num = PWM_GPIO_M1A,
    };

    bdc_motor_mcpwm_config_t mcpwm_config = {
        .group_id = PWM_MOTOR_TIMER_GROUP_ID_M1,
        .resolution_hz = PWM_MOTOR_TIMER_RESOLUTION_HZ,
    };

    bdc_motor_handle_t motor = NULL;

    ESP_ERROR_CHECK(bdc_motor_new_mcpwm_device(&motor_config,
                                               &mcpwm_config,
                                               &motor));
    ESP_ERROR_CHECK(bdc_motor_enable(motor));

    motor_m1 = motor;
    ESP_LOGI(TAG, "M1 handle=%p", motor_m1);
}

static void PwmMotor_Init_M3(void)
{
    bdc_motor_config_t motor_config = {
        .pwm_freq_hz = PWM_MOTOR_FREQ_HZ,
        .pwma_gpio_num = PWM_GPIO_M3A,
        .pwmb_gpio_num = PWM_GPIO_M3B,
    };

    bdc_motor_mcpwm_config_t mcpwm_config = {
        .group_id = PWM_MOTOR_TIMER_GROUP_ID_M3,
        .resolution_hz = PWM_MOTOR_TIMER_RESOLUTION_HZ,
    };

    bdc_motor_handle_t motor = NULL;

    ESP_ERROR_CHECK(bdc_motor_new_mcpwm_device(&motor_config,
                                               &mcpwm_config,
                                               &motor));
    ESP_ERROR_CHECK(bdc_motor_enable(motor));

    motor_m3 = motor;
    ESP_LOGI(TAG, "M3 handle=%p", motor_m3);
}

static void PwmMotor_Set_Speed_One(bdc_motor_handle_t motor, int speed)
{
    if (motor == NULL) {
        return;
    }

    speed = PwmMotor_Ignore_Dead_Zone(speed);
    speed = PwmMotor_Limit_Speed(speed);

    if (speed > 0) {
        ESP_ERROR_CHECK(bdc_motor_forward(motor));
        ESP_ERROR_CHECK(bdc_motor_set_speed(motor, speed));
    } else if (speed < 0) {
        ESP_ERROR_CHECK(bdc_motor_reverse(motor));
        ESP_ERROR_CHECK(bdc_motor_set_speed(motor, -speed));
    } else {
        if (stop_brake) {
            ESP_ERROR_CHECK(bdc_motor_brake(motor));
        } else {
            ESP_ERROR_CHECK(bdc_motor_coast(motor));
        }
    }
}

static void PwmMotor_Set_Speed_M1(int speed)
{
    PwmMotor_Set_Speed_One(motor_m1, speed);
}

static void PwmMotor_Set_Speed_M3(int speed)
{
    PwmMotor_Set_Speed_One(motor_m3, speed);
}

void PwmMotor_Set_Speed_All(int speed_1, int speed_2)
{
    PwmMotor_Set_Speed_M1(speed_1);
    PwmMotor_Set_Speed_M3(speed_2);
}

void PwmMotor_Set_Speed(motor_id_t motor_id, int speed)
{
    switch (motor_id) {
    case MOTOR_ID_M1:
        PwmMotor_Set_Speed_M1(speed);
        break;

    case MOTOR_ID_M3:
        PwmMotor_Set_Speed_M3(speed);
        break;

    case MOTOR_ID_ALL:
        PwmMotor_Set_Speed_M1(speed);
        PwmMotor_Set_Speed_M3(speed);
        break;

    default:
        break;
    }
}

void PwmMotor_Stop(motor_id_t motor_id, bool brake)
{
    if (brake) {
        switch (motor_id) {
        case MOTOR_ID_M1:
            if (motor_m1 != NULL) {
                ESP_ERROR_CHECK(bdc_motor_brake(motor_m1));
            }
            break;

        case MOTOR_ID_M3:
            if (motor_m3 != NULL) {
                ESP_ERROR_CHECK(bdc_motor_brake(motor_m3));
            }
            break;

        case MOTOR_ID_ALL:
            if (motor_m1 != NULL) {
                ESP_ERROR_CHECK(bdc_motor_brake(motor_m1));
            }
            if (motor_m3 != NULL) {
                ESP_ERROR_CHECK(bdc_motor_brake(motor_m3));
            }
            break;

        default:
            break;
        }

        stop_brake = true;
    } else {
        switch (motor_id) {
        case MOTOR_ID_M1:
            if (motor_m1 != NULL) {
                ESP_ERROR_CHECK(bdc_motor_coast(motor_m1));
            }
            break;

        case MOTOR_ID_M3:
            if (motor_m3 != NULL) {
                ESP_ERROR_CHECK(bdc_motor_coast(motor_m3));
            }
            break;

        case MOTOR_ID_ALL:
            if (motor_m1 != NULL) {
                ESP_ERROR_CHECK(bdc_motor_coast(motor_m1));
            }
            if (motor_m3 != NULL) {
                ESP_ERROR_CHECK(bdc_motor_coast(motor_m3));
            }
            break;

        default:
            break;
        }

        stop_brake = false;
    }
}

void PwmMotor_Init(void)
{
    ESP_LOGI(TAG, "Init PwmMotor Device");

    PwmMotor_Init_M1();
    PwmMotor_Init_M3();

    ESP_LOGI(TAG, "PwmMotor init done, m1=%p, m3=%p", motor_m1, motor_m3);
}
