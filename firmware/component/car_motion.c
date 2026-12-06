#include "car_motion.h"

#include "stdio.h"
#include "esp_log.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "motor.h"

car_motion_t micro_car;

static float line_v = 0;
static float angular_v = 0;
static float speed_L_setup = 0;
static float speed_R_setup = 0;

void Motion_Init(void)
{
    Motor_Init();
}

void Motion_Stop(uint8_t brake)
{
    Motor_Stop(brake);
}

void Motion_Ctrl(float V_x, float V_y, float V_z)
{
    (void)V_y;

    line_v = V_x;
    angular_v = V_z;

    speed_L_setup = line_v - angular_v * ROBOT_APB;
    speed_R_setup = line_v + angular_v * ROBOT_APB;

    Motor_Set_Speed(speed_L_setup, speed_R_setup);
}

void Motion_Get_Speed(car_motion_t *car)
{
    float speed_L = 0.0f;
    float speed_R = 0.0f;

    if (car == NULL) {
        return;
    }

    Motor_Get_Speed(&speed_L, &speed_R);

    car->Vx = (speed_L + speed_R) * 0.5f;
    car->Vy = 0.0f;
    car->Wz = -(speed_L - speed_R) / (2.0f * ROBOT_APB);
}

void Motion_Ctrl_State(uint8_t state, float speed)
{
    if (speed < 0) {
        speed = -speed;
    }

    if (speed > 1.0f) {
        speed = 1.0f;
    }

    switch (state) {
    case MOTION_STOP:
        Motion_Stop(STOP_COAST);
        break;

    case MOTION_RUN:
        Motion_Ctrl(speed, 0, 0);
        break;

    case MOTION_BACK:
        Motion_Ctrl(-speed, 0, 0);
        break;

    case MOTION_LEFT:
        Motion_Ctrl(speed, 0, speed * ROBOT_SPIN_SCALE);
        break;

    case MOTION_RIGHT:
        Motion_Ctrl(speed, 0, -speed * ROBOT_SPIN_SCALE);
        break;

    case MOTION_SPIN_LEFT:
        Motion_Ctrl(0, 0, speed * ROBOT_SPIN_SCALE);
        break;

    case MOTION_SPIN_RIGHT:
        Motion_Ctrl(0, 0, -speed * ROBOT_SPIN_SCALE);
        break;

    case MOTION_BRAKE:
        Motion_Stop(STOP_BRAKE);
        break;

    default:
        break;
    }
}
