#include <stdbool.h>
#include <stdint.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "motor.h"

/* Run a 0.20 m/s left lap, pause 10 seconds, then a 0.50 m/s right lap. */
#define FIRST_SPEED_MPS   0.20f
#define SECOND_SPEED_MPS  0.50f
#define BETWEEN_LAPS_MS   10000U

/* Measure these along the centerline of the lane used by the car. */
#define STRAIGHT_LENGTH_M 1.00f
#define TURN_RADIUS_M     0.40f
#define WHEEL_TRACK_M     0.129f  /* 14.8 cm outside width - 1.9 cm tire width */

/* Tune only after a straight-line test, if the car consistently drifts. */
#define LEFT_TRIM         1.00f
#define RIGHT_TRIM        1.00f

#define PI_F              3.14159265358979323846f

static const char *TAG = "OVAL_DEMO";

static uint32_t duration_ms(float distance_m, float center_speed_mps)
{
    return (uint32_t)(distance_m / center_speed_mps * 1000.0f + 0.5f);
}

static void drive_for(float left_mps, float right_mps, uint32_t time_ms)
{
    /* Actual wiring: left = Motor1, right = Motor3. Both positive = forward. */
    Motor_Set_Speed(left_mps * LEFT_TRIM, 0.0f,
                    right_mps * RIGHT_TRIM, 0.0f);
    vTaskDelay(pdMS_TO_TICKS(time_ms));
}

static void run_lap(float v, bool turn_left)
{
    const float half_track = WHEEL_TRACK_M / 2.0f;
    const float inner_mps = v * (TURN_RADIUS_M - half_track) / TURN_RADIUS_M;
    const float outer_mps = v * (TURN_RADIUS_M + half_track) / TURN_RADIUS_M;
    const uint32_t straight_ms = duration_ms(STRAIGHT_LENGTH_M, v);
    const uint32_t turn_ms = duration_ms(PI_F * TURN_RADIUS_M, v);

    ESP_LOGI(TAG, "Speed %.3f m/s, turn %s", v,
             turn_left ? "LEFT" : "RIGHT");
    ESP_LOGI(TAG, "Straight %lu ms, semicircle %lu ms",
             (unsigned long)straight_ms, (unsigned long)turn_ms);
    ESP_LOGI(TAG, "Turn wheel speeds: inner %.3f, outer %.3f m/s",
             inner_mps, outer_mps);

    for (int segment = 0; segment < 2; ++segment) {
        ESP_LOGI(TAG, "Straight %d", segment + 1);
        drive_for(v, v, straight_ms);

        ESP_LOGI(TAG, "Semicircle %d", segment + 1);
        if (turn_left) {
            drive_for(inner_mps, outer_mps, turn_ms);
        } else {
            drive_for(outer_mps, inner_mps, turn_ms);
        }
    }

    Motor_Stop(STOP_BRAKE);
    ESP_LOGI(TAG, "Lap finished; motors stopped");
}

void app_main(void)
{
    Motor_Init();
    Motor_Stop(STOP_BRAKE);

    if (FIRST_SPEED_MPS <= 0.0f || SECOND_SPEED_MPS <= 0.0f ||
        TURN_RADIUS_M <= WHEEL_TRACK_M / 2.0f) {
        ESP_LOGE(TAG, "Invalid speed, radius, or wheel track");
        return;
    }

    /* Place the car at the start tangent before switching on the battery. */
    ESP_LOGI(TAG, "First lap starts in 3 seconds");
    vTaskDelay(pdMS_TO_TICKS(3000));

    run_lap(FIRST_SPEED_MPS, true);
    ESP_LOGI(TAG, "Stopped for 10 seconds before the right-turn lap");
    vTaskDelay(pdMS_TO_TICKS(BETWEEN_LAPS_MS));
    run_lap(SECOND_SPEED_MPS, false);
    ESP_LOGI(TAG, "Both laps finished; motors stopped");

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
