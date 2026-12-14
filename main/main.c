#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_err.h"
#include "config.h"
#include "imu.h"
#include "fusion.h"
#include "radio.h"

static fusion_t states[3];

typedef struct {
    float w, x, y, z;
} quaternion_t;

static quaternion_t quat_from_axis_angle(float ax, float ay, float az, float angle)
{
    float half = angle * 0.5f;
    float s = sinf(half);
    return (quaternion_t){cosf(half), ax * s, ay * s, az * s};
}

static quaternion_t quat_multiply(quaternion_t a, quaternion_t b)
{
    return (quaternion_t){
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    };
}

static void simulate_sensor_data(float t)
{
    float pitch = sinf(t * 3.0f) * 1.3f;
    float twist = sinf(t * 1.5f + 0.5f) * 0.6f;
    float roll = cosf(t * 2.2f) * 0.4f;
    float bend = (sinf(t * 3.0f + 1.0f) * 0.5f + 0.5f) * -1.8f;

    quaternion_t upper = quat_multiply(
        quat_multiply(quat_from_axis_angle(1, 0, 0, pitch),
                      quat_from_axis_angle(0, 1, 0, twist)),
        quat_from_axis_angle(0, 0, 1, roll));
    quaternion_t forearm = quat_multiply(
        upper, quat_from_axis_angle(1, 0, 0, bend));
    quaternion_t wrist = quat_multiply(
        forearm,
        quat_from_axis_angle(0, 0, 1, sinf(t * 2.4f) * 0.25f));
    quaternion_t rotations[3] = {upper, forearm, wrist};

    for (int i = 0; i < 3; i++) {
        float phase = t * 1.7f + i * 0.6f;
        states[i].q0 = rotations[i].w;
        states[i].q1 = rotations[i].x;
        states[i].q2 = rotations[i].y;
        states[i].q3 = rotations[i].z;
        states[i].linear_accel_x = 1.5f * sinf(phase);
        states[i].linear_accel_y = 0.8f * cosf(phase * 0.8f);
        states[i].linear_accel_z = 0.5f * sinf(phase * 0.5f);
    }
}

static bool calibrate_all(void)
{
    printf("Keep ALL THREE sensors still for 3 seconds...\n");
    float sums[3][3] = {0};
    int counts[3] = {0};

    for (int n = 0; n < 300; n++) {
        for (int i = 0; i < 3; i++) {
            imu_sample_t s;
            if (imu_read(i, &s)) {
                sums[i][0] += s.gx;
                sums[i][1] += s.gy;
                sums[i][2] += s.gz;
                counts[i]++;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    for (int i = 0; i < 3; i++) {
        if (counts[i] < 250) {
            printf("Calibration failed sensor %d: %d samples\n", i, counts[i]);
            return false;
        }
        for (int a = 0; a < 3; a++) {
            states[i].gyro_offset[a] = sums[i][a] / counts[i];
        }
        printf("Sensor %d offsets %.3f %.3f %.3f\n", i,
               states[i].gyro_offset[0],
               states[i].gyro_offset[1],
               states[i].gyro_offset[2]);
    }
    return true;
}

void app_main(void)
{
    radio_init();

    gpio_config_t button = {
        .pin_bit_mask = 1ULL << BUTTON_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&button));

    for (int i = 0; i < 3; i++) {
        fusion_reset(&states[i]);
    }

    bool simulation_mode = gpio_get_level(BUTTON_GPIO) == 0;
    if (simulation_mode) {
        printf("Simulation mode selected; release the button to start.\n");
        while (gpio_get_level(BUTTON_GPIO) == 0) {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    } else {
        ESP_ERROR_CHECK(imu_init());
        if (!calibrate_all()) {
            return;
        }
        ESP_ERROR_CHECK(imu_enable_tracking_ranges());
    }

    printf("%s at approximately 50 Hz\n",
           simulation_mode ? "Simulating 3-sensor motion" :
                             "Tracking 2x BMI160 + MPU6050");
    int64_t last = esp_timer_get_time();
    float simulation_time = 0.0f;

    while (1) {
        imu_sample_t samples[3];
        bool valid = true;
        float dt;

        if (simulation_mode) {
            int64_t now = esp_timer_get_time();
            dt = (now - last) / 1000000.0f;
            last = now;
            simulation_time += dt;
            simulate_sensor_data(simulation_time);
        } else {
            for (int i = 0; i < 3; i++) {
                if (!imu_read(i, &samples[i])) {
                    valid = false;
                }
            }
            int64_t now = esp_timer_get_time();
            dt = (now - last) / 1000000.0f;
            last = now;
        }

        if (valid) {
            if (!simulation_mode) {
                for (int i = 0; i < 3; i++) {
                    fusion_update(&states[i], &samples[i], dt);
                }
            }
            bool pressed = (gpio_get_level(BUTTON_GPIO) == 0);
            radio_send(states, pressed);

            for (int i = 0; i < 3; i++) {
                printf("S%d,Q,%.6f,%.6f,%.6f,%.6f,A,%.3f,%.3f,%.3f%s",
                       i,
                       states[i].q0, states[i].q1, states[i].q2, states[i].q3,
                       states[i].linear_accel_x, states[i].linear_accel_y, states[i].linear_accel_z,
                       i == 2 ? "\n" : " | ");
            }
            if (pressed) {
                printf("BUTTON,PRESSED\n");
            }
        } else {
            printf("Sensor read error; skipped frame\n");
        }

        radio_stats();
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
