#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdatomic.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_err.h"
#include "config.h"
#include "imu.h"
#include "fusion.h"
#include "radio.h"

static fusion_t states[3];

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

typedef struct {
    fusion_t sensors[SENSOR_COUNT];
    int64_t timestamp;
    bool pressed;
} snapshot_t;

static QueueHandle_t latest;
static atomic_uint frames, missed_ticks, read_errors, radio_ticks;

static void sample_task(void *arg)
{
    int64_t last = esp_timer_get_time();
    for (;;) {
        // Collapse pending ticks into one fresh read after a scheduling delay.
        uint32_t ticks = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        missed_ticks += ticks - 1;

        imu_sample_t samples[SENSOR_COUNT];
        bool valid = true;
        for (int i = 0; i < SENSOR_COUNT; i++) {
            if (!imu_read(i, &samples[i])) {
                valid = false;
            }
        }
        if (!valid) {
            read_errors++;
            continue;
        }

        int64_t now = esp_timer_get_time();
        float dt = (now - last) * 1e-6f;
        last = now;
        if (dt <= 0 || dt > 0.1f) {
            dt = 1.0f / IMU_SAMPLE_HZ;
        }

        snapshot_t frame = {
            .timestamp = now,
            .pressed = gpio_get_level(BUTTON_GPIO) == 0,
        };
        for (int i = 0; i < SENSOR_COUNT; i++) {
            fusion_update(&states[i], &samples[i], dt);
            frame.sensors[i] = states[i];
        }
        xQueueOverwrite(latest, &frame);
        frames++;
    }
}

static void transmit_task(void *arg)
{
    snapshot_t frame;
    int64_t last = 0;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        radio_ticks++;
        if (xQueuePeek(latest, &frame, 0) == pdTRUE && frame.timestamp != last) {
            last = frame.timestamp;
            radio_send(frame.sensors, frame.pressed);
        }
    }
}

static void wake_task(void *arg)
{
    xTaskNotifyGive((TaskHandle_t)arg);
}

static void start_periodic(TaskFunction_t fn, const char *name, int priority, int hz)
{
    TaskHandle_t task;
    if (xTaskCreate(fn, name, 4096, NULL, priority, &task) != pdPASS) {
        ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
    }
    esp_timer_handle_t timer;
    esp_timer_create_args_t args = {
        .callback = wake_task,
        .arg = task,
        .name = name,
    };
    ESP_ERROR_CHECK(esp_timer_create(&args, &timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, 1000000 / hz));
}

static void debug_loop(void)
{
    snapshot_t frame;
    int64_t last_frame = 0;
    int64_t last_stats = esp_timer_get_time();
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        xTaskDelayUntil(&wake, configTICK_RATE_HZ / DEBUG_OUTPUT_HZ);
        if (xQueuePeek(latest, &frame, 0) == pdTRUE && frame.timestamp != last_frame) {
            last_frame = frame.timestamp;
            for (int i = 0; i < SENSOR_COUNT; i++) {
                const fusion_t *s = &frame.sensors[i];
                printf("S%d,Q,%.6f,%.6f,%.6f,%.6f,A,%.3f,%.3f,%.3f%s",
                       i, s->q0, s->q1, s->q2, s->q3,
                       s->linear_accel_x, s->linear_accel_y, s->linear_accel_z,
                       i == SENSOR_COUNT - 1 ? "\n" : " | ");
            }
            if (frame.pressed) {
                printf("BUTTON,PRESSED\n");
            }
        }

        int64_t now = esp_timer_get_time();
        if (now - last_stats >= 1000000) {
            float scale = 1e6f / (now - last_stats);
            last_stats = now;
            printf("Fusion %.1f Hz | Radio task %.1f Hz | Missed %u | Read errors %u\n",
                   atomic_exchange(&frames, 0) * scale, atomic_exchange(&radio_ticks, 0) * scale,
                   atomic_exchange(&missed_ticks, 0), atomic_exchange(&read_errors, 0));
            radio_stats();
        }
    }
}

void app_main(void)
{

    gpio_config_t button = {
        .pin_bit_mask = 1ULL << BUTTON_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&button));
    bool ota = gpio_get_level(BUTTON_GPIO) == 0;
    radio_init(ota);
    if (ota) return;

    ESP_ERROR_CHECK(imu_init());

    for (int i = 0; i < 3; i++) {
        fusion_reset(&states[i]);
    }
    if (!calibrate_all()) {
        return;
    }

    ESP_ERROR_CHECK(imu_enable_tracking_ranges());

    latest = xQueueCreate(1, sizeof(snapshot_t));
    if (!latest) {
        ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
    }
    printf("Tracking at %d Hz, ESP-NOW at %d Hz\n", IMU_SAMPLE_HZ, RADIO_TX_HZ);
    start_periodic(sample_task, "sampling", 16, IMU_SAMPLE_HZ);
    start_periodic(transmit_task, "radio", 10, RADIO_TX_HZ);
    debug_loop();
}
