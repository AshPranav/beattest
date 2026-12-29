#pragma once

#include <stdint.h>

#define BMI_MOSI 6
#define BMI_MISO 5
#define BMI_SCLK 4
#define BMI1_CS  3
#define BMI2_CS  10

#define MPU_SDA  8
#define MPU_SCL  9
#define MPU_ADDR 0x69

#define BUTTON_GPIO 7

#define IMU_SAMPLE_HZ 400
#define RADIO_TX_HZ 200
#define DEBUG_OUTPUT_HZ 20
#define MADGWICK_BETA_MAX 0.16f
#define MADGWICK_BETA_MIN 0.01f
#define ACCEL_DEVIATION_LOW 0.05f
#define ACCEL_DEVIATION_HIGH 0.30f
#define BETA_RECOVERY_TAU 0.10f
#define DEG_TO_RAD    0.017453292519943295f
#define GRAVITY       9.80665f

#define ESPNOW_WIFI_CHANNEL 1
#define PACKET_TYPE_SENSOR  1
#define SENSOR_COUNT        3

static const uint8_t receiver_mac[6] = {0x34, 0xb7, 0xda, 0xfb, 0x23, 0xf8};
