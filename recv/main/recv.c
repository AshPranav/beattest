#include <stdint.h>
#include <string.h>

#include "driver/usb_serial_jtag.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#define RECEIVER_MAC_SIZE 6U
#define SENSOR_PACKET_SIZE 92U
#define TRACKER_ESPNOW_CHANNEL 1U
#define RECEIVER_QUEUE_LENGTH 32U

static const uint8_t RIGHT_CONTROLLER_MAC[RECEIVER_MAC_SIZE] = {
    0x48, 0xF6, 0xEE, 0x15, 0xBB, 0x84};
static const uint8_t LEFT_CONTROLLER_MAC[RECEIVER_MAC_SIZE] = {
    0x48, 0xF6, 0xEE, 0x17, 0x5B, 0xD8};

static const uint8_t receiver_mac[6] = {0x34, 0xb7, 0xda, 0xfb, 0x23, 0xf8};

typedef struct {
  float q0, q1, q2, q3;
  float accel_x, accel_y, accel_z;
} sensor_values_t;

typedef struct {
  uint8_t packet_type;
  uint8_t button_pressed;
  uint8_t sensor_count;
  uint8_t reserved;
  uint32_t sequence_number;
  sensor_values_t sensors[3];
} multi_sensor_packet_t;

_Static_assert(sizeof(multi_sensor_packet_t) == SENSOR_PACKET_SIZE,
               "sensor packet size must match the wire format");

typedef struct {
  uint8_t sender_mac[RECEIVER_MAC_SIZE];
  uint8_t payload[SENSOR_PACKET_SIZE];
  size_t payload_size;
  uint8_t controller_side;
} receiver_event_t;

#define MAGIC 0x12, 0xAB, 0xCD, 0xEF

typedef struct {
  uint8_t magic[4];
  multi_sensor_packet_t packet;
  bool side;
} usb_wire_format_t;

static QueueHandle_t receiver_queue;

static void receiver_task(void* arg) {
  receiver_event_t event;
  while (xQueueReceive(receiver_queue, &event, portMAX_DELAY) == pdTRUE) {
    usb_wire_format_t data = {
        .side = event.controller_side,
        .magic = {MAGIC}
    };
    memcpy(&data.packet, event.payload, sizeof(event.payload));

    usb_serial_jtag_write_bytes(&data, sizeof(data), pdMS_TO_TICKS(20));
  }
  vTaskDelete(NULL);
}

static void espnow_receive_cb(const esp_now_recv_info_t* info,
                              const uint8_t* data, int data_len) {
  if (info == NULL || info->src_addr == NULL || data == NULL || data_len <= 0) {
    return;
  }
  if (data_len != (int)sizeof(multi_sensor_packet_t)) return;

  uint8_t side;
  if (memcmp(info->src_addr, RIGHT_CONTROLLER_MAC, RECEIVER_MAC_SIZE) == 0) {
    side = 0U;
  } else if (memcmp(info->src_addr, LEFT_CONTROLLER_MAC, RECEIVER_MAC_SIZE) ==
             0) {
    side = 1U;
  } else {
    return;
  }

  receiver_event_t event = {
      .payload_size = (size_t)data_len,
      .controller_side = side,
  };
  memcpy(event.sender_mac, info->src_addr, sizeof(event.sender_mac));
  memcpy(event.payload, data, event.payload_size);
  (void)xQueueSend(receiver_queue, &event, 0);
}

static void espnow_init(void) {
  ESP_ERROR_CHECK(esp_netif_init());
  ESP_ERROR_CHECK(esp_event_loop_create_default());
  wifi_init_config_t config = WIFI_INIT_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_wifi_init(&config));
  ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
  ESP_ERROR_CHECK(esp_wifi_start());
  ESP_ERROR_CHECK(esp_wifi_set_mac(WIFI_IF_STA,receiver_mac));
  ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
  ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(34));
  ESP_ERROR_CHECK(
      esp_wifi_set_channel(TRACKER_ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE));
  ESP_ERROR_CHECK(esp_now_init());
  ESP_ERROR_CHECK(esp_now_register_recv_cb(espnow_receive_cb));
}

void app_main(void) {
  esp_err_t result = nvs_flash_init();
  if (result == ESP_ERR_NVS_NO_FREE_PAGES ||
      result == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    ESP_ERROR_CHECK(nvs_flash_erase());
    result = nvs_flash_init();
  }
  ESP_ERROR_CHECK(result);

  usb_serial_jtag_driver_config_t config =
      USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&config));

  receiver_queue =
      xQueueCreate(RECEIVER_QUEUE_LENGTH, sizeof(receiver_event_t));
  if (receiver_queue == NULL) {
    ESP_LOGE("arm-recv", "failed to create receiver queue");
    return;
  }
  if (xTaskCreate(receiver_task, "receiver", 3072, NULL, 5, NULL) != pdPASS) {
    ESP_LOGE("arm-recv", "failed to create receiver task");
    vQueueDelete(receiver_queue);
    return;
  }
  espnow_init();
  ESP_LOGI("arm-recv", "ESP-NOW init complete");
}
