#include "ota.h"
#include "config.h"
#include "esp_http_server.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static esp_err_t update(httpd_req_t *req)
{
    const esp_partition_t *slot = esp_ota_get_next_update_partition(NULL);
    size_t left = req->content_len;
    if (!slot || !left || left > slot->size) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid firmware size");
        return ESP_FAIL;
    }

    esp_ota_handle_t handle;
    if (esp_ota_begin(slot, left, &handle) != ESP_OK) {
        goto failed;
    }
    // The HTTP server processes one request at a time.
    static char buf[1024];
    while (left) {
        int n = httpd_req_recv(req, buf, left < sizeof(buf) ? left : sizeof(buf));
        if (n <= 0 || esp_ota_write(handle, buf, n) != ESP_OK) {
            esp_ota_abort(handle);
            goto failed;
        }
        left -= n;
    }
    if (esp_ota_end(handle) != ESP_OK || esp_ota_set_boot_partition(slot) != ESP_OK) {
        goto failed;
    }

    httpd_resp_sendstr(req, "Update complete, restarting\n");
    vTaskDelay(pdMS_TO_TICKS(500));
    esp_restart();

failed:
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Update failed");
    return ESP_FAIL;
}

void ota_start(void)
{
    wifi_config_t wifi = {
        .ap = {
            .ssid = OTA_SSID,
            .password = OTA_PASSWORD,
            .authmode = WIFI_AUTH_WPA2_PSK,
            .max_connection = 1,
        },
    };

    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(34));

    httpd_handle_t server;
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.stack_size = 8192;
    ESP_ERROR_CHECK(httpd_start(&server, &config));
    const httpd_uri_t upload = {
        .uri = "/update",
        .method = HTTP_POST,
        .handler = update,
    };
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &upload));
}
