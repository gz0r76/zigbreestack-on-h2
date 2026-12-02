/* ESP32-H2 coordinator + newline-delimited JSON over UART.
 * Targets ESP-Zigbee-SDK 1.x APIs; validate against your installed release.
 * This is a starter, not a production-ready universal Zigbee gateway.
 */
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "driver/uart.h"
#include "esp_zigbee_core.h"
#include "platform/esp_zigbee_platform.h"
#include "ha/esp_zigbee_ha_standard.h"
#include "zdo/esp_zigbee_zdo_command.h"

/* Zigbee Coordinator configuration */

#define MAX_CHILDREN 20

#define ESP_ZB_ZC_CONFIG()                          \
{                                                   \
    .esp_zb_role = ESP_ZB_DEVICE_TYPE_COORDINATOR,  \
    .install_code_policy = false,                   \
    .nwk_cfg.zczr_cfg = {                           \
        .max_children = MAX_CHILDREN,               \
    },                                              \
}

#define ESP_ZB_DEFAULT_RADIO_CONFIG()     \
{                                         \
    .radio_mode = ZB_RADIO_MODE_NATIVE,   \
}

#define ESP_ZB_DEFAULT_HOST_CONFIG()     \
{                                         \
    .host_connection_mode = ZB_HOST_CONNECTION_MODE_NONE, \
}
#define UART_PORT UART_NUM_1
#define UART_TX_GPIO 5   /* CHANGE after checking your Super Mini pinout */
#define UART_RX_GPIO 4   /* CHANGE after checking your Super Mini pinout */
#define UART_BAUD 115200
#define COORD_ENDPOINT 1
#define CHANNEL_MASK (1UL << 15) /* Zigbee channel 15 */
#define INSTALLCODE_POLICY false
#define ZB_PRIMARY_CHANNEL_MASK CHANNEL_MASK

static const char *TAG = "H2_ZB_GATEWAY";

static void emit_line(const char *line) {
    uart_write_bytes(UART_PORT, line, strlen(line));
    uart_write_bytes(UART_PORT, "\n", 1);
}

static void emit_attribute(uint16_t cluster, uint16_t attr, uint8_t type,
                           const void *value, size_t len) {
    if (!value) return;
    char line[192];
    if (cluster == 0x0402 && attr == 0x0000 && len >= 2) {
        int16_t raw;
        memcpy(&raw, value, sizeof(raw));
        if (raw == INT16_MIN) return;
        snprintf(line, sizeof(line),
                 "{\"event\":\"attribute\",\"cluster\":\"0402\",\"attribute\":\"0000\",\"temperature_c\":%.2f}",
                 raw / 100.0);
    } else if (cluster == 0x0405 && attr == 0x0000 && len >= 2) {
        uint16_t raw;
        memcpy(&raw, value, sizeof(raw));
        if (raw == 0xFFFF) return;
        snprintf(line, sizeof(line),
                 "{\"event\":\"attribute\",\"cluster\":\"0405\",\"attribute\":\"0000\",\"humidity_pct\":%.2f}",
                 raw / 100.0);
    } else if (cluster == 0x0001 && attr == 0x0021 && len >= 1) {
        snprintf(line, sizeof(line),
                 "{\"event\":\"attribute\",\"cluster\":\"0001\",\"attribute\":\"0021\",\"battery_pct\":%.1f}",
                 (*(const uint8_t *)value) / 2.0);
    } else {
        snprintf(line, sizeof(line),
                 "{\"event\":\"raw_attribute\",\"cluster\":%u,\"attribute\":%u,\"type\":%u,\"size\":%u}",
                 cluster, attr, type, (unsigned)len);
    }
    emit_line(line);
}

static esp_err_t zb_action_handler(esp_zb_core_action_callback_id_t id, const void *message) {
    if (id == ESP_ZB_CORE_REPORT_ATTR_CB_ID) {
        const esp_zb_zcl_report_attr_message_t *m = message;
        if (m && m->status == ESP_ZB_ZCL_STATUS_SUCCESS) {
            emit_attribute(m->cluster, m->attribute.id, m->attribute.data.type,
                           m->attribute.data.value, m->attribute.data.size);
        }
    }
    return ESP_OK;
}

void esp_zb_app_signal_handler(esp_zb_app_signal_t *signal) {
    uint32_t *p = signal->p_app_signal;
    esp_zb_app_signal_type_t type = *p;
    esp_err_t status = signal->esp_err_status;
    switch (type) {
        case ESP_ZB_ZDO_SIGNAL_SKIP_STARTUP:
            ESP_LOGI(TAG, "Starting Zigbee commissioning");
            esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_INITIALIZATION);
            break;
        case ESP_ZB_BDB_SIGNAL_DEVICE_FIRST_START:
        case ESP_ZB_BDB_SIGNAL_DEVICE_REBOOT:
            if (status == ESP_OK) {
                emit_line("{\"event\":\"coordinator_ready\"}");
                esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_NETWORK_FORMATION);
            } else ESP_LOGE(TAG, "Startup failed: %s", esp_err_to_name(status));
            break;
        case ESP_ZB_BDB_SIGNAL_FORMATION:
            if (status == ESP_OK) {
                emit_line("{\"event\":\"network_formed\"}");
                esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_NETWORK_STEERING);
            } else ESP_LOGE(TAG, "Formation failed: %s", esp_err_to_name(status));
            break;
        case ESP_ZB_BDB_SIGNAL_STEERING:
            if (status == ESP_OK) emit_line("{\"event\":\"joining_opened\"}");
            else ESP_LOGW(TAG, "Steering status: %s", esp_err_to_name(status));
            break;
       default:
            ESP_LOGI(TAG,
             "Zigbee signal: %s (%d), status: %s",
             esp_zb_zdo_signal_to_string(type),
             type,
             esp_err_to_name(status));
    break;

    }
}

static void zigbee_task(void *arg) {
    esp_zb_platform_config_t platform = {
        .radio_config = ESP_ZB_DEFAULT_RADIO_CONFIG(),
        .host_config = ESP_ZB_DEFAULT_HOST_CONFIG(),
    };
    ESP_ERROR_CHECK(esp_zb_platform_config(&platform));
    esp_zb_cfg_t cfg = ESP_ZB_ZC_CONFIG();
    esp_zb_init(&cfg);
    esp_zb_set_primary_network_channel_set(ZB_PRIMARY_CHANNEL_MASK);
    esp_zb_on_off_light_cfg_t endpoint_cfg = ESP_ZB_DEFAULT_ON_OFF_LIGHT_CONFIG();
    esp_zb_ep_list_t *endpoints = esp_zb_on_off_light_ep_create(COORD_ENDPOINT, &endpoint_cfg);
    esp_zb_device_register(endpoints);
    esp_zb_core_action_handler_register(zb_action_handler);
    ESP_ERROR_CHECK(esp_zb_start(false));
    esp_zb_stack_main_loop();
}

void app_main(void) {
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    uart_config_t uart_cfg = {
        .baud_rate = UART_BAUD, .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE, .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(UART_PORT, 2048, 2048, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_PORT, &uart_cfg));
    ESP_ERROR_CHECK(uart_set_pin(UART_PORT, UART_TX_GPIO, UART_RX_GPIO,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    emit_line("{\"event\":\"boot\"}");
    xTaskCreate(zigbee_task, "zigbee", 8192, NULL, 5, NULL);
}
