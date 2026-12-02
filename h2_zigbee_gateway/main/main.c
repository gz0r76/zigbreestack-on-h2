/* ESP32-H2 Super Mini Zigbee coordinator v2
 * ESP-IDF 5.5, ESP-Zigbee SDK 1.x (legacy API).
 * USB console: ESP_LOGI. UART1: newline-delimited JSON to LTE host.
 * Prototype: device announce and unsolicited ZCL reports only.
 */
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "driver/uart.h"
#include "esp_zigbee_core.h"
#include "platform/esp_zigbee_platform.h"
#include "zdo/esp_zigbee_zdo_command.h"
#include "ha/esp_zigbee_ha_standard.h"

#define MAX_CHILDREN 20
#define COORD_ENDPOINT 1
#define CHANNEL_MASK (1UL << 15)
#define UART_PORT UART_NUM_1
#define UART_TX_GPIO 5 /* Verify on your particular Super Mini PCB */
#define UART_RX_GPIO 4 /* Verify on your particular Super Mini PCB */
#define UART_BAUD 115200

#define ESP_ZB_ZC_CONFIG() { \
    .esp_zb_role = ESP_ZB_DEVICE_TYPE_COORDINATOR, \
    .install_code_policy = false, \
    .nwk_cfg.zczr_cfg = { .max_children = MAX_CHILDREN }, \
}
#define ESP_ZB_DEFAULT_RADIO_CONFIG() { .radio_mode = ZB_RADIO_MODE_NATIVE }
#define ESP_ZB_DEFAULT_HOST_CONFIG() { .host_connection_mode = ZB_HOST_CONNECTION_MODE_NONE }

static const char *TAG = "H2_ZB_GATEWAY";

static void uart_json(const char *s)
{
    uart_write_bytes(UART_PORT, s, strlen(s));
    uart_write_bytes(UART_PORT, "\n", 1);
}

static void network_info(const char *reason)
{
    esp_zb_ieee_addr_t ext_pan;
    esp_zb_get_extended_pan_id(ext_pan);
    uint16_t pan = esp_zb_get_pan_id();
    uint16_t short_addr = esp_zb_get_short_address();
    uint8_t channel = esp_zb_get_current_channel();
    ESP_LOGI(TAG, "%s: channel=%u PAN=0x%04X short=0x%04X extPAN=%02X:%02X:%02X:%02X:%02X:%02X:%02X:%02X",
             reason, channel, pan, short_addr,
             ext_pan[7], ext_pan[6], ext_pan[5], ext_pan[4],
             ext_pan[3], ext_pan[2], ext_pan[1], ext_pan[0]);
    char json[192];
    snprintf(json, sizeof(json),
             "{\"event\":\"network\",\"channel\":%u,\"pan_id\":\"%04X\",\"short_addr\":\"%04X\"}",
             channel, pan, short_addr);
    uart_json(json);
}

static void commissioning(uint8_t mode)
{
    esp_err_t err = esp_zb_bdb_start_top_level_commissioning(mode);
    if (err != ESP_OK) ESP_LOGE(TAG, "Commissioning mode 0x%02X failed to start: %s", mode, esp_err_to_name(err));
}

static void report_attr(const esp_zb_zcl_report_attr_message_t *m)
{
    if (!m || m->status != ESP_ZB_ZCL_STATUS_SUCCESS || !m->attribute.data.value) return;
    uint16_t cluster = m->cluster;
    uint16_t attr = m->attribute.id;
    char json[200];
    /* Standard Zigbee ZCL measurement units. Source identification is a v3 task. */
    if (cluster == 0x0402 && attr == 0 && m->attribute.data.size >= 2) {
        int16_t raw;
        memcpy(&raw, m->attribute.data.value, 2);
        if (raw == INT16_MIN) return;
        ESP_LOGI(TAG, "Temperature report: %.2f C (source not yet tracked)", raw / 100.0);
        snprintf(json, sizeof(json), "{\"event\":\"temperature\",\"celsius\":%.2f}", raw / 100.0);
    } else if (cluster == 0x0405 && attr == 0 && m->attribute.data.size >= 2) {
        uint16_t raw;
        memcpy(&raw, m->attribute.data.value, 2);
        if (raw == UINT16_MAX) return;
        ESP_LOGI(TAG, "Humidity report: %.2f %% (source not yet tracked)", raw / 100.0);
        snprintf(json, sizeof(json), "{\"event\":\"humidity\",\"percent\":%.2f}", raw / 100.0);
    } else if (cluster == 0x0001 && attr == 0x0021 && m->attribute.data.size >= 1) {
        uint8_t raw = *(uint8_t *)m->attribute.data.value;
        if (raw == 0xff) return;
        snprintf(json, sizeof(json), "{\"event\":\"battery\",\"percent\":%.1f}", raw / 2.0);
    } else {
        ESP_LOGI(TAG, "ZCL report: cluster=0x%04X attr=0x%04X type=%u size=%u",
                 cluster, attr, m->attribute.data.type, m->attribute.data.size);
        return;
    }
    uart_json(json);
}

static esp_err_t zb_action_handler(esp_zb_core_action_callback_id_t id, const void *message)
{
    if (id == ESP_ZB_CORE_REPORT_ATTR_CB_ID) report_attr((const esp_zb_zcl_report_attr_message_t *)message);
    return ESP_OK;
}

void esp_zb_app_signal_handler(esp_zb_app_signal_t *signal)
{
    if (!signal || !signal->p_app_signal) return;
    uint32_t *raw_signal = signal->p_app_signal;
    esp_zb_app_signal_type_t type = *raw_signal;
    esp_err_t status = signal->esp_err_status;
    ESP_LOGI(TAG, "Zigbee signal: %s (%u), status=%s",
             esp_zb_zdo_signal_to_string(type), (unsigned)type, esp_err_to_name(status));

    switch (type) {
    case ESP_ZB_ZDO_SIGNAL_SKIP_STARTUP:
        if (status == ESP_OK) commissioning(ESP_ZB_BDB_MODE_INITIALIZATION);
        break;
    case ESP_ZB_BDB_SIGNAL_DEVICE_FIRST_START:
    case ESP_ZB_BDB_SIGNAL_DEVICE_REBOOT:
        if (status != ESP_OK) {
            ESP_LOGE(TAG, "Zigbee initialization failed");
            break;
        }
        if (esp_zb_bdb_is_factory_new()) {
            ESP_LOGI(TAG, "Factory-new coordinator: forming Zigbee network on channel 15");
            commissioning(ESP_ZB_BDB_MODE_NETWORK_FORMATION);
        } else {
            ESP_LOGI(TAG, "Existing Zigbee network restored; not forming a new network");
            network_info("Restored network");
            /* Prototype test mode: reopen joining after every reboot.
             * Disable this behavior before unattended deployment. */
            commissioning(ESP_ZB_BDB_MODE_NETWORK_STEERING);
        }
        break;
    case ESP_ZB_BDB_SIGNAL_FORMATION:
        if (status == ESP_OK) {
            ESP_LOGI(TAG, "Network formation succeeded");
            network_info("Formed network");
            commissioning(ESP_ZB_BDB_MODE_NETWORK_STEERING);
        } else {
            ESP_LOGE(TAG, "Network formation failed: %s", esp_err_to_name(status));
        }
        break;
    case ESP_ZB_BDB_SIGNAL_STEERING:
        if (status == ESP_OK) {
            ESP_LOGI(TAG, "Network steering completed; joining was opened for the stack-defined interval");
            network_info("Steering");
            uart_json("{\"event\":\"steering_complete\"}");
        } else {
            ESP_LOGW(TAG, "Network steering failed: %s", esp_err_to_name(status));
        }
        break;
    case ESP_ZB_ZDO_SIGNAL_DEVICE_ANNCE: {
        esp_zb_zdo_signal_device_annce_params_t *device =
            (esp_zb_zdo_signal_device_annce_params_t *)esp_zb_app_signal_get_params(raw_signal);
        if (!device) break;
        ESP_LOGI(TAG, "Device announced/rejoined: NWK=0x%04X IEEE=%02X:%02X:%02X:%02X:%02X:%02X:%02X:%02X",
                 device->device_short_addr,
                 device->ieee_addr[7], device->ieee_addr[6], device->ieee_addr[5], device->ieee_addr[4],
                 device->ieee_addr[3], device->ieee_addr[2], device->ieee_addr[1], device->ieee_addr[0]);
        char json[200];
        snprintf(json, sizeof(json),
                 "{\"event\":\"device_announce\",\"nwk\":\"%04X\",\"ieee\":\"%02X%02X%02X%02X%02X%02X%02X%02X\"}",
                 device->device_short_addr,
                 device->ieee_addr[7], device->ieee_addr[6], device->ieee_addr[5], device->ieee_addr[4],
                 device->ieee_addr[3], device->ieee_addr[2], device->ieee_addr[1], device->ieee_addr[0]);
        uart_json(json);
        break;
    }
    default:
        break;
    }
}

static void zigbee_task(void *arg)
{
    esp_zb_platform_config_t platform = {
        .radio_config = ESP_ZB_DEFAULT_RADIO_CONFIG(),
        .host_config = ESP_ZB_DEFAULT_HOST_CONFIG(),
    };
    ESP_ERROR_CHECK(esp_zb_platform_config(&platform));
    esp_zb_cfg_t cfg = ESP_ZB_ZC_CONFIG();
    esp_zb_init(&cfg);
    esp_zb_set_primary_network_channel_set(CHANNEL_MASK);
    esp_zb_on_off_light_cfg_t endpoint_cfg = ESP_ZB_DEFAULT_ON_OFF_LIGHT_CONFIG();
    esp_zb_ep_list_t *endpoints = esp_zb_on_off_light_ep_create(COORD_ENDPOINT, &endpoint_cfg);
    esp_zb_device_register(endpoints);
    esp_zb_core_action_handler_register(zb_action_handler);
    ESP_LOGI(TAG, "Starting coordinator Zigbee stack");
    ESP_ERROR_CHECK(esp_zb_start(false));
    esp_zb_stack_main_loop();
}

void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    uart_config_t config = {
        .baud_rate = UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(UART_PORT, 2048, 2048, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_PORT, &config));
    ESP_ERROR_CHECK(uart_set_pin(UART_PORT, UART_TX_GPIO, UART_RX_GPIO,
                                UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_LOGI(TAG, "ESP32-H2 Zigbee coordinator v2 booting");
    uart_json("{\"event\":\"boot\",\"version\":2}");
    if (xTaskCreate(zigbee_task, "zigbee", 8192, NULL, 5, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Could not create Zigbee task");
    }
}
