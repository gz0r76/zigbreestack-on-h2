/* ESP32-H2 Super Mini Zigbee coordinator v3.1
 * ESP-IDF 5.5, ESP-Zigbee-SDK 1.x
 * Adds delayed interview of already-paired TS0201 after network restore.
 * Prototype: no binding/configure-reporting or persistent device registry.
 */
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include <limits.h>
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

#define COORD_EP 1
#define MAX_CHILDREN 20
#define UART_PORT UART_NUM_1
#define UART_TX_GPIO 5 /* Verify against your board pinout */
#define UART_RX_GPIO 4 /* Verify against your board pinout */
#define ZB_CHANNEL_MASK (1UL << 15)
#define MAX_DEVICES 12
#define MAX_ENDPOINTS 16
#define TEST_NWK_ADDR 0xCA6C /* Last known address, can change on rejoin */
#define TEST_INTERVIEW_DELAY_MS 5000

#define ESP_ZB_ZC_CONFIG() { .esp_zb_role=ESP_ZB_DEVICE_TYPE_COORDINATOR, .install_code_policy=false, .nwk_cfg.zczr_cfg={.max_children=MAX_CHILDREN} }
#define ESP_ZB_DEFAULT_RADIO_CONFIG() { .radio_mode=ZB_RADIO_MODE_NATIVE }
#define ESP_ZB_DEFAULT_HOST_CONFIG() { .host_connection_mode=ZB_HOST_CONNECTION_MODE_NONE }

static const char *TAG = "H2_ZB_V31";
static const uint8_t test_ieee[8] = {0xE6,0xB2,0x07,0x0B,0xA8,0x38,0xC1,0xA4};

typedef struct {
    bool used;
    uint16_t nwk;
    esp_zb_ieee_addr_t ieee;
    uint8_t ep;
    bool has_temp, has_hum, has_battery;
} device_t;
static device_t devices[MAX_DEVICES];
static bool test_interview_scheduled;

static void emit(const char *line) {
    uart_write_bytes(UART_PORT,line,strlen(line));
    uart_write_bytes(UART_PORT,"\n",1);
}
static void ieee_text(const uint8_t *ieee,char *out,size_t n) {
    snprintf(out,n,"%02X:%02X:%02X:%02X:%02X:%02X:%02X:%02X",
             ieee[7],ieee[6],ieee[5],ieee[4],ieee[3],ieee[2],ieee[1],ieee[0]);
}
static device_t *find_device(uint16_t nwk) {
    for(int i=0;i<MAX_DEVICES;i++) if(devices[i].used && devices[i].nwk==nwk) return &devices[i];
    return NULL;
}
static device_t *upsert_device(uint16_t nwk,const uint8_t *ieee) {
    device_t *d=find_device(nwk);
    if(!d) {
        /* Rejoin may assign a different NWK address to the same IEEE device. */
        for(int i=0;i<MAX_DEVICES;i++)
            if(devices[i].used && memcmp(devices[i].ieee,ieee,8)==0) { d=&devices[i]; break; }
    }
    if(!d) for(int i=0;i<MAX_DEVICES;i++) if(!devices[i].used) {
        d=&devices[i]; memset(d,0,sizeof(*d)); d->used=true; break;
    }
    if(d) { d->nwk=nwk; memcpy(d->ieee,ieee,8); }
    return d;
}
static void read_attribute(device_t *d,uint8_t ep,uint16_t cluster,uint16_t attr) {
    esp_zb_zcl_read_attr_cmd_t req={0};
    req.address_mode=ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
    req.zcl_basic_cmd.src_endpoint=COORD_EP;
    req.zcl_basic_cmd.dst_endpoint=ep;
    req.zcl_basic_cmd.dst_addr_u.addr_short=d->nwk;
    req.clusterID=cluster;
    req.attr_number=1;
    req.attr_field=&attr;
    esp_err_t err=esp_zb_zcl_read_attr_cmd_req(&req);
    ESP_LOGI(TAG,"Read NWK=0x%04X EP=%u cluster=0x%04X attr=0x%04X: %s",
             d->nwk,ep,cluster,attr,esp_err_to_name(err));
}
static void read_sensor(device_t *d) {
    if(!d || !d->ep) return;
    read_attribute(d,d->ep,0x0000,0x0004);
    read_attribute(d,d->ep,0x0000,0x0005);
    if(d->has_temp) read_attribute(d,d->ep,0x0402,0x0000);
    if(d->has_hum) read_attribute(d,d->ep,0x0405,0x0000);
    if(d->has_battery) read_attribute(d,d->ep,0x0001,0x0021);
}
typedef struct { uint16_t nwk; uint8_t ep; } interview_ctx_t;
static void simple_cb(esp_zb_zdp_status_t status,esp_zb_af_simple_desc_1_1_t *desc,void *user_ctx) {
    interview_ctx_t *ctx=user_ctx;
    if(!ctx) return;
    device_t *d=find_device(ctx->nwk);
    if(status==ESP_ZB_ZDP_STATUS_SUCCESS && desc && d) {
        ESP_LOGI(TAG,"Descriptor NWK=0x%04X EP=%u profile=0x%04X device=0x%04X in=%u out=%u",
                 d->nwk,desc->endpoint,desc->app_profile_id,desc->app_device_id,
                 desc->app_input_cluster_count,desc->app_output_cluster_count);
        bool temp=false,hum=false,battery=false;
        for(unsigned i=0;i<desc->app_input_cluster_count;i++) {
            uint16_t c=desc->app_cluster_list[i];
            ESP_LOGI(TAG,"  server cluster 0x%04X",c);
            if(c==0x0402) temp=true;
            if(c==0x0405) hum=true;
            if(c==0x0001) battery=true;
        }
        /* Prefer endpoint with temperature or humidity, not Green Power EP 242. */
        if(temp || hum || (!d->ep && desc->endpoint!=242)) {
            d->ep=desc->endpoint;
            d->has_temp=temp; d->has_hum=hum; d->has_battery=battery;
            char msg[192];
            snprintf(msg,sizeof(msg),"{\"event\":\"descriptor\",\"nwk\":\"%04X\",\"ep\":%u,\"temperature\":%s,\"humidity\":%s,\"battery\":%s}",
                     d->nwk,d->ep,temp?"true":"false",hum?"true":"false",battery?"true":"false");
            emit(msg);
            read_sensor(d);
        }
    } else ESP_LOGW(TAG,"Simple descriptor failed NWK=0x%04X EP=%u status=%d",ctx->nwk,ctx->ep,status);
    free(ctx);
}
static void active_cb(esp_zb_zdp_status_t status,uint8_t ep_count,uint8_t *eps,void *user_ctx) {
    interview_ctx_t *ctx=user_ctx;
    if(!ctx) return;
    ESP_LOGI(TAG,"Active endpoints NWK=0x%04X status=%d count=%u",ctx->nwk,status,ep_count);
    if(status==ESP_ZB_ZDP_STATUS_SUCCESS && eps) {
        for(unsigned i=0;i<ep_count && i<MAX_ENDPOINTS;i++) {
            if(eps[i]==242) continue;
            ESP_LOGI(TAG,"Endpoint %u",eps[i]);
            interview_ctx_t *next=calloc(1,sizeof(*next));
            if(!next) continue;
            next->nwk=ctx->nwk; next->ep=eps[i];
            esp_zb_zdo_simple_desc_req_param_t req={0};
            req.addr_of_interest=ctx->nwk;
            req.endpoint=eps[i];
            /* SDK 1.x APIs return void. Context is released by callback. */
            esp_zb_zdo_simple_desc_req(&req,simple_cb,next);
        }
    }
    free(ctx);
}
static void start_interview(uint16_t nwk) {
    interview_ctx_t *ctx=calloc(1,sizeof(*ctx));
    if(!ctx) { ESP_LOGE(TAG,"No memory for interview"); return; }
    ctx->nwk=nwk;
    ESP_LOGI(TAG,"Starting device interview NWK=0x%04X",nwk);
    esp_zb_zdo_active_ep_req_param_t req={0};
    req.addr_of_interest=nwk;
    esp_zb_zdo_active_ep_req(&req,active_cb,ctx);
}
/* Called by the Zigbee scheduler, not by a FreeRTOS timer task. */
static void delayed_test_interview(uint8_t unused) {
    ESP_LOGI(TAG,"Manual TS0201 interview, last known NWK=0x%04X",TEST_NWK_ADDR);
    if(upsert_device(TEST_NWK_ADDR,test_ieee)) start_interview(TEST_NWK_ADDR);
    else ESP_LOGE(TAG,"Device table full");
}
static void schedule_test_interview(void) {
    if(test_interview_scheduled) return;
    test_interview_scheduled=true;
    ESP_LOGI(TAG,"Scheduling manual TS0201 interview in %u ms",(unsigned)TEST_INTERVIEW_DELAY_MS);
    esp_zb_scheduler_alarm(delayed_test_interview,0,TEST_INTERVIEW_DELAY_MS);
}
static void print_zcl(uint16_t cluster,uint16_t attr,const void *value,uint16_t size) {
    if(!value) return;
    char msg[192];
    if(cluster==0x0402 && attr==0 && size>=2) {
        int16_t raw; memcpy(&raw,value,2); if(raw==INT16_MIN) return;
        ESP_LOGI(TAG,"Temperature: %.2f C",raw/100.0);
        snprintf(msg,sizeof(msg),"{\"event\":\"temperature\",\"value\":%.2f}",raw/100.0);
    } else if(cluster==0x0405 && attr==0 && size>=2) {
        uint16_t raw; memcpy(&raw,value,2); if(raw==UINT16_MAX) return;
        ESP_LOGI(TAG,"Humidity: %.2f %% (standard ZCL scaling)",raw/100.0);
        snprintf(msg,sizeof(msg),"{\"event\":\"humidity\",\"value\":%.2f}",raw/100.0);
    } else if(cluster==0x0001 && attr==0x0021 && size>=1) {
        uint8_t raw=*(const uint8_t *)value; if(raw==0xff) return;
        ESP_LOGI(TAG,"Battery: %.1f %%",raw/2.0);
        snprintf(msg,sizeof(msg),"{\"event\":\"battery\",\"value\":%.1f}",raw/2.0);
    } else if(cluster==0x0000 && (attr==4 || attr==5) && size>=1) {
        const uint8_t *p=value;
        unsigned len=p[0];
        if(len==0xff || len+1>size || len>64) return;
        char text[65]; memcpy(text,p+1,len); text[len]=0;
        ESP_LOGI(TAG,"Basic %s: %s",attr==4?"manufacturer":"model",text);
        return;
    } else return;
    emit(msg);
}
static esp_err_t action_handler(esp_zb_core_action_callback_id_t id,const void *message) {
    if(id==ESP_ZB_CORE_REPORT_ATTR_CB_ID) {
        const esp_zb_zcl_report_attr_message_t *m=message;
        if(m && m->status==ESP_ZB_ZCL_STATUS_SUCCESS)
            print_zcl(m->cluster,m->attribute.id,m->attribute.data.value,m->attribute.data.size);
    } else if(id==ESP_ZB_CORE_CMD_READ_ATTR_RESP_CB_ID) {
        const esp_zb_zcl_cmd_read_attr_resp_message_t *m=message;
        if(m && m->info.status==ESP_ZB_ZCL_STATUS_SUCCESS) {
            for(esp_zb_zcl_read_attr_resp_variable_t *v=m->variables;v;v=v->next)
                if(v->status==ESP_ZB_ZCL_STATUS_SUCCESS)
                    print_zcl(m->info.cluster,v->attribute.id,v->attribute.data.value,v->attribute.data.size);
        }
    }
    return ESP_OK;
}
static void commission(uint8_t mode) {
    esp_err_t err=esp_zb_bdb_start_top_level_commissioning(mode);
    if(err!=ESP_OK) ESP_LOGE(TAG,"Commissioning mode %u: %s",mode,esp_err_to_name(err));
}
void esp_zb_app_signal_handler(esp_zb_app_signal_t *signal) {
    if(!signal || !signal->p_app_signal) return;
    uint32_t *raw=signal->p_app_signal;
    esp_zb_app_signal_type_t type=*raw;
    esp_err_t status=signal->esp_err_status;
    ESP_LOGI(TAG,"Signal: %s (%u), %s",esp_zb_zdo_signal_to_string(type),(unsigned)type,esp_err_to_name(status));
    switch(type) {
    case ESP_ZB_ZDO_SIGNAL_SKIP_STARTUP:
        if(status==ESP_OK) commission(ESP_ZB_BDB_MODE_INITIALIZATION);
        break;
    case ESP_ZB_BDB_SIGNAL_DEVICE_FIRST_START:
    case ESP_ZB_BDB_SIGNAL_DEVICE_REBOOT:
        if(status!=ESP_OK) break;
        if(esp_zb_bdb_is_factory_new()) commission(ESP_ZB_BDB_MODE_NETWORK_FORMATION);
        else {
            ESP_LOGI(TAG,"Restored network: channel=%u PAN=0x%04X",esp_zb_get_current_channel(),esp_zb_get_pan_id());
            schedule_test_interview();
            commission(ESP_ZB_BDB_MODE_NETWORK_STEERING); /* testing only */
        }
        break;
    case ESP_ZB_BDB_SIGNAL_FORMATION:
        if(status==ESP_OK) {
            ESP_LOGI(TAG,"Formed network: channel=%u PAN=0x%04X",esp_zb_get_current_channel(),esp_zb_get_pan_id());
            commission(ESP_ZB_BDB_MODE_NETWORK_STEERING);
        } else ESP_LOGE(TAG,"Network formation failed: %s",esp_err_to_name(status));
        break;
    case ESP_ZB_BDB_SIGNAL_STEERING:
        ESP_LOGI(TAG,"Steering status: %s",esp_err_to_name(status));
        break;
    case ESP_ZB_ZDO_SIGNAL_DEVICE_ANNCE: {
        esp_zb_zdo_signal_device_annce_params_t *a=(esp_zb_zdo_signal_device_annce_params_t *)esp_zb_app_signal_get_params(raw);
        if(!a) break;
        char ieee[32],msg[192]; ieee_text(a->ieee_addr,ieee,sizeof(ieee));
        ESP_LOGI(TAG,"Device joined/rejoined: NWK=0x%04X IEEE=%s",a->device_short_addr,ieee);
        snprintf(msg,sizeof(msg),"{\"event\":\"join\",\"nwk\":\"%04X\",\"ieee\":\"%s\"}",a->device_short_addr,ieee);
        emit(msg);
        if(upsert_device(a->device_short_addr,a->ieee_addr)) start_interview(a->device_short_addr);
        else ESP_LOGW(TAG,"Device table full");
        break;
    }
    default: break;
    }
}
static void zigbee_task(void *arg) {
    esp_zb_platform_config_t platform={.radio_config=ESP_ZB_DEFAULT_RADIO_CONFIG(),.host_config=ESP_ZB_DEFAULT_HOST_CONFIG()};
    ESP_ERROR_CHECK(esp_zb_platform_config(&platform));
    esp_zb_cfg_t cfg=ESP_ZB_ZC_CONFIG();
    esp_zb_init(&cfg);
    esp_zb_set_primary_network_channel_set(ZB_CHANNEL_MASK);
    esp_zb_on_off_light_cfg_t endpoint_cfg=ESP_ZB_DEFAULT_ON_OFF_LIGHT_CONFIG();
    esp_zb_ep_list_t *eps=esp_zb_on_off_light_ep_create(COORD_EP,&endpoint_cfg);
    esp_zb_device_register(eps);
    esp_zb_core_action_handler_register(action_handler);
    ESP_ERROR_CHECK(esp_zb_start(false));
    esp_zb_stack_main_loop();
}
void app_main(void) {
    esp_err_t err=nvs_flash_init();
    if(err==ESP_ERR_NVS_NO_FREE_PAGES || err==ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase()); err=nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    uart_config_t cfg={.baud_rate=115200,.data_bits=UART_DATA_8_BITS,.parity=UART_PARITY_DISABLE,
        .stop_bits=UART_STOP_BITS_1,.flow_ctrl=UART_HW_FLOWCTRL_DISABLE,.source_clk=UART_SCLK_DEFAULT};
    ESP_ERROR_CHECK(uart_driver_install(UART_PORT,2048,2048,0,NULL,0));
    ESP_ERROR_CHECK(uart_param_config(UART_PORT,&cfg));
    ESP_ERROR_CHECK(uart_set_pin(UART_PORT,UART_TX_GPIO,UART_RX_GPIO,UART_PIN_NO_CHANGE,UART_PIN_NO_CHANGE));
    ESP_LOGI(TAG,"Zigbee coordinator v3.1 starting");
    emit("{\"event\":\"boot\",\"version\":\"3.1\"}");
    if(xTaskCreate(zigbee_task,"zigbee",8192,NULL,5,NULL)!=pdPASS)
        ESP_LOGE(TAG,"Could not create Zigbee task");
}
