/* ESP32-H2 Zigbee-to-UART gateway v4.6 (ESP-IDF 5.5, ESP-Zigbee-SDK 1.x).
 * Build-tested: NO. Verify GitHub Actions before flashing.
 * Coordinator, joining, interview, paced reads, bind + configure reporting,
 * TS0201 _TZ3000_yupc0pb7 humidity quirk, IEEE-tagged JSON.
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
#include "nvs.h"
#include "driver/uart.h"
#include "esp_zigbee_core.h"
#include "platform/esp_zigbee_platform.h"
#include "zdo/esp_zigbee_zdo_command.h"
#include "ha/esp_zigbee_ha_standard.h"

#define COORD_EP 1
#define MAX_CHILDREN 20
#define UART_PORT UART_NUM_1
#define UART_TX_GPIO 5 /* Confirm pinout before wiring LILYGO */
#define UART_RX_GPIO 4
#define CHANNEL_MASK (1UL << 15)
#define MAX_DEVICES 12
#define TEST_NWK 0xCA6C /* Last observed; will be replaced on device announce */
#define READ_STEP_MS 2500
#define BIND_GAP_MS 1000
#define START_DELAY_MS 5000
#define ESP_ZB_ZC_CONFIG() { .esp_zb_role=ESP_ZB_DEVICE_TYPE_COORDINATOR, .install_code_policy=false, .nwk_cfg.zczr_cfg={.max_children=MAX_CHILDREN} }
#define ESP_ZB_DEFAULT_RADIO_CONFIG() { .radio_mode=ZB_RADIO_MODE_NATIVE }
#define ESP_ZB_DEFAULT_HOST_CONFIG() { .host_connection_mode=ZB_HOST_CONNECTION_MODE_NONE }

static const char *TAG="H2_ZB_V46";
static const uint8_t test_ieee[8]={0xE6,0xB2,0x07,0x0B,0xA8,0x38,0xC1,0xA4};
typedef struct {
    bool used;
    uint16_t nwk;
    esp_zb_ieee_addr_t ieee;
    uint8_t ep;
    bool temp, hum, batt;
    bool manufacturer_known, model_known, quirk_humidity_x10;
    char manufacturer[40], model[32];
    uint8_t read_step;
    uint8_t bind_step;
    bool reading;
    bool binding;
    bool bound[3];
    bool reporting[3];
    bool config_only;
    uint8_t bind_retries[3];
    bool humidity_pending;
    uint16_t humidity_raw;
} device_t;
static device_t devices[MAX_DEVICES];

static void uart_line(const char *s) { uart_write_bytes(UART_PORT,s,strlen(s)); uart_write_bytes(UART_PORT,"\n",1); }
static void ieee_string(const uint8_t *a,char *s,size_t n) {
    snprintf(s,n,"%02X:%02X:%02X:%02X:%02X:%02X:%02X:%02X",a[7],a[6],a[5],a[4],a[3],a[2],a[1],a[0]);
}
static device_t *by_nwk(uint16_t nwk) {
    for(int i=0;i<MAX_DEVICES;i++) if(devices[i].used && devices[i].nwk==nwk) return &devices[i];
    return NULL;
}
static device_t *by_ieee(const uint8_t *ieee) {
    for(int i=0;i<MAX_DEVICES;i++) if(devices[i].used && !memcmp(devices[i].ieee,ieee,8)) return &devices[i];
    return NULL;
}
/* NVS keys use the IEEE address, never the changeable NWK address.
 * A successful bind is not proof that Configure Reporting succeeded.
 * Saved flags are an optimization; device state can be lost on factory reset. */
static void nvs_key(const uint8_t *ieee,char key[16]) {
    /* NVS keys allow at most 15 characters. Use 64-bit FNV-1a digest. */
    uint64_t hash=UINT64_C(14695981039346656037);
    for(int i=0;i<8;i++) { hash ^= ieee[i]; hash *= UINT64_C(1099511628211); }
    snprintf(key,16,"%015llx",(unsigned long long)(hash & UINT64_C(0x0FFFFFFFFFFFFFFF)));
}
static void load_binding_state(device_t *d) {
    nvs_handle_t h;
    char key[16]; nvs_key(d->ieee,key);
    if(nvs_open("zb_bind",NVS_READONLY,&h)!=ESP_OK) return;
    uint8_t flags=0;
    if(nvs_get_u8(h,key,&flags)==ESP_OK) {
        for(int i=0;i<3;i++) {
            d->bound[i]=(flags & (1u<<i))!=0;
            d->reporting[i]=(flags & (1u<<(i+3)))!=0;
        }
        ESP_LOGI(TAG,"Restored NVS bind flags IEEE key=%s flags=0x%02X",key,flags);
    }
    char ep_key[16]; snprintf(ep_key,sizeof(ep_key),"%.14se",key);
    uint8_t saved_ep=0;
    if(nvs_get_u8(h,ep_key,&saved_ep)==ESP_OK && saved_ep>0 && saved_ep<241) {
        d->ep=saved_ep;
        /* Known TS0201 endpoint 1 supports temperature, humidity, battery. */
        if(!memcmp(d->ieee,test_ieee,8) && saved_ep==1) {
            d->temp=true; d->hum=true; d->batt=true;
            strcpy(d->manufacturer,"_TZ3000_yupc0pb7");
            strcpy(d->model,"TS0201");
            d->manufacturer_known=d->model_known=d->quirk_humidity_x10=true;
        }
        ESP_LOGI(TAG,"Restored sensor endpoint=%u",d->ep);
    }
    nvs_close(h);
}
static void save_binding_state(device_t *d) {
    nvs_handle_t h;
    char key[16]; nvs_key(d->ieee,key);
    uint8_t flags=0;
    for(int i=0;i<3;i++) {
        if(d->bound[i]) flags|=(1u<<i);
        if(d->reporting[i]) flags|=(1u<<(i+3));
    }
    esp_err_t err=nvs_open("zb_bind",NVS_READWRITE,&h);
    if(err!=ESP_OK) { ESP_LOGE(TAG,"NVS open: %s",esp_err_to_name(err)); return; }
    err=nvs_set_u8(h,key,flags);
    if(err==ESP_OK && d->ep) {
        char ep_key[16]; snprintf(ep_key,sizeof(ep_key),"%.14se",key);
        err=nvs_set_u8(h,ep_key,d->ep);
    }
    if(err==ESP_OK) err=nvs_commit(h);
    if(err!=ESP_OK) ESP_LOGE(TAG,"NVS binding save failed: %s",esp_err_to_name(err));
    else ESP_LOGI(TAG,"Saved bind flags key=%s flags=0x%02X",key,flags);
    nvs_close(h);
}
static void registry_save(void);
static device_t *remember(uint16_t nwk,const uint8_t *ieee) {
    device_t *d=by_ieee(ieee);
    if(!d) for(int i=0;i<MAX_DEVICES;i++) if(!devices[i].used) {
        d=&devices[i]; memset(d,0,sizeof(*d)); d->used=true; break;
    }
    if(d) {
        bool fresh = !memcmp(d->ieee,"\0\0\0\0\0\0\0\0",8);
        d->nwk=nwk; memcpy(d->ieee,ieee,8);
        if(fresh) load_binding_state(d);
    }
    return d;
}
/* Persistent registry format is versioned, independent of NWK bindings.
 * Never erase Zigbee storage on upgrade. NVS namespace: zb_devreg. */
#define REG_MAGIC 0x5A423436UL
#define REG_VERSION 1
#define REG_KEY "registry"
typedef struct {
    uint8_t ieee[8];
    uint16_t nwk;
    uint8_t ep;
    uint8_t clusters; /* bit0 temp, bit1 humidity, bit2 battery */
    char manufacturer[40];
    char model[32];
} reg_entry_t;
typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t count;
    reg_entry_t entry[MAX_DEVICES];
} reg_blob_t;
static void registry_save(void) {
    reg_blob_t blob={.magic=REG_MAGIC,.version=REG_VERSION};
    for(int i=0;i<MAX_DEVICES;i++) {
        device_t *d=&devices[i];
        if(!d->used) continue;
        reg_entry_t *e=&blob.entry[blob.count++];
        memcpy(e->ieee,d->ieee,8); e->nwk=d->nwk; e->ep=d->ep;
        e->clusters=(d->temp?1:0)|(d->hum?2:0)|(d->batt?4:0);
        memcpy(e->manufacturer,d->manufacturer,sizeof(e->manufacturer));
        memcpy(e->model,d->model,sizeof(e->model));
    }
    nvs_handle_t h;
    esp_err_t err=nvs_open("zb_devreg",NVS_READWRITE,&h);
    if(err!=ESP_OK) { ESP_LOGE(TAG,"Registry NVS open failed: %s",esp_err_to_name(err)); return; }
    err=nvs_set_blob(h,REG_KEY,&blob,sizeof(blob));
    if(err==ESP_OK) err=nvs_commit(h);
    nvs_close(h);
    if(err!=ESP_OK) ESP_LOGE(TAG,"Registry save failed: %s",esp_err_to_name(err));
    else ESP_LOGI(TAG,"Saved device registry: %u devices",(unsigned)blob.count);
}
static void registry_load(void) {
    nvs_handle_t h;
    if(nvs_open("zb_devreg",NVS_READONLY,&h)!=ESP_OK) return;
    reg_blob_t blob={0}; size_t size=sizeof(blob);
    esp_err_t err=nvs_get_blob(h,REG_KEY,&blob,&size);
    nvs_close(h);
    if(err!=ESP_OK || size!=sizeof(blob) || blob.magic!=REG_MAGIC ||
       blob.version!=REG_VERSION || blob.count>MAX_DEVICES) {
        ESP_LOGW(TAG,"No compatible saved registry"); return;
    }
    for(unsigned i=0;i<blob.count;i++) {
        reg_entry_t *e=&blob.entry[i];
        device_t *d=remember(e->nwk,e->ieee);
        if(!d) break;
        d->ep=e->ep;
        d->temp=(e->clusters&1)!=0; d->hum=(e->clusters&2)!=0;
        d->batt=(e->clusters&4)!=0;
        memcpy(d->manufacturer,e->manufacturer,sizeof(d->manufacturer));
        memcpy(d->model,e->model,sizeof(d->model));
        d->manufacturer[sizeof(d->manufacturer)-1]=0;
        d->model[sizeof(d->model)-1]=0;
        d->manufacturer_known=d->manufacturer[0]!=0;
        d->model_known=d->model[0]!=0;
        d->quirk_humidity_x10=d->manufacturer_known && d->model_known &&
            !strcmp(d->manufacturer,"_TZ3000_yupc0pb7") && !strcmp(d->model,"TS0201");
        ESP_LOGI(TAG,"Restored device NWK=0x%04X EP=%u",d->nwk,d->ep);
    }
    ESP_LOGI(TAG,"Loaded device registry: %u devices",(unsigned)blob.count);
}
static void registry_migrate_known_sensor(void) {
    if(by_ieee(test_ieee)) return;
    device_t *d=remember(TEST_NWK,test_ieee);
    if(!d) return;
    /* One-time migration of previously confirmed test sensor only.
     * Its NWK address is last known; announce will refresh it. */
    d->ep=1; d->temp=true; d->hum=true; d->batt=true;
    strcpy(d->manufacturer,"_TZ3000_yupc0pb7");
    strcpy(d->model,"TS0201");
    d->manufacturer_known=d->model_known=d->quirk_humidity_x10=true;
    ESP_LOGI(TAG,"Migrated known TS0201 IEEE to persistent registry");
    registry_save();
}
static void publish_number(device_t *d,const char *metric,double value) {
    char id[32],line[200];
    ieee_string(d->ieee,id,sizeof(id));
    snprintf(line,sizeof(line),"{\"event\":\"measurement\",\"ieee\":\"%s\",\"nwk\":\"%04X\",\"metric\":\"%s\",\"value\":%.2f}",id,d->nwk,metric,value);
    uart_line(line);
}
static void publish_identity(device_t *d) {
    char id[32],line[230];
    ieee_string(d->ieee,id,sizeof(id));
    snprintf(line,sizeof(line),"{\"event\":\"identity\",\"ieee\":\"%s\",\"manufacturer\":\"%s\",\"model\":\"%s\"}",id,d->manufacturer,d->model);
    uart_line(line);
}

/* Sequential reads are paced by Zigbee scheduler. We intentionally do not
 * depend on receiving a response before advancing: sleepy sensors can delay
 * or drop responses. Do not call Zigbee APIs from a FreeRTOS timer task. */
static void read_tick(uint8_t index);
static void start_binding(device_t *d);
static void start_reads(device_t *d) {
    if(!d || !d->ep || d->reading) return;
    d->reading=true; d->read_step=0;
    esp_zb_scheduler_alarm(read_tick,(uint8_t)(d-devices),READ_STEP_MS);
}
static void read_tick(uint8_t index) {
    if(index>=MAX_DEVICES) return;
    device_t *d=&devices[index];
    if(!d->used || !d->ep || !d->reading) return;
    const uint16_t clusters[]={0x0000,0x0000,0x0402,0x0405,0x0001};
    const uint16_t attrs[]={0x0004,0x0005,0x0000,0x0000,0x0021};
    while(d->read_step<5) {
        uint8_t step=d->read_step++;
        if(step==2 && !d->temp) continue;
        if(step==3 && !d->hum) continue;
        if(step==4 && !d->batt) continue;
        uint16_t attr=attrs[step];
        esp_zb_zcl_read_attr_cmd_t req={0};
        req.address_mode=ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
        req.zcl_basic_cmd.src_endpoint=COORD_EP;
        req.zcl_basic_cmd.dst_endpoint=d->ep;
        req.zcl_basic_cmd.dst_addr_u.addr_short=d->nwk;
        req.clusterID=clusters[step]; req.attr_number=1; req.attr_field=&attr;
        esp_err_t err=esp_zb_zcl_read_attr_cmd_req(&req);
        ESP_LOGI(TAG,"Read NWK=0x%04X cluster=0x%04X attr=0x%04X: %s",d->nwk,clusters[step],attr,esp_err_to_name(err));
        esp_zb_scheduler_alarm(read_tick,index,READ_STEP_MS);
        return;
    }
    d->reading=false;
    ESP_LOGI(TAG,"Read sequence completed for NWK=0x%04X; binding follows",d->nwk);
    start_binding(d);
}

/* Binding: sensor server cluster -> coordinator IEEE, endpoint 1.
 * One bind request at a time. Reporting setup follows each successful bind. */
static uint8_t state_index(uint8_t step) { return step==0?1:step==1?0:2; }
static uint16_t bind_cluster(device_t *d,uint8_t step) {
    if(step==0 && d->hum) return 0x0405;
    if(step==1 && d->temp) return 0x0402;
    if(step==2 && d->batt) return 0x0001;
    return 0;
}
static void bind_next(uint8_t index);
static void config_reporting(device_t *d, uint16_t cluster) {
    if (!d || !d->ep) return;
    if (cluster != 0x0402 && cluster != 0x0405 && cluster != 0x0001) return;

    /* Keep reportable-change storage valid for the duration of the call. */
    static int16_t temperature_change = 50; /* 0.50 C */
    static uint16_t humidity_change = 50;   /* ZCL raw units */
    static uint8_t battery_change = 2;      /* 1 percent */

    esp_zb_zcl_config_report_record_t record = {0};
    record.direction = ESP_ZB_ZCL_REPORT_DIRECTION_SEND;
    record.attributeID = (cluster == 0x0001) ? 0x0021 : 0x0000;
    record.min_interval = 30;
    record.max_interval = 600;

    if (cluster == 0x0402) {
        record.attrType = ESP_ZB_ZCL_ATTR_TYPE_S16;
        record.reportable_change = &temperature_change;
    } else if (cluster == 0x0405) {
        record.attrType = ESP_ZB_ZCL_ATTR_TYPE_U16;
        record.reportable_change = &humidity_change;
    } else {
        record.attrType = ESP_ZB_ZCL_ATTR_TYPE_U8;
        record.reportable_change = &battery_change;
    }

    esp_zb_zcl_config_report_cmd_t cmd = {0};
    cmd.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
    cmd.zcl_basic_cmd.src_endpoint = COORD_EP;
    cmd.zcl_basic_cmd.dst_endpoint = d->ep;
    cmd.zcl_basic_cmd.dst_addr_u.addr_short = d->nwk;
    cmd.clusterID = cluster;
    cmd.direction = ESP_ZB_ZCL_CMD_DIRECTION_TO_SRV;
    cmd.record_number = 1;
    cmd.record_field = &record;

    uint8_t sequence = esp_zb_zcl_config_report_cmd_req(&cmd);
    ESP_LOGI(TAG, "Configure reporting NWK=0x%04X EP=%u cluster=0x%04X sequence=%u",
             d->nwk, d->ep, cluster, (unsigned)sequence);
}
static void config_tick(uint8_t index);
static void bind_cb(esp_zb_zdp_status_t status,void *ctx) {
    device_t *d=ctx;
    if(!d || !d->used) return;
    uint16_t cluster=bind_cluster(d,d->bind_step);
    ESP_LOGI(TAG,"Bind response NWK=0x%04X cluster=0x%04X status=%u",d->nwk,cluster,(unsigned)status);
    if(status==ESP_ZB_ZDP_STATUS_SUCCESS && cluster) {
        d->bound[state_index(d->bind_step)]=true;
        save_binding_state(d);
        /* Configure reporting after bind response, not simultaneously with next bind. */
        esp_zb_scheduler_alarm(config_tick,(uint8_t)(d-devices),BIND_GAP_MS);
    } else {
        /* A sleepy device can miss binding requests. Retry humidity at most
         * twice, with a longer gap; do not disturb a successful temperature bind. */
        if(d->bind_step==0 && d->bind_retries[1]<2) {
            d->bind_retries[1]++;
            ESP_LOGW(TAG,"Humidity bind failed; retry %u/2 in 60s",d->bind_retries[1]);
            esp_zb_scheduler_alarm(bind_next,(uint8_t)(d-devices),60000);
        } else {
            ESP_LOGW(TAG,"Bind failed cluster=0x%04X; will retry on next device announce",cluster);
            d->bind_step++;
            esp_zb_scheduler_alarm(bind_next,(uint8_t)(d-devices),BIND_GAP_MS);
        }
    }
}
static void config_tick(uint8_t index) {
    if(index>=MAX_DEVICES) return;
    device_t *d=&devices[index];
    if(!d->used || !d->binding) return;
    uint16_t cluster=bind_cluster(d,d->bind_step);
    if(cluster) config_reporting(d,cluster);
    d->bind_step++;
    esp_zb_scheduler_alarm(bind_next,index,BIND_GAP_MS);
}
static void bind_next(uint8_t index) {
    if(index>=MAX_DEVICES) return;
    device_t *d=&devices[index];
    if(!d->used || !d->ep || !d->binding) return;
    while(d->bind_step<3 && (!bind_cluster(d,d->bind_step) || (d->bound[state_index(d->bind_step)] && d->reporting[state_index(d->bind_step)]))) d->bind_step++;
    if(d->bind_step>=3) { d->binding=false; ESP_LOGI(TAG,"Binding sequence finished NWK=0x%04X",d->nwk); return; }
    if(d->bound[state_index(d->bind_step)] && !d->reporting[state_index(d->bind_step)]) {
        ESP_LOGI(TAG,"Binding already saved; configuring missing reporting cluster=0x%04X",bind_cluster(d,d->bind_step));
        config_reporting(d,bind_cluster(d,d->bind_step));
        d->bind_step++;
        esp_zb_scheduler_alarm(bind_next,index,BIND_GAP_MS);
        return;
    }
    uint16_t cluster=bind_cluster(d,d->bind_step);
    esp_zb_zdo_bind_req_param_t req={0};
    memcpy(req.src_address,d->ieee,8);
    req.src_endp=d->ep;
    req.cluster_id=cluster;
    req.dst_addr_mode=ESP_ZB_ZDO_BIND_DST_ADDR_MODE_64_BIT_EXTENDED;
    esp_zb_get_long_address(req.dst_address_u.addr_long);
    req.dst_endp=COORD_EP;
    req.req_dst_addr=d->nwk;
    ESP_LOGI(TAG,"Binding NWK=0x%04X EP=%u cluster=0x%04X",d->nwk,d->ep,cluster);
    esp_zb_zdo_device_bind_req(&req,bind_cb,d);
}
static void start_binding(device_t *d) {
    if(!d || !d->ep || d->binding) return;
    d->binding=true; d->bind_step=0;
    d->bind_retries[1]=0;
    esp_zb_scheduler_alarm(bind_next,(uint8_t)(d-devices),100);
}

typedef struct { uint16_t nwk; uint8_t ep; } interview_t;
static void simple_cb(esp_zb_zdp_status_t status,esp_zb_af_simple_desc_1_1_t *desc,void *user_ctx) {
    interview_t *ctx=user_ctx;
    if(!ctx) return;
    device_t *d=by_nwk(ctx->nwk);
    if(status==ESP_ZB_ZDP_STATUS_SUCCESS && desc && d) {
        ESP_LOGI(TAG,"Descriptor NWK=0x%04X EP=%u profile=0x%04X device=0x%04X",d->nwk,desc->endpoint,desc->app_profile_id,desc->app_device_id);
        bool temp=false,hum=false,batt=false;
        for(unsigned i=0;i<desc->app_input_cluster_count;i++) {
            uint16_t c=desc->app_cluster_list[i];
            ESP_LOGI(TAG,"  server cluster 0x%04X",c);
            if(c==0x0402) temp=true;
            if(c==0x0405) hum=true;
            if(c==0x0001) batt=true;
        }
        if(temp || hum) {
            d->ep=desc->endpoint; d->temp=temp; d->hum=hum; d->batt=batt;
            save_binding_state(d);
            registry_save();
            if(!d->manufacturer_known || !d->model_known) {
                start_reads(d); /* Identify before publishing humidity */
            } else {
                /* On rejoin, retry only bindings not already successful. */
                start_binding(d);
            }
        }
    } else ESP_LOGW(TAG,"Descriptor failed NWK=0x%04X EP=%u status=%u",ctx->nwk,ctx->ep,(unsigned)status);
    free(ctx);
}
static void active_cb(esp_zb_zdp_status_t status,uint8_t count,uint8_t *eps,void *user_ctx) {
    interview_t *ctx=user_ctx;
    if(!ctx) return;
    ESP_LOGI(TAG,"Active endpoints NWK=0x%04X status=%u count=%u",ctx->nwk,(unsigned)status,count);
    if(status==ESP_ZB_ZDP_STATUS_SUCCESS && eps) {
        for(unsigned i=0;i<count && i<16;i++) {
            if(eps[i]==242) continue;
            interview_t *next=calloc(1,sizeof(*next));
            if(!next) continue;
            next->nwk=ctx->nwk; next->ep=eps[i];
            esp_zb_zdo_simple_desc_req_param_t req={0};
            req.addr_of_interest=ctx->nwk; req.endpoint=eps[i];
            esp_zb_zdo_simple_desc_req(&req,simple_cb,next);
        }
    }
    free(ctx);
}
static void interview(uint16_t nwk) {
    interview_t *ctx=calloc(1,sizeof(*ctx));
    if(!ctx) return;
    ctx->nwk=nwk;
    ESP_LOGI(TAG,"Starting interview NWK=0x%04X",nwk);
    esp_zb_zdo_active_ep_req_param_t req={0}; req.addr_of_interest=nwk;
    esp_zb_zdo_active_ep_req(&req,active_cb,ctx);
}
static void test_interview(uint8_t unused) {
    device_t *d=remember(TEST_NWK,test_ieee);
    if(d) interview(d->nwk);
}
static void handle_value(device_t *d,uint16_t cluster,uint16_t attr,const void *value,uint16_t size) {
    if(!d || !value) return;
    if(cluster==0x0000 && (attr==4 || attr==5) && size>=1) {
        const uint8_t *s=value; unsigned n=s[0];
        if(n==0xff || n+1>size) return;
        char *dst=(attr==4)?d->manufacturer:d->model;
        size_t capacity=(attr==4)?sizeof(d->manufacturer):sizeof(d->model);
        if(n>=capacity) n=capacity-1;
        memcpy(dst,s+1,n); dst[n]=0;
        if(attr==4) d->manufacturer_known=true; else d->model_known=true;
        d->quirk_humidity_x10=d->manufacturer_known && d->model_known &&
            !strcmp(d->manufacturer,"_TZ3000_yupc0pb7") && !strcmp(d->model,"TS0201");
        ESP_LOGI(TAG,"Device 0x%04X %s=%s quirk_humidity_x10=%u",d->nwk,attr==4?"manufacturer":"model",dst,d->quirk_humidity_x10);
        if(d->manufacturer_known && d->model_known) {
            publish_identity(d);
            registry_save();
            if(d->humidity_pending) {
                d->humidity_pending=false;
                double humidity=d->humidity_raw/100.0;
                if(d->quirk_humidity_x10) humidity*=10.0;
                ESP_LOGI(TAG,"Deferred humidity NWK=0x%04X %.2f %%",d->nwk,humidity);
                publish_number(d,"humidity_pct",humidity);
            }
        }
    } else if(cluster==0x0402 && attr==0 && size>=2) {
        int16_t raw; memcpy(&raw,value,2); if(raw==INT16_MIN) return;
        ESP_LOGI(TAG,"Temperature NWK=0x%04X %.2f C",d->nwk,raw/100.0);
        publish_number(d,"temperature_c",raw/100.0);
    } else if(cluster==0x0405 && attr==0 && size>=2) {
        uint16_t raw; memcpy(&raw,value,2); if(raw==UINT16_MAX) return;
        if(!d->manufacturer_known || !d->model_known) {
            d->humidity_pending=true; d->humidity_raw=raw;
            ESP_LOGI(TAG,"Humidity raw=%u buffered until manufacturer/model known",raw);
            return;
        }
        double humidity=raw/100.0;
        if(d->quirk_humidity_x10) humidity*=10.0;
        ESP_LOGI(TAG,"Humidity NWK=0x%04X %.2f %% (raw=%u quirk=%u)",d->nwk,humidity,raw,d->quirk_humidity_x10);
        publish_number(d,"humidity_pct",humidity);
    } else if(cluster==0x0001 && attr==0x0021 && size>=1) {
        uint8_t raw=*(const uint8_t *)value; if(raw==0xff) return;
        publish_number(d,"battery_pct",raw/2.0);
    }
}
static esp_err_t action_handler(esp_zb_core_action_callback_id_t id,const void *message) {
    if(id==ESP_ZB_CORE_REPORT_ATTR_CB_ID) {
        const esp_zb_zcl_report_attr_message_t *m=message;
        if(m && m->status==ESP_ZB_ZCL_STATUS_SUCCESS) {
            /* SDK message source address is needed for multi-device routing. */
            uint16_t nwk=m->src_address.u.short_addr;
            device_t *d=by_nwk(nwk);
            if(d) handle_value(d,m->cluster,m->attribute.id,m->attribute.data.value,m->attribute.data.size);
            else ESP_LOGW(TAG,"Report from unknown NWK=0x%04X cluster=0x%04X",nwk,m->cluster);
        }
    } else if(id==ESP_ZB_CORE_CMD_READ_ATTR_RESP_CB_ID) {
        const esp_zb_zcl_cmd_read_attr_resp_message_t *m=message;
        if(m) ESP_LOGI(TAG,"Read response cluster=0x%04X status=%u",m->info.cluster,(unsigned)m->info.status);
        if(m && m->info.status==ESP_ZB_ZCL_STATUS_SUCCESS) {
            device_t *d=by_nwk(m->info.src_address.u.short_addr);
            if(d) for(esp_zb_zcl_read_attr_resp_variable_t *v=m->variables;v;v=v->next)
                if(v->status==ESP_ZB_ZCL_STATUS_SUCCESS)
                    handle_value(d,m->info.cluster,v->attribute.id,v->attribute.data.value,v->attribute.data.size);
        }
    } else if(id==ESP_ZB_CORE_CMD_REPORT_CONFIG_RESP_CB_ID) {
        const esp_zb_zcl_cmd_config_report_resp_message_t *m=message;
        if(m) {
            ESP_LOGI(TAG,"Configure report response cluster=0x%04X status=%u",m->info.cluster,(unsigned)m->info.status);
            device_t *d=by_nwk(m->info.src_address.u.short_addr);
            if(d && m->info.status==ESP_ZB_ZCL_STATUS_SUCCESS) {
                int i=(m->info.cluster==0x0402)?0:(m->info.cluster==0x0405)?1:(m->info.cluster==0x0001)?2:-1;
                if(i>=0) { d->reporting[i]=true; save_binding_state(d); }
            }
        }
    }
    return ESP_OK;
}
static void commission(uint8_t mode) {
    esp_err_t e=esp_zb_bdb_start_top_level_commissioning(mode);
    if(e!=ESP_OK) ESP_LOGE(TAG,"Commissioning mode=%u error=%s",mode,esp_err_to_name(e));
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
            /* No immediate ZDO interview of sleeping sensor on coordinator boot.
             * Wait for announce; a stored endpoint is loaded from NVS. */
            ESP_LOGI(TAG,"Waiting for device activity; no forced sleepy-device interview");
            commission(ESP_ZB_BDB_MODE_NETWORK_STEERING); /* test only */
        }
        break;
    case ESP_ZB_BDB_SIGNAL_FORMATION:
        if(status==ESP_OK) {
            ESP_LOGI(TAG,"Formed network: channel=%u PAN=0x%04X",esp_zb_get_current_channel(),esp_zb_get_pan_id());
            commission(ESP_ZB_BDB_MODE_NETWORK_STEERING);
        }
        break;
    case ESP_ZB_ZDO_SIGNAL_DEVICE_ANNCE: {
        esp_zb_zdo_signal_device_annce_params_t *a=(esp_zb_zdo_signal_device_annce_params_t *)esp_zb_app_signal_get_params(raw);
        if(!a) break;
        char id[32],line[160]; ieee_string(a->ieee_addr,id,sizeof(id));
        ESP_LOGI(TAG,"Device joined/rejoined NWK=0x%04X IEEE=%s",a->device_short_addr,id);
        snprintf(line,sizeof(line),"{\"event\":\"join\",\"ieee\":\"%s\",\"nwk\":\"%04X\"}",id,a->device_short_addr);
        uart_line(line);
        device_t *d=remember(a->device_short_addr,a->ieee_addr);
        if(d) registry_save();
        if(d) {
            if(d->ep && (d->temp || d->hum || d->batt)) {
                ESP_LOGI(TAG,"Known device awake; retry missing binds (temperature preserved)");
                start_binding(d);
            } else interview(a->device_short_addr);
        }
        break;
    }
    default: break;
    }
}
static void zigbee_task(void *arg) {
    esp_zb_platform_config_t platform={.radio_config=ESP_ZB_DEFAULT_RADIO_CONFIG(),.host_config=ESP_ZB_DEFAULT_HOST_CONFIG()};
    ESP_ERROR_CHECK(esp_zb_platform_config(&platform));
    esp_zb_cfg_t cfg=ESP_ZB_ZC_CONFIG(); esp_zb_init(&cfg);
    esp_zb_set_primary_network_channel_set(CHANNEL_MASK);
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
    registry_load();
    registry_migrate_known_sensor();
    uart_config_t uart={.baud_rate=115200,.data_bits=UART_DATA_8_BITS,.parity=UART_PARITY_DISABLE,
        .stop_bits=UART_STOP_BITS_1,.flow_ctrl=UART_HW_FLOWCTRL_DISABLE,.source_clk=UART_SCLK_DEFAULT};
    ESP_ERROR_CHECK(uart_driver_install(UART_PORT,2048,2048,0,NULL,0));
    ESP_ERROR_CHECK(uart_param_config(UART_PORT,&uart));
    ESP_ERROR_CHECK(uart_set_pin(UART_PORT,UART_TX_GPIO,UART_RX_GPIO,UART_PIN_NO_CHANGE,UART_PIN_NO_CHANGE));
    ESP_LOGI(TAG,"Zigbee coordinator v4.6 starting");
    uart_line("{\"event\":\"boot\",\"version\":46}");
    if(xTaskCreate(zigbee_task,"zigbee",8192,NULL,5,NULL)!=pdPASS) ESP_LOGE(TAG,"Zigbee task creation failed");
}
