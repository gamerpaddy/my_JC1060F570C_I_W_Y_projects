/*
 * Zigbee coordinator for smart sockets (on/off + electrical measurement).
 *
 * - forms its own network on the native 802.15.4 radio (network state lives in the zb_storage partition)
 * - pairing mode: opens the network (permit join) for PAIR_SECONDS; every plug that joins meanwhile is
 *   interviewed (active endpoints -> simple descriptor with On/Off) and saved, any number of them
 * - paired plugs are persisted in NVS and polled every POLL_MS (On/Off + 0x0B04 electrical measurement)
 * - "mA" current field of the plug is VA on this device, ActivePower is W
 */
#include <string.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "esp_zigbee_core.h"
#include "zb.h"
#include "esp_ieee802154.h"

static const char *TAG = "zb";

#define PAIR_SECONDS   120
#define POLL_MS        2000
#define OFFLINE_MS     9000
#define LOCAL_EP       1
#define CL_ONOFF       0x0006
#define CL_ELEC        0x0B04
#define ATTR_ONOFF     0x0000
#define ATTR_RMS_V     0x0505
#define ATTR_RMS_I     0x0508      /* reported in "mA" by the plug, but the value is VA */
#define ATTR_ACT_P     0x050B      /* W */

static zb_dev_t s_d[ZB_MAX_DEV];
static int64_t  s_last_seen_ms[ZB_MAX_DEV];
static uint8_t  s_retries[ZB_MAX_DEV];
static uint8_t  s_eps[ZB_MAX_DEV][8];
static uint8_t  s_ep_n[ZB_MAX_DEV], s_ep_i[ZB_MAX_DEV];
static SemaphoreHandle_t s_mx;
static volatile zb_net_t s_net = ZB_NET_STARTING;
static volatile int s_channel;
static volatile uint16_t s_pan;
static volatile int64_t s_pair_until_ms;     /* 0 = closed */
static QueueHandle_t s_q;

typedef enum { Q_PAIR, Q_ONOFF, Q_REMOVE, Q_RESET } qcmd_t;
typedef struct { qcmd_t c; int a; int b; } qmsg_t;

static int64_t now_ms(void) { return esp_timer_get_time() / 1000; }

/* ------------------------------------------------------------------ persistence */
typedef struct { uint8_t ieee[8]; uint16_t short_addr; uint8_t ep; uint8_t used; char name[20]; } pdev_t;

static void dev_save(void)
{
    pdev_t p[ZB_MAX_DEV];
    memset(p, 0, sizeof p);
    for (int i = 0; i < ZB_MAX_DEV; i++) {
        if (s_d[i].state != ZB_DEV_READY) continue;
        memcpy(p[i].ieee, s_d[i].ieee, 8);
        p[i].short_addr = s_d[i].short_addr; p[i].ep = s_d[i].ep; p[i].used = 1;
        strlcpy(p[i].name, s_d[i].name, sizeof p[i].name);
    }
    nvs_handle_t h;
    if (nvs_open("zigsocket", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_blob(h, "devs", p, sizeof p);
    nvs_commit(h);
    nvs_close(h);
}

static void dev_load(void)
{
    pdev_t p[ZB_MAX_DEV];
    size_t n = sizeof p;
    nvs_handle_t h;
    if (nvs_open("zigsocket", NVS_READONLY, &h) != ESP_OK) return;
    if (nvs_get_blob(h, "devs", p, &n) == ESP_OK && n == sizeof p) {
        for (int i = 0; i < ZB_MAX_DEV; i++) {
            if (!p[i].used) continue;
            memcpy(s_d[i].ieee, p[i].ieee, 8);
            s_d[i].short_addr = p[i].short_addr; s_d[i].ep = p[i].ep;
            strlcpy(s_d[i].name, p[i].name, sizeof s_d[i].name);
            s_d[i].state = ZB_DEV_READY;
        }
    }
    nvs_close(h);
}

/* ------------------------------------------------------------------ helpers */
static int find_ieee(const uint8_t *ieee)
{
    for (int i = 0; i < ZB_MAX_DEV; i++)
        if (s_d[i].state != ZB_DEV_FREE && !memcmp(s_d[i].ieee, ieee, 8)) return i;
    return -1;
}
static int find_short(uint16_t sa)
{
    for (int i = 0; i < ZB_MAX_DEV; i++)
        if (s_d[i].state != ZB_DEV_FREE && s_d[i].short_addr == sa) return i;
    return -1;
}
static int free_slot(void)
{
    for (int i = 0; i < ZB_MAX_DEV; i++) if (s_d[i].state == ZB_DEV_FREE) return i;
    return -1;
}

static void read_attrs(uint16_t sa, uint8_t ep, uint16_t cluster, uint16_t *attrs, uint8_t n)
{
    esp_zb_zcl_read_attr_cmd_t r;
    memset(&r, 0, sizeof r);
    r.zcl_basic_cmd.dst_addr_u.addr_short = sa;
    r.zcl_basic_cmd.dst_endpoint = ep;
    r.zcl_basic_cmd.src_endpoint = LOCAL_EP;
    r.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
    r.clusterID = cluster;
    r.attr_number = n;
    r.attr_field = attrs;
    esp_zb_zcl_read_attr_cmd_req(&r);
}

static void dump_cb(esp_zb_zdp_status_t st, esp_zb_af_simple_desc_1_1_t *d, void *ctx)
{
    if (st != ESP_ZB_ZDP_STATUS_SUCCESS || !d) { ESP_LOGW(TAG, "dump: simple desc status %d", (int)st); return; }
    ESP_LOGI(TAG, "dump ep %d profile 0x%04x dev 0x%04x in:%d out:%d", d->endpoint, d->app_profile_id, d->app_device_id, d->app_input_cluster_count, d->app_output_cluster_count);
    for (int k = 0; k < d->app_input_cluster_count + d->app_output_cluster_count; k++) ESP_LOGI(TAG, "  %s cluster 0x%04x", k < d->app_input_cluster_count ? "in " : "out", d->app_cluster_list[k]);
}
static bool s_dumped[ZB_MAX_DEV];

static void poll_dev(int i)
{
    if (!s_dumped[i]) {
        s_dumped[i] = true;
        esp_zb_zdo_simple_desc_req_param_t q = { .addr_of_interest = s_d[i].short_addr, .endpoint = s_d[i].ep };
        esp_zb_zdo_simple_desc_req(&q, dump_cb, NULL);
    }
    uint16_t a1[] = { ATTR_ONOFF };
    uint16_t a2[] = { ATTR_RMS_V, ATTR_RMS_I, ATTR_ACT_P };
    read_attrs(s_d[i].short_addr, s_d[i].ep, CL_ONOFF, a1, 1);
    read_attrs(s_d[i].short_addr, s_d[i].ep, CL_ELEC, a2, 3);
}

/* an attribute value arrived (read response or report) */
static void apply_attr(uint16_t sa, uint16_t cluster, const esp_zb_zcl_attribute_t *at)
{
    int i = find_short(sa);
    if (i < 0 || !at->data.value) return;
    const uint8_t *v = at->data.value;
    int32_t val = 0;
    switch (at->data.size) {
    case 1: val = v[0]; break;
    case 2: val = (at->data.type == ESP_ZB_ZCL_ATTR_TYPE_S16) ? (int16_t)(v[0] | (v[1] << 8)) : (uint16_t)(v[0] | (v[1] << 8)); break;
    case 4: val = (int32_t)(v[0] | (v[1] << 8) | (v[2] << 16) | ((uint32_t)v[3] << 24)); break;
    default: return;
    }
    xSemaphoreTake(s_mx, portMAX_DELAY);
    s_last_seen_ms[i] = now_ms();
    if (cluster == CL_ONOFF && at->id == ATTR_ONOFF) { s_d[i].on = val != 0; s_d[i].have_on = true; }
    else if (cluster == CL_ELEC) {
        if (at->id == ATTR_RMS_V) s_d[i].volts = (float)val;
        else if (at->id == ATTR_RMS_I) { s_d[i].va = (float)val; s_d[i].have_pwr = true; }
        else if (at->id == ATTR_ACT_P) { s_d[i].watts = (float)val; s_d[i].have_pwr = true; }
    }
    xSemaphoreGive(s_mx);
}

static esp_err_t core_cb(esp_zb_core_action_callback_id_t id, const void *msg)
{
    if (id == ESP_ZB_CORE_CMD_READ_ATTR_RESP_CB_ID) {
        const esp_zb_zcl_cmd_read_attr_resp_message_t *m = msg;
        for (const esp_zb_zcl_read_attr_resp_variable_t *q = m->variables; q; q = q->next)
            ESP_LOGI(TAG, "rd rsp cl 0x%04x attr 0x%04x st 0x%02x type 0x%02x size %d", m->info.cluster, q->attribute.id, q->status, q->attribute.data.type, q->attribute.data.size);
        for (const esp_zb_zcl_read_attr_resp_variable_t *v = m->variables; v; v = v->next)
            if (v->status == ESP_ZB_ZCL_STATUS_SUCCESS)
                apply_attr(m->info.src_address.u.short_addr, m->info.cluster, &v->attribute);
    } else if (id == ESP_ZB_CORE_REPORT_ATTR_CB_ID) {
        const esp_zb_zcl_report_attr_message_t *m = msg;
        ESP_LOGI(TAG, "report cl 0x%04x attr 0x%04x type 0x%02x size %d", m->cluster, m->attribute.id, m->attribute.data.type, m->attribute.data.size);
        if (m->status == ESP_ZB_ZCL_STATUS_SUCCESS)
            apply_attr(m->src_address.u.short_addr, m->cluster, &m->attribute);
    }
    else ESP_LOGI(TAG, "core cb id 0x%x", (unsigned)id);
    return ESP_OK;
}

/* ------------------------------------------------------------------ interview of a new plug */
static void interview_start(uint8_t slot);

static void interview_failed(int i)
{
    if (s_retries[i] < 4) {
        s_retries[i]++;
        esp_zb_scheduler_alarm(interview_start, (uint8_t)i, 2500);
    } else {
        ESP_LOGW(TAG, "interview of slot %d failed, dropping", i);
        xSemaphoreTake(s_mx, portMAX_DELAY);
        memset(&s_d[i], 0, sizeof s_d[i]);
        xSemaphoreGive(s_mx);
    }
}

static void simple_desc_cb(esp_zb_zdp_status_t st, esp_zb_af_simple_desc_1_1_t *d, void *ctx);

static void next_simple_desc(int i)
{
    if (s_ep_i[i] >= s_ep_n[i]) { interview_failed(i); return; }
    esp_zb_zdo_simple_desc_req_param_t q = { .addr_of_interest = s_d[i].short_addr, .endpoint = s_eps[i][s_ep_i[i]] };
    esp_zb_zdo_simple_desc_req(&q, simple_desc_cb, (void *)(intptr_t)i);
}

static void simple_desc_cb(esp_zb_zdp_status_t st, esp_zb_af_simple_desc_1_1_t *d, void *ctx)
{
    int i = (int)(intptr_t)ctx;
    if (s_d[i].state != ZB_DEV_SETUP) return;
    if (st == ESP_ZB_ZDP_STATUS_SUCCESS && d) {
        bool onoff = false;
        ESP_LOGI(TAG, "ep %d profile 0x%04x dev 0x%04x in:%d out:%d", d->endpoint, d->app_profile_id, d->app_device_id, d->app_input_cluster_count, d->app_output_cluster_count);
        for (int k = 0; k < d->app_input_cluster_count + d->app_output_cluster_count; k++) ESP_LOGI(TAG, "  %s cluster 0x%04x", k < d->app_input_cluster_count ? "in " : "out", d->app_cluster_list[k]);
        for (int k = 0; k < d->app_input_cluster_count; k++) if (d->app_cluster_list[k] == CL_ONOFF) onoff = true;
        if (onoff) {
            xSemaphoreTake(s_mx, portMAX_DELAY);
            s_d[i].ep = d->endpoint;
            snprintf(s_d[i].name, sizeof s_d[i].name, "SOCKET %02X%02X", s_d[i].ieee[1], s_d[i].ieee[0]);
            s_d[i].state = ZB_DEV_READY;
            s_last_seen_ms[i] = now_ms();
            dev_save();
            xSemaphoreGive(s_mx);
            ESP_LOGI(TAG, "paired slot %d short 0x%04x ep %d", i, s_d[i].short_addr, s_d[i].ep);
            poll_dev(i);
            return;
        }
    }
    s_ep_i[i]++;
    next_simple_desc(i);
}

static void active_ep_cb(esp_zb_zdp_status_t st, uint8_t n, uint8_t *list, void *ctx)
{
    int i = (int)(intptr_t)ctx;
    if (s_d[i].state != ZB_DEV_SETUP) return;
    if (st != ESP_ZB_ZDP_STATUS_SUCCESS || n == 0) { interview_failed(i); return; }
    s_ep_n[i] = n > 8 ? 8 : n;
    memcpy(s_eps[i], list, s_ep_n[i]);
    s_ep_i[i] = 0;
    next_simple_desc(i);
}

static void interview_start(uint8_t slot)
{
    if (slot >= ZB_MAX_DEV || s_d[slot].state != ZB_DEV_SETUP) return;
    esp_zb_zdo_active_ep_req_param_t q = { .addr_of_interest = s_d[slot].short_addr };
    esp_zb_zdo_active_ep_req(&q, active_ep_cb, (void *)(intptr_t)slot);
}

/* ------------------------------------------------------------------ stack signals */
static void start_commissioning(uint8_t mode) { esp_zb_bdb_start_top_level_commissioning(mode); }

void esp_zb_app_signal_handler(esp_zb_app_signal_t *sig)
{
    uint32_t *p = sig->p_app_signal;
    esp_err_t st = sig->esp_err_status;
    esp_zb_app_signal_type_t t = *p;
    switch (t) {
    case ESP_ZB_ZDO_SIGNAL_SKIP_STARTUP:
        start_commissioning(ESP_ZB_BDB_MODE_INITIALIZATION);
        break;
    case ESP_ZB_BDB_SIGNAL_DEVICE_FIRST_START:
    case ESP_ZB_BDB_SIGNAL_DEVICE_REBOOT:
        if (st != ESP_OK) {
            ESP_LOGW(TAG, "init failed: %s, retry", esp_err_to_name(st));
            s_net = ZB_NET_ERROR;
            esp_zb_scheduler_alarm(start_commissioning, ESP_ZB_BDB_MODE_INITIALIZATION, 1000);
        } else if (esp_zb_bdb_is_factory_new()) {
            ESP_LOGI(TAG, "factory new: forming network");
            s_net = ZB_NET_FORMING;
            start_commissioning(ESP_ZB_BDB_MODE_NETWORK_FORMATION);
        } else {
            s_channel = esp_zb_get_current_channel();
            s_pan = esp_zb_get_pan_id();
            s_net = ZB_NET_UP;
            ESP_LOGI(TAG, "network restored ch %d pan 0x%04x", s_channel, s_pan);
        }
        break;
    case ESP_ZB_BDB_SIGNAL_FORMATION:
        if (st == ESP_OK) {
            s_channel = esp_zb_get_current_channel();
            s_pan = esp_zb_get_pan_id();
            s_net = ZB_NET_UP;
            ESP_LOGI(TAG, "network formed ch %d pan 0x%04x", s_channel, s_pan);
        } else {
            ESP_LOGW(TAG, "formation failed: %s, retry", esp_err_to_name(st));
            esp_zb_scheduler_alarm(start_commissioning, ESP_ZB_BDB_MODE_NETWORK_FORMATION, 1000);
        }
        break;
    case ESP_ZB_ZDO_SIGNAL_DEVICE_ANNCE: {
        esp_zb_zdo_signal_device_annce_params_t *a = esp_zb_app_signal_get_params(p);
        int i = find_ieee(a->ieee_addr);
        if (i >= 0) {                               /* known plug (re)joined, possibly with a new short address */
            xSemaphoreTake(s_mx, portMAX_DELAY);
            bool changed = s_d[i].short_addr != a->device_short_addr;
            s_d[i].short_addr = a->device_short_addr;
            s_last_seen_ms[i] = now_ms();
            if (changed && s_d[i].state == ZB_DEV_READY) dev_save();
            xSemaphoreGive(s_mx);
            if (s_d[i].state == ZB_DEV_SETUP) esp_zb_scheduler_alarm(interview_start, (uint8_t)i, 800);
            else poll_dev(i);
        } else if (s_pair_until_ms > now_ms() && (i = free_slot()) >= 0) {
            xSemaphoreTake(s_mx, portMAX_DELAY);
            memset(&s_d[i], 0, sizeof s_d[i]);
            memcpy(s_d[i].ieee, a->ieee_addr, 8);
            s_d[i].short_addr = a->device_short_addr;
            s_d[i].state = ZB_DEV_SETUP;
            strlcpy(s_d[i].name, "NEW DEVICE", sizeof s_d[i].name);
            s_retries[i] = 0;
            xSemaphoreGive(s_mx);
            ESP_LOGI(TAG, "new device 0x%04x -> slot %d", a->device_short_addr, i);
            esp_zb_scheduler_alarm(interview_start, (uint8_t)i, 1200);
        }
        break;
    }
    case ESP_ZB_NWK_SIGNAL_PERMIT_JOIN_STATUS:
        break;
    default:
        ESP_LOGD(TAG, "signal %s (0x%x) status %s", esp_zb_zdo_signal_to_string(t), (unsigned)t, esp_err_to_name(st));
        break;
    }
}

/* ------------------------------------------------------------------ control task (all stack calls under the lock) */
static void send_onoff(int i, int cmd)
{
    esp_zb_zcl_on_off_cmd_t c;
    memset(&c, 0, sizeof c);
    c.zcl_basic_cmd.dst_addr_u.addr_short = s_d[i].short_addr;
    c.zcl_basic_cmd.dst_endpoint = s_d[i].ep;
    c.zcl_basic_cmd.src_endpoint = LOCAL_EP;
    c.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
    c.on_off_cmd_id = cmd == 2 ? ESP_ZB_ZCL_CMD_ON_OFF_TOGGLE_ID : (cmd ? ESP_ZB_ZCL_CMD_ON_OFF_ON_ID : ESP_ZB_ZCL_CMD_ON_OFF_OFF_ID);
    esp_zb_zcl_on_off_cmd_req(&c);
}

static void ctl_task(void *arg)
{
    int64_t last_poll = 0;
    int poll_i = 0;
    while (1) {
        qmsg_t m;
        if (xQueueReceive(s_q, &m, pdMS_TO_TICKS(100)) == pdTRUE && s_net == ZB_NET_UP) {
            esp_zb_lock_acquire(portMAX_DELAY);
            switch (m.c) {
            case Q_PAIR:
                if (m.a) { s_pair_until_ms = now_ms() + PAIR_SECONDS * 1000; esp_zb_bdb_open_network(PAIR_SECONDS); }
                else     { s_pair_until_ms = 0; esp_zb_bdb_open_network(0); }
                break;
            case Q_ONOFF:
                if (m.a >= 0 && m.a < ZB_MAX_DEV && s_d[m.a].state == ZB_DEV_READY) {
                    send_onoff(m.a, m.b);
                    if (m.b != 2) { xSemaphoreTake(s_mx, portMAX_DELAY); s_d[m.a].on = m.b; xSemaphoreGive(s_mx); }
                    poll_dev(m.a);
                }
                break;
            case Q_REMOVE:
                if (m.a >= 0 && m.a < ZB_MAX_DEV && s_d[m.a].state != ZB_DEV_FREE) {
                    esp_zb_zdo_mgmt_leave_req_param_t l;
                    memset(&l, 0, sizeof l);
                    memcpy(l.device_address, s_d[m.a].ieee, 8);
                    l.dst_nwk_addr = s_d[m.a].short_addr;
                    esp_zb_zdo_device_leave_req(&l, NULL, NULL);
                    xSemaphoreTake(s_mx, portMAX_DELAY);
                    memset(&s_d[m.a], 0, sizeof s_d[m.a]);
                    dev_save();
                    xSemaphoreGive(s_mx);
                }
                break;
            case Q_RESET: {
                nvs_handle_t h;
                if (nvs_open("zigsocket", NVS_READWRITE, &h) == ESP_OK) { nvs_erase_all(h); nvs_commit(h); nvs_close(h); }
                esp_zb_factory_reset();
                break;
            }
            }
            esp_zb_lock_release();
        }
        int64_t t = now_ms();
        if (s_pair_until_ms && t > s_pair_until_ms) s_pair_until_ms = 0;
        /* round-robin poll: one plug every POLL_MS / (n plugs) so the air is never busy */
        int n = 0;
        for (int i = 0; i < ZB_MAX_DEV; i++) if (s_d[i].state == ZB_DEV_READY) n++;
        if (s_net == ZB_NET_UP && n && t - last_poll >= POLL_MS / n) {
            last_poll = t;
            for (int k = 0; k < ZB_MAX_DEV; k++) {
                poll_i = (poll_i + 1) % ZB_MAX_DEV;
                if (s_d[poll_i].state == ZB_DEV_READY) {
                    esp_zb_lock_acquire(portMAX_DELAY);
                    poll_dev(poll_i);
                    esp_zb_lock_release();
                    break;
                }
            }
        }
    }
}

/* ------------------------------------------------------------------ zigbee task */
static void zb_task(void *arg)
{
    esp_zb_platform_config_t pc;
    memset(&pc, 0, sizeof pc);
    pc.radio_config.radio_mode = ZB_RADIO_MODE_NATIVE;
    pc.host_config.host_connection_mode = ZB_HOST_CONNECTION_MODE_NONE;
    ESP_ERROR_CHECK(esp_zb_platform_config(&pc));

    esp_zb_cfg_t cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.esp_zb_role = ESP_ZB_DEVICE_TYPE_COORDINATOR;
    cfg.install_code_policy = false;
    cfg.nwk_cfg.zczr_cfg.max_children = 10;
    esp_zb_init(&cfg);

    /* local endpoint: basic + identify (server), on/off + electrical measurement (client) */
    esp_zb_cluster_list_t *cl = esp_zb_zcl_cluster_list_create();
    esp_zb_basic_cluster_cfg_t bc = { .zcl_version = ESP_ZB_ZCL_BASIC_ZCL_VERSION_DEFAULT_VALUE, .power_source = ESP_ZB_ZCL_BASIC_POWER_SOURCE_DEFAULT_VALUE };
    esp_zb_cluster_list_add_basic_cluster(cl, esp_zb_basic_cluster_create(&bc), ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
    esp_zb_cluster_list_add_on_off_cluster(cl, esp_zb_on_off_cluster_create(NULL), ESP_ZB_ZCL_CLUSTER_CLIENT_ROLE);
    /* client clusters so responses/reports for these clusters are accepted */
    esp_zb_cluster_list_add_custom_cluster(cl, esp_zb_zcl_attr_list_create(CL_ELEC), ESP_ZB_ZCL_CLUSTER_CLIENT_ROLE);
    esp_zb_cluster_list_add_custom_cluster(cl, esp_zb_zcl_attr_list_create(0x0702), ESP_ZB_ZCL_CLUSTER_CLIENT_ROLE);
    esp_zb_ep_list_t *ep = esp_zb_ep_list_create();
    esp_zb_endpoint_config_t ec = { .endpoint = LOCAL_EP, .app_profile_id = ESP_ZB_AF_HA_PROFILE_ID,
                                    .app_device_id = ESP_ZB_HA_ON_OFF_SWITCH_DEVICE_ID, .app_device_version = 0 };
    esp_zb_ep_list_add_ep(ep, cl, ec);
    esp_zb_device_register(ep);
    esp_zb_core_action_handler_register(core_cb);
    esp_zb_set_primary_network_channel_set(ESP_ZB_TRANSCEIVER_ALL_CHANNELS_MASK);
    ESP_ERROR_CHECK(esp_zb_start(false));
    esp_zb_stack_main_loop();
}

/* ------------------------------------------------------------------ API */
void zb_radio_wifi_first(bool wifi_first)
{
    esp_ieee802154_coex_config_t c = wifi_first
        ? (esp_ieee802154_coex_config_t){ .idle = IEEE802154_IDLE, .txrx = IEEE802154_IDLE, .txrx_at = IEEE802154_IDLE }
        : (esp_ieee802154_coex_config_t){ .idle = IEEE802154_IDLE, .txrx = IEEE802154_LOW, .txrx_at = IEEE802154_MIDDLE };
    esp_ieee802154_set_coex_config(c);
}

void zb_start(void)
{
    s_mx = xSemaphoreCreateMutex();
    s_q = xQueueCreate(8, sizeof(qmsg_t));
    dev_load();
#ifndef ZS_NO_ZB
    xTaskCreate(zb_task, "zigbee", 8192, NULL, 5, NULL);
#endif
    xTaskCreate(ctl_task, "zb_ctl", 6144, NULL, 4, NULL);
}

void zb_get_status(zb_status_t *st)
{
    st->net = s_net; st->channel = s_channel; st->pan = s_pan;
    int64_t left = s_pair_until_ms - now_ms();
    st->pair_left_s = (s_pair_until_ms && left > 0) ? (int)((left + 999) / 1000) : 0;
    int n = 0;
    for (int i = 0; i < ZB_MAX_DEV; i++) if (s_d[i].state != ZB_DEV_FREE) n++;
    st->dev_count = n;
}

bool zb_get_dev(int slot, zb_dev_t *out)
{
    if (slot < 0 || slot >= ZB_MAX_DEV) return false;
    xSemaphoreTake(s_mx, portMAX_DELAY);
    *out = s_d[slot];
    out->online = s_d[slot].state == ZB_DEV_READY && (now_ms() - s_last_seen_ms[slot]) < OFFLINE_MS;
    xSemaphoreGive(s_mx);
    return out->state != ZB_DEV_FREE;
}

static void post(qcmd_t c, int a, int b) { qmsg_t m = { c, a, b }; xQueueSend(s_q, &m, 0); }
void zb_pair(bool open)       { if (open) s_pair_until_ms = now_ms() + PAIR_SECONDS * 1000; else s_pair_until_ms = 0; post(Q_PAIR, open, 0); }
void zb_set_on(int slot, int on) { post(Q_ONOFF, slot, on); }
void zb_remove(int slot)      { post(Q_REMOVE, slot, 0); }
void zb_factory_reset(void)   { post(Q_RESET, 0, 0); }
