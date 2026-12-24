// Runs the unmodified main.c, ha_mqtt.c and ld2420.c together against a
// simulated radar, MQTT broker and clock, and checks what Home Assistant would
// show in failure situations. Time is virtual, so minutes take milliseconds.
//
// Every scenario needs fresh static state in the firmware and therefore runs in
// its own process: without arguments this program starts itself once per
// scenario. "firmware_host_test <scenario> -v" also prints the firmware log.

#include <setjmp.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_app_desc.h"
#include "esp_chip_info.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "mqtt_client.h"
#include "nvs.h"

#include "device_creds.h"
#include "oled_status.h"
#include "ota_update.h"

void app_main(void);
static void advance(int ms);

#define STEP_MS 10
#define BASE "presence/presence-bacad4/"

#define CHECK(cond) do { \
        if (!(cond)) { \
            printf("FAILED %s at %.1f s, line %d: %s\n", g_scenario, g_now_ms / 1000.0, __LINE__, #cond); \
            fflush(stdout); \
            exit(1); \
        } \
    } while (0)

static const char *g_scenario = "";
static int64_t g_now_ms;
static jmp_buf g_finished;

/* ======================= Radar ======================= */
static bool g_radar_alive = true;        // powered and streaming
static bool g_radar_ignores_commands;
static bool g_radar_floods;              // endless garbage, answers nothing
static bool g_radar_command_mode;
static bool g_person;                    // what the radar currently reports
static int g_distance_cm;
static int g_echo_cm = -1;               // where something reflects strongly, -1 = nowhere
static int g_radar_restarts;
static esp_reset_reason_t g_reset_reason = ESP_RST_POWERON;
static uint32_t g_radar_regs[64];
static uint8_t g_rx[512];
static int g_rx_len;

static void rx_put(const uint8_t *data, int len) {
    for (int i = 0; i < len && g_rx_len < (int)sizeof(g_rx); ++i) g_rx[g_rx_len++] = data[i];
}

static void radar_send_frame(void) {
    uint8_t f[45] = {0xF4, 0xF3, 0xF2, 0xF1, 35, 0};
    f[6] = g_person;
    f[7] = (uint8_t)(g_distance_cm & 0xff);
    f[8] = (uint8_t)(g_distance_cm >> 8);
    for (int g = 0; g < 16; ++g) {
        int energy = (g_echo_cm >= 0 && g == g_echo_cm / 70) ? (g < 2 ? 65000 : 900) : 40;
        f[9 + 2 * g] = (uint8_t)(energy & 0xff);
        f[10 + 2 * g] = (uint8_t)(energy >> 8);
    }
    f[41] = 0xF8; f[42] = 0xF7; f[43] = 0xF6; f[44] = 0xF5;
    rx_put(f, sizeof(f));
}

static void radar_ack(uint8_t cmd, const uint8_t *data, int len) {
    uint8_t f[128] = {0xFD, 0xFC, 0xFB, 0xFA, (uint8_t)(4 + len), 0, cmd, 1, 0, 0};
    static const uint8_t footer[4] = {4, 3, 2, 1};
    if (len) memcpy(f + 10, data, (size_t)len);
    memcpy(f + 10 + len, footer, 4);
    rx_put(f, 14 + len);
}

// This radar loses its settings when it restarts.
static void radar_factory_settings(void) {
    static const uint32_t trigger[16] = {60000, 30000, 400, 250, 250, 250, 250, 250, 250, 250, 250, 250, 250, 250, 250, 250};
    static const uint32_t maintain[16] = {40000, 20000, 200, 200, 200, 200, 200, 150, 150, 100, 100, 100, 100, 100, 100, 100};
    g_radar_regs[0] = 0;
    g_radar_regs[1] = 12;
    g_radar_regs[4] = 30;
    memcpy(&g_radar_regs[0x10], trigger, sizeof(trigger));
    memcpy(&g_radar_regs[0x20], maintain, sizeof(maintain));
}

int uart_write_bytes(uart_port_t port, const char *src, size_t size) {
    (void)port;
    const uint8_t *b = (const uint8_t *)src;
    const uint8_t *arg = b + 8;
    int arg_len = b[4] - 2;
    if (!g_radar_alive || g_radar_ignores_commands) return (int)size;

    switch (b[6]) {
        case 0xFF: g_radar_command_mode = true; radar_ack(b[6], NULL, 0); break;
        case 0x68: g_radar_restarts++; radar_factory_settings();  // fall through
        case 0xFE: radar_ack(b[6], NULL, 0); g_radar_command_mode = false; break;
        case 0x12: radar_ack(b[6], NULL, 0); break;
        case 0x07:
            g_radar_regs[arg[0] & 63] = (uint32_t)(arg[2] | arg[3] << 8 | arg[4] << 16);
            radar_ack(b[6], NULL, 0);
            break;
        case 0x08: {
            uint8_t values[64];
            for (int i = 0; i < arg_len / 2; ++i) memcpy(values + 4 * i, &g_radar_regs[arg[2 * i] & 63], 4);
            radar_ack(b[6], values, 4 * (arg_len / 2));
            break;
        }
        case 0x00: radar_ack(b[6], (const uint8_t *)"\6\0v1.5.8", 8); break;
        default: CHECK(!"unknown radar command");
    }
    return (int)size;
}

int uart_read_bytes(uart_port_t port, void *buf, uint32_t length, TickType_t ticks) {
    (void)port;
    if (g_radar_floods && ticks) {
        advance(STEP_MS);
        memset(buf, 0, length);
        return (int)length;
    }
    int64_t end = g_now_ms + ticks;
    while (g_rx_len < (int)length && g_now_ms < end) advance(STEP_MS);
    int n = g_rx_len < (int)length ? g_rx_len : (int)length;
    memcpy(buf, g_rx, (size_t)n);
    memmove(g_rx, g_rx + n, (size_t)(g_rx_len - n));
    g_rx_len -= n;
    return n;
}

int uart_flush(uart_port_t port) { (void)port; g_rx_len = 0; return ESP_OK; }

/* ======================= Broker + MQTT client ======================= */
typedef struct { char topic[128]; char value[1024]; int changes; } retained_t;
static retained_t g_retained[96];
static int g_retained_count;
static esp_event_handler_t g_mqtt_handler;
static enum { MQTT_STOPPED, MQTT_WAITING, MQTT_UP } g_mqtt;
static bool g_link_up = true;
static int64_t g_mqtt_retry_ms, g_link_lost_ms;

static retained_t *retained(const char *topic) {
    for (int i = 0; i < g_retained_count; ++i) {
        if (!strcmp(g_retained[i].topic, topic)) return &g_retained[i];
    }
    CHECK(g_retained_count < 96);
    snprintf(g_retained[g_retained_count].topic, sizeof(g_retained[0].topic), "%s", topic);
    return &g_retained[g_retained_count++];
}

static void broker_store(const char *topic, const char *value) {
    retained_t *r = retained(topic);
    if (!strcmp(r->value, value)) return;
    snprintf(r->value, sizeof(r->value), "%s", value);
    r->changes++;
}

// Last value HA received, and how often it changed.
static const char *ha(const char *name) {
    char topic[128];
    snprintf(topic, sizeof(topic), BASE "%s", name);
    return retained(topic)->value;
}
static int ha_changes(const char *name) {
    char topic[128];
    snprintf(topic, sizeof(topic), BASE "%s", name);
    return retained(topic)->changes;
}
static bool ha_is(const char *name, const char *value) { return !strcmp(ha(name), value); }
static bool ha_available(void) { return ha_is("status", "online") && ha_is("radar/status", "online"); }

int esp_mqtt_client_publish(esp_mqtt_client_handle_t client, const char *topic, const char *data,
                            int len, int qos, int retain) {
    (void)client; (void)len; (void)retain;
    // esp-mqtt resends unconfirmed QoS 1 messages after a reconnect, which can
    // replace the current state with an old one.
    CHECK(qos == 0);
    if (g_mqtt != MQTT_UP) return -1;
    if (g_link_up) broker_store(topic, data ? data : "");
    return 0;
}

static void mqtt_event(esp_mqtt_event_id_t id) {
    esp_mqtt_event_t event = {.protocol_ver = MQTT_PROTOCOL_V_5};
    g_mqtt_handler(NULL, NULL, id, &event);
}

static void mqtt_command(const char *name, const char *value) {
    char topic[128];
    snprintf(topic, sizeof(topic), BASE "cmd/%s", name);
    esp_mqtt_event_t event = {.topic = topic, .topic_len = (int)strlen(topic), .data = value,
                              .data_len = (int)strlen(value), .total_data_len = (int)strlen(value)};
    g_mqtt_handler(NULL, NULL, MQTT_EVENT_DATA, &event);
}

static void mqtt_step(void) {
    if (g_link_up) g_link_lost_ms = g_now_ms;
    if (g_mqtt == MQTT_WAITING && g_now_ms >= g_mqtt_retry_ms) {
        if (g_link_up) {
            g_mqtt = MQTT_UP;
            mqtt_event(MQTT_EVENT_CONNECTED);
        } else {
            g_mqtt_retry_ms = g_now_ms + 5000;
        }
    } else if (g_mqtt == MQTT_UP && g_now_ms - g_link_lost_ms > 20000) {  // keepalive
        g_mqtt = MQTT_WAITING;
        g_mqtt_retry_ms = g_now_ms + 5000;
        broker_store(BASE "status", "offline");  // last will
        mqtt_event(MQTT_EVENT_DISCONNECTED);
    }
}

esp_mqtt_client_handle_t esp_mqtt_client_init(const esp_mqtt_client_config_t *c) { (void)c; return (void *)1; }
int esp_mqtt_client_subscribe(esp_mqtt_client_handle_t c, const char *t, int q) { (void)c; (void)t; (void)q; return 1; }
esp_err_t esp_mqtt5_client_set_connect_property(esp_mqtt_client_handle_t c, const esp_mqtt5_connection_property_config_t *p) { (void)c; (void)p; return ESP_OK; }
esp_err_t esp_mqtt_client_register_event(esp_mqtt_client_handle_t c, int32_t id, void *h, void *arg) { (void)c; (void)id; (void)arg; g_mqtt_handler = (esp_event_handler_t)h; return ESP_OK; }
esp_err_t esp_mqtt_client_start(esp_mqtt_client_handle_t c) { (void)c; g_mqtt = MQTT_WAITING; g_mqtt_retry_ms = g_now_ms + 300; return ESP_OK; }
esp_err_t esp_mqtt_client_stop(esp_mqtt_client_handle_t c) { (void)c; return ESP_OK; }
esp_err_t esp_mqtt_client_destroy(esp_mqtt_client_handle_t c) { (void)c; return ESP_OK; }
esp_err_t esp_mqtt_client_reconnect(esp_mqtt_client_handle_t c) { (void)c; return ESP_OK; }

/* ======================= Platform ======================= */
struct fake_timer { esp_timer_create_args_t args; int64_t due_ms; bool armed; };
static struct fake_timer g_timers[4];
static int g_timer_count;
static void (*g_worker)(void *);
static bool g_worker_notified, g_worker_running;
static jmp_buf g_worker_idle;
static esp_event_handler_t g_wifi_handler, g_ip_handler;
static int64_t g_ip_ms = -1;
static EventBits_t g_event_bits;
static oled_status_snapshot_cb_t g_oled_snapshot;
static struct { char key[16]; int32_t value; } g_nvs[16];
static int g_nvs_count;
const char *const WIFI_EVENT = "wifi";
const char *const IP_EVENT = "ip";

int64_t esp_timer_get_time(void) { return g_now_ms * 1000; }
TickType_t xTaskGetTickCount(void) { return (TickType_t)g_now_ms; }
void vTaskDelay(TickType_t ticks) { advance(ticks < STEP_MS ? STEP_MS : (int)ticks); }

int esp_timer_create(const esp_timer_create_args_t *args, esp_timer_handle_t *out) {
    g_timers[g_timer_count].args = *args;
    *out = &g_timers[g_timer_count++];
    return ESP_OK;
}
int esp_timer_start_once(esp_timer_handle_t t, uint64_t us) { t->due_ms = g_now_ms + (int64_t)(us / 1000); t->armed = true; return ESP_OK; }
int esp_timer_stop(esp_timer_handle_t t) { t->armed = false; return ESP_OK; }

// The only worker task is the one that writes radar settings. It runs to
// completion inside advance() and returns here when it waits for more work.
BaseType_t xTaskCreate(void (*fn)(void *), const char *name, int stack, void *arg, int prio, TaskHandle_t *out) {
    (void)name; (void)stack; (void)arg; (void)prio;
    g_worker = fn;
    *out = (void *)1;
    return pdPASS;
}
void xTaskNotifyGive(TaskHandle_t t) { (void)t; g_worker_notified = true; }
uint32_t ulTaskNotifyTake(BaseType_t clear, TickType_t ticks) {
    (void)clear; (void)ticks;
    if (!g_worker_notified) longjmp(g_worker_idle, 1);
    g_worker_notified = false;
    return 1;
}

int esp_event_handler_instance_register(esp_event_base_t base, int32_t id, esp_event_handler_t h, void *arg, esp_event_handler_instance_t *inst) {
    (void)id; (void)arg; (void)inst;
    if (base == WIFI_EVENT) g_wifi_handler = h; else g_ip_handler = h;
    return ESP_OK;
}
int esp_wifi_start(void) { g_wifi_handler(NULL, WIFI_EVENT, WIFI_EVENT_STA_START, NULL); return ESP_OK; }
int esp_wifi_connect(void) { g_ip_ms = g_now_ms + 2000; return ESP_OK; }
int esp_wifi_sta_get_ap_info(wifi_ap_record_t *ap) { ap->rssi = -60; return ESP_OK; }
esp_netif_t *esp_netif_get_handle_from_ifkey(const char *key) { (void)key; return NULL; }
int esp_netif_get_ip_info(esp_netif_t *n, esp_netif_ip_info_t *ip) { (void)n; (void)ip; return ESP_FAIL; }
EventGroupHandle_t xEventGroupCreate(void) { return (void *)1; }
EventBits_t xEventGroupSetBits(EventGroupHandle_t g, EventBits_t b) { (void)g; return g_event_bits |= b; }
EventBits_t xEventGroupClearBits(EventGroupHandle_t g, EventBits_t b) { (void)g; return g_event_bits &= ~b; }
EventBits_t xEventGroupWaitBits(EventGroupHandle_t g, EventBits_t b, BaseType_t c, BaseType_t a, TickType_t t) {
    (void)g; (void)c; (void)a; (void)t;
    while (!(g_event_bits & b)) advance(STEP_MS);
    return g_event_bits;
}
SemaphoreHandle_t xSemaphoreCreateMutex(void) { return (void *)1; }
SemaphoreHandle_t xSemaphoreCreateRecursiveMutex(void) { return (void *)1; }
BaseType_t xSemaphoreTake(SemaphoreHandle_t s, TickType_t t) { (void)s; (void)t; return pdTRUE; }
BaseType_t xSemaphoreGive(SemaphoreHandle_t s) { (void)s; return pdTRUE; }
BaseType_t xSemaphoreTakeRecursive(SemaphoreHandle_t s, TickType_t t) { (void)s; (void)t; return pdTRUE; }
BaseType_t xSemaphoreGiveRecursive(SemaphoreHandle_t s) { (void)s; return pdTRUE; }
void vSemaphoreDelete(SemaphoreHandle_t s) { (void)s; }
esp_err_t uart_wait_tx_done(uart_port_t p, TickType_t t) { (void)p; (void)t; return ESP_OK; }
esp_err_t uart_driver_install(uart_port_t p, int rx, int tx, int q, void *qh, int f) { (void)p; (void)rx; (void)tx; (void)q; (void)qh; (void)f; return ESP_OK; }
esp_err_t uart_driver_delete(uart_port_t p) { (void)p; CHECK(!"UART must stay open"); return ESP_OK; }
esp_err_t uart_param_config(uart_port_t p, const uart_config_t *c) { (void)p; (void)c; return ESP_OK; }
esp_err_t uart_set_pin(uart_port_t p, int tx, int rx, int rts, int cts) { (void)p; (void)tx; (void)rx; (void)rts; (void)cts; return ESP_OK; }
esp_err_t gpio_config(const gpio_config_t *c) { (void)c; return ESP_OK; }
int gpio_get_level(gpio_num_t g) { (void)g; return g_person; }
int nvs_open(const char *name, int mode, nvs_handle_t *out) { (void)mode; *out = 1; return strcmp(name, "ld2420_app") ? ESP_FAIL : ESP_OK; }
int nvs_get_i32(nvs_handle_t h, const char *key, int32_t *out) {
    (void)h;
    for (int i = 0; i < g_nvs_count; ++i) {
        if (!strcmp(g_nvs[i].key, key)) { *out = g_nvs[i].value; return ESP_OK; }
    }
    return ESP_FAIL;
}
int nvs_set_i32(nvs_handle_t h, const char *key, int32_t v) {
    (void)h;
    CHECK(strlen(key) < 16);  // NVS limit
    int i = 0;
    while (i < g_nvs_count && strcmp(g_nvs[i].key, key)) i++;
    CHECK(i < 16);
    if (i == g_nvs_count) g_nvs_count++;
    snprintf(g_nvs[i].key, sizeof(g_nvs[i].key), "%s", key);
    g_nvs[i].value = v;
    return ESP_OK;
}
static int nvs_value(const char *key) { int32_t v; return nvs_get_i32(1, key, &v) == ESP_OK ? (int)v : -1; }
const esp_app_desc_t *esp_app_get_description(void) { static const esp_app_desc_t d = {"9.8.7"}; return &d; }
void esp_efuse_mac_get_default(uint8_t mac[6]) { static const uint8_t m[6] = {0x50, 0x78, 0x7d, 0xba, 0xca, 0xd4}; memcpy(mac, m, 6); }
void esp_chip_info(esp_chip_info_t *out) { memset(out, 0, sizeof(*out)); }
const char *esp_err_to_name(esp_err_t err) { (void)err; return "ERR"; }
void esp_restart(void) { CHECK(!"unexpected restart"); }
esp_reset_reason_t esp_reset_reason(void) { return g_reset_reason; }
bool oled_status_init(oled_status_snapshot_cb_t cb, const char *version) { (void)version; g_oled_snapshot = cb; return true; }
esp_err_t device_creds_load(device_creds_t *out) {
    memset(out, 0, sizeof(*out));
    strcpy(out->wifi_ssid, "test");
    strcpy(out->mqtt_user, "test");
    return ESP_OK;
}
void ota_update_init(uint32_t s) { (void)s; }
bool ota_update_pending_verify(void) { return false; }
void ota_update_mark_valid(void) {}
esp_err_t ota_update_start(const ota_update_request_t *r, ota_update_progress_cb_t p, ota_update_result_cb_t d) { (void)r; (void)p; (void)d; return ESP_FAIL; }

static oled_status_snapshot_t oled(void) {
    oled_status_snapshot_t s = {0};
    g_oled_snapshot(&s);
    return s;
}

/* ======================= Scenarios ======================= */
// Called every 10 ms. AT(seconds) runs its block once at that time.
#define AT(s) if (g_now_ms == (int64_t)((s) * 1000))
#define DONE() longjmp(g_finished, 1)

static void person(int cm) { g_person = true; g_distance_cm = g_echo_cm = cm; }
static void nobody(void) { g_person = false; g_distance_cm = 0; g_echo_cm = -1; }
static void radar_holds_presence(void) { g_person = true; g_distance_cm = 0; g_echo_cm = -1; }

static void walk_in_and_out(void) {
    AT(5) { CHECK(ha_available()); CHECK(ha_is("presence", "OFF")); }
    AT(10) person(150);
    AT(12) { CHECK(ha_is("presence", "ON")); CHECK(ha_is("movement/mid_range", "ON")); }
    AT(30) nobody();
    AT(59) CHECK(ha_is("presence", "ON"));
    AT(61) { CHECK(ha_is("presence", "OFF")); CHECK(ha_is("movement/mid_range", "OFF")); }
    AT(200) { CHECK(ha_changes("presence") == 3); DONE(); }
}

static void silent_radar_makes_presence_unavailable(void) {
    AT(10) person(150);
    AT(30) g_radar_alive = false;
    AT(38) CHECK(ha_available());
    AT(42) CHECK(ha_is("radar/status", "offline"));
    AT(59) CHECK(ha_is("radar_fault", "OFF"));
    AT(62) CHECK(ha_is("radar_fault", "ON"));
    AT(300) {
        CHECK(ha_is("status", "online"));
        CHECK(ha_is("presence", "ON"));  // never a made-up OFF
        CHECK(!oled().sensor_packets_valid);
        g_radar_alive = true;
        nobody();
    }
    // Back: available again, and the room must be seen empty for the timeout.
    AT(320) { CHECK(ha_available()); CHECK(ha_is("presence", "ON")); CHECK(oled().sensor_packets_valid); }
    AT(340) { CHECK(ha_is("presence", "OFF")); CHECK(ha_is("radar_fault", "OFF")); DONE(); }
}

static void short_radar_gap_does_not_clear_presence(void) {
    AT(10) person(150);
    AT(30) g_radar_alive = false;
    AT(38) g_radar_alive = true;
    AT(60) { CHECK(ha_available()); CHECK(ha_is("presence", "ON")); CHECK(ha_changes("presence") == 2); DONE(); }
}

// A radar that keeps dropping out must not hold presence ON for ever.
static void unstable_radar_still_clears_presence(void) {
    AT(10) person(150);
    AT(20) nobody();
    if (g_now_ms > 20000) g_radar_alive = (g_now_ms / 1000) % 6 < 2;  // 2 s on, 4 s off
    AT(180) { CHECK(ha_is("presence", "OFF")); DONE(); }
}

static void outage_ends_with_current_state(void) {
    AT(10) person(150);
    AT(20) g_link_up = false;
    AT(21) nobody();
    AT(90) g_link_up = true;
    AT(100) {
        CHECK(ha_available());
        CHECK(ha_is("presence", "OFF"));
        CHECK(ha_is("movement/mid_range", "OFF"));
        DONE();
    }
}

static void short_outage_is_healed_by_refresh(void) {
    AT(10) person(150);
    AT(20) nobody();
    AT(48) g_link_up = false;  // OFF is lost, the connection survives
    AT(55) { g_link_up = true; CHECK(ha_is("presence", "ON")); }
    AT(90) { CHECK(ha_is("presence", "OFF")); CHECK(ha_is("movement/mid_range", "OFF")); DONE(); }
}

static void restart_clears_old_zone_states(void) {
    AT(0.01) { broker_store(BASE "presence", "ON"); broker_store(BASE "movement/far_range", "ON"); }
    AT(10) { CHECK(ha_is("presence", "OFF")); CHECK(ha_is("movement/far_range", "OFF")); DONE(); }
}

static void starts_without_radar(void) {
    AT(0.01) { g_radar_alive = false; broker_store(BASE "presence", "ON"); }
    AT(15) {
        CHECK(ha_is("status", "online"));
        CHECK(ha_is("radar/status", "offline"));
        CHECK(ha_is("presence", "ON"));      // unavailable in HA, not a made-up OFF
        CHECK(ha_is("radar_fault", ""));     // no verdict yet
        CHECK(ha_is("cfg/ld2420/detection_range_m", ""));
    }
    AT(40) CHECK(ha_is("radar_fault", "ON"));
    AT(50) { g_radar_alive = true; person(150); }
    AT(60) {
        CHECK(ha_available());
        CHECK(ha_is("presence", "ON"));
        CHECK(ha_is("radar_fault", "OFF"));
        CHECK(ha_is("cfg/ld2420/detection_range_m", "7.0"));
        CHECK(ha_is("ld2420/fw_version", "v1.5.8"));
        DONE();
    }
}

static void starts_with_flooding_radar(void) {
    AT(0.01) { g_radar_alive = false; g_radar_floods = true; }
    AT(15) { CHECK(ha_is("status", "online")); CHECK(ha_is("radar/status", "offline")); DONE(); }
}

static void radar_nobody_is_final(void) {
    AT(10) person(150);
    AT(20) nobody();
    if (g_now_ms > 20000) g_distance_cm = (g_now_ms / 200) % 2 ? 240 : 252;  // "nobody", but with a distance
    AT(110) { CHECK(ha_is("presence", "OFF")); CHECK(ha_changes("presence") == 3); DONE(); }
}

static void new_visit_ignores_old_distances(void) {
    for (int i = 0; i < 12; ++i) AT(10 + i * 0.3) person(380 - i * 8);
    AT(20) nobody();
    AT(70) person(60);
    AT(72) {
        CHECK(ha_is("movement/near_range", "ON"));
        CHECK(ha_is("movement/far_range", "OFF"));
        CHECK(ha_is("movement_distance_cm", "60.0"));
        DONE();
    }
}

static void distance_settles_when_target_stops(void) {
    for (int i = 0; i < 6; ++i) AT(10 + i * 0.1) person(350 - i * 50);  // stops at 100 cm
    AT(15) { CHECK(ha_is("movement_distance_cm", "100.0")); CHECK(ha_is("movement/mid_range", "ON")); DONE(); }
}

static void distance_beyond_four_metres(void) {
    AT(10) person(300);
    AT(20) person(820);
    AT(25) {
        CHECK(ha_is("presence", "ON"));
        CHECK(ha_is("movement_distance_cm", "820.0"));
        CHECK(ha_is("movement/far_range", "OFF"));
        DONE();
    }
}

// The radar still reports presence but no distance: HA must not keep showing
// the last one, nor the zone it was in.
static void lost_distance_is_cleared(void) {
    AT(10) person(150);
    AT(20) { radar_holds_presence(); }
    AT(45) CHECK(ha_is("movement_distance_cm", "150.0"));
    AT(55) {
        CHECK(ha_is("presence", "ON"));
        CHECK(ha_is("movement_distance_cm", "None"));
        CHECK(ha_is("movement/mid_range", "OFF"));
        person(300);
    }
    AT(56) { CHECK(ha_is("movement_distance_cm", "300.0")); CHECK(ha_is("movement/far_range", "ON")); nobody(); }
    AT(90) { CHECK(ha_is("presence", "OFF")); CHECK(ha_is("movement_distance_cm", "None")); DONE(); }
}

// One hit from noise: the radar then holds presence for its own 30 s.
static void single_hit_is_ignored(void) {
    AT(20) person(630);
    AT(20.2) radar_holds_presence();
    AT(50.2) nobody();
    AT(120) {
        CHECK(ha_changes("presence") == 1);  // only the first OFF
        CHECK(strstr(ha("ld2420/echo"), "\"ignored_hits\":1"));
        person(300);
    }
    AT(121.5) { CHECK(ha_is("presence", "ON")); DONE(); }
}

// Someone the radar keeps detecting is reported even if no echo is strong.
static void weak_but_lasting_detection_counts(void) {
    AT(20) radar_holds_presence();
    AT(50) CHECK(ha_is("presence", "OFF"));
    AT(54) { CHECK(ha_is("presence", "ON")); DONE(); }
}

static void echo_shows_what_holds_presence(void) {
    AT(10) { g_person = true; g_echo_cm = 640; }  // presence without a distance
    AT(80) {
        CHECK(strstr(ha("ld2420/echo"), "\"echo_m\":6.65"));
        CHECK(strstr(ha("ld2420/echo"), "\"radar_presence\":true"));
        CHECK(strstr(ha("ld2420/echo"), "\"percent_of_threshold\":900"));
        DONE();
    }
}

static void restart_also_restarts_radar(void) {
    AT(0.01) g_reset_reason = ESP_RST_SW;
    AT(15) { CHECK(g_radar_restarts == 1); CHECK(ha_available()); CHECK(ha_is("ld2420/fw_version", "v1.5.8")); DONE(); }
}

static void power_up_does_not_restart_radar(void) {
    AT(15) { CHECK(g_radar_restarts == 0); CHECK(ha_available()); DONE(); }
}

static void setting_is_written_to_radar(void) {
    AT(10) mqtt_command("ld2420/detection_range_m", "4.9");
    AT(20) { CHECK(g_radar_regs[1] == 6); CHECK(ha_is("cfg/ld2420/detection_range_m", "4.9")); }
    AT(30) mqtt_command("ld2420/sensitivity", "Low");
    AT(50) { CHECK(g_radar_regs[0x12] == 640); CHECK(ha_is("cfg/ld2420/sensitivity", "Low")); DONE(); }
}

static void settings_survive_radar_restart(void) {
    AT(0.01) {
        g_reset_reason = ESP_RST_SW;
        nvs_set_i32(1, "ld_min_gate", 0); nvs_set_i32(1, "ld_max_gate", 6);
        nvs_set_i32(1, "ld_delay_s", 30); nvs_set_i32(1, "ld_sens", 0);
    }
    AT(25) {
        CHECK(g_radar_restarts == 1);
        CHECK(g_radar_regs[1] == 6);
        CHECK(g_radar_regs[0x12] == 640);
        CHECK(ha_is("cfg/ld2420/detection_range_m", "4.9"));
        CHECK(ha_is("cfg/ld2420/sensitivity", "Low"));
        CHECK(ha_changes("cfg/ld2420/detection_range_m") == 1);  // factory value never shown
        DONE();
    }
}

static void settings_survive_radar_power_loss(void) {
    AT(10) { mqtt_command("ld2420/detection_range_m", "4.9"); mqtt_command("ld2420/sensitivity", "High"); }
    AT(30) {
        CHECK(nvs_value("ld_max_gate") == 6);
        CHECK(nvs_value("ld_sens") == 2);
        g_radar_alive = false;
        radar_factory_settings();
    }
    AT(45) g_radar_alive = true;
    AT(60) { CHECK(g_radar_regs[1] == 6); CHECK(g_radar_regs[0x12] == 240); CHECK(ha_is("cfg/ld2420/detection_range_m", "4.9")); DONE(); }
}

// Settings that were never changed from HA are left as the radar has them.
static void unsaved_settings_are_left_alone(void) {
    AT(20) { CHECK(g_radar_regs[1] == 9); CHECK(nvs_value("ld_max_gate") == -1); DONE(); }
}

static void setting_is_retried(void) {
    AT(10) { g_radar_ignores_commands = true; mqtt_command("ld2420/sensitivity", "High"); }
    AT(15) g_radar_ignores_commands = false;
    AT(40) { CHECK(g_radar_regs[0x12] == 240); CHECK(ha_is("cfg/ld2420/sensitivity", "High")); DONE(); }
}

static void rejected_setting_is_not_shown_as_applied(void) {
    AT(10) {
        g_radar_ignores_commands = true;
        mqtt_command("ld2420/detection_range_m", "4.9");
        mqtt_command("ld2420/sensitivity", "High");
    }
    AT(60) {
        CHECK(g_radar_regs[1] == 9);
        CHECK(ha_is("cfg/ld2420/detection_range_m", "7.0"));
        CHECK(ha_is("cfg/ld2420/sensitivity", "Medium"));
        CHECK(nvs_value("ld_max_gate") == -1);
        DONE();
    }
}

static const struct { const char *name; void (*step)(void); int presence_timeout_s; } SCENARIOS[] = {
    {"walk_in_and_out", walk_in_and_out, 30},
    {"silent_radar_makes_presence_unavailable", silent_radar_makes_presence_unavailable, 30},
    {"short_radar_gap_does_not_clear_presence", short_radar_gap_does_not_clear_presence, 5},
    {"unstable_radar_still_clears_presence", unstable_radar_still_clears_presence, 30},
    {"outage_ends_with_current_state", outage_ends_with_current_state, 30},
    {"short_outage_is_healed_by_refresh", short_outage_is_healed_by_refresh, 30},
    {"restart_clears_old_zone_states", restart_clears_old_zone_states, 30},
    {"starts_without_radar", starts_without_radar, 30},
    {"starts_with_flooding_radar", starts_with_flooding_radar, 30},
    {"radar_nobody_is_final", radar_nobody_is_final, 30},
    {"lost_distance_is_cleared", lost_distance_is_cleared, 30},
    {"single_hit_is_ignored", single_hit_is_ignored, 30},
    {"weak_but_lasting_detection_counts", weak_but_lasting_detection_counts, 30},
    {"echo_shows_what_holds_presence", echo_shows_what_holds_presence, 30},
    {"restart_also_restarts_radar", restart_also_restarts_radar, 30},
    {"power_up_does_not_restart_radar", power_up_does_not_restart_radar, 30},
    {"new_visit_ignores_old_distances", new_visit_ignores_old_distances, 30},
    {"distance_settles_when_target_stops", distance_settles_when_target_stops, 30},
    {"distance_beyond_four_metres", distance_beyond_four_metres, 30},
    {"setting_is_written_to_radar", setting_is_written_to_radar, 30},
    {"settings_survive_radar_restart", settings_survive_radar_restart, 30},
    {"settings_survive_radar_power_loss", settings_survive_radar_power_loss, 30},
    {"unsaved_settings_are_left_alone", unsaved_settings_are_left_alone, 30},
    {"setting_is_retried", setting_is_retried, 30},
    {"rejected_setting_is_not_shown_as_applied", rejected_setting_is_not_shown_as_applied, 30},
};
#define SCENARIO_COUNT (int)(sizeof(SCENARIOS) / sizeof(SCENARIOS[0]))
static void (*g_step)(void);

static void advance(int ms) {
    for (int t = 0; t < ms; t += STEP_MS) {
        g_now_ms += STEP_MS;
        g_step();
        CHECK(g_now_ms < 3600 * 1000);
        if (g_now_ms % 100 == 0 && g_radar_alive && !g_radar_command_mode) radar_send_frame();
        if (g_ip_ms >= 0 && g_now_ms >= g_ip_ms) {
            ip_event_got_ip_t ip = {0};
            g_ip_ms = -1;
            g_ip_handler(NULL, IP_EVENT, IP_EVENT_STA_GOT_IP, &ip);
        }
        mqtt_step();
        for (int i = 0; i < g_timer_count; ++i) {
            if (g_timers[i].armed && g_now_ms >= g_timers[i].due_ms) {
                g_timers[i].armed = false;
                g_timers[i].args.callback(g_timers[i].args.arg);
            }
        }
        if (g_worker && g_worker_notified && !g_worker_running) {
            g_worker_running = true;
            if (!setjmp(g_worker_idle)) g_worker(NULL);
            g_worker_running = false;
        }
    }
}

static int run_scenario(int index) {
    // Radar as configured at the factory, except for a range of 7.0 m.
    radar_factory_settings();
    g_radar_regs[1] = 9;

    g_scenario = SCENARIOS[index].name;
    nvs_set_i32(1, "pres_to_s", SCENARIOS[index].presence_timeout_s);
    g_step = SCENARIOS[index].step;
    if (setjmp(g_finished) == 0) {
        app_main();
        CHECK(!"app_main returned");
    }
    printf("ok firmware_%s\n", g_scenario);
    return 0;
}

int main(int argc, char **argv) {
    if (argc > 1) {
        for (int i = 0; i < SCENARIO_COUNT; ++i) {
            if (!strcmp(argv[1], SCENARIOS[i].name)) return run_scenario(i);
        }
        printf("unknown scenario %s\n", argv[1]);
        return 2;
    }
    int failed = 0;
    for (int i = 0; i < SCENARIO_COUNT; ++i) {
        char cmd[1024];
        // Firmware log lines are hidden; "ok"/"FAILED" lines are kept.
        snprintf(cmd, sizeof(cmd), "\"\"%s\" %s | findstr /B /C:\"ok \" /C:\"FAILED\"\"", argv[0], SCENARIOS[i].name);
        fflush(stdout);
        FILE *p = _popen(cmd, "r");
        char line[512];
        bool ok = false;
        while (p && fgets(line, sizeof(line), p)) {
            fputs(line, stdout);
            if (!strncmp(line, "ok ", 3)) ok = true;
        }
        if (p) _pclose(p);
        if (!ok) { printf("FAILED scenario %s\n", SCENARIOS[i].name); failed++; }
    }
    return failed ? 1 : 0;
}
