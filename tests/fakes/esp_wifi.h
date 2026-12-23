#pragma once
#include <stdint.h>

typedef struct {
    int8_t rssi;
} wifi_ap_record_t;

int esp_wifi_sta_get_ap_info(wifi_ap_record_t *ap);

#include <stdbool.h>
#include "esp_netif.h"

extern const char *const WIFI_EVENT;
enum { WIFI_EVENT_STA_START, WIFI_EVENT_STA_DISCONNECTED };
enum { WIFI_AUTH_WPA2_PSK = 3 };
enum { WIFI_PS_NONE, WIFI_PS_MIN_MODEM };
typedef struct { int unused; } wifi_init_config_t;
#define WIFI_INIT_CONFIG_DEFAULT() { 0 }
typedef union {
    struct {
        uint8_t ssid[32];
        uint8_t password[64];
        struct { int authmode; } threshold;
        struct { bool capable, required; } pmf_cfg;
    } sta;
} wifi_config_t;
#define esp_wifi_init(cfg) ((void)(cfg), 0)
#define esp_wifi_set_storage(x) 0
#define esp_wifi_set_mode(x) 0
#define esp_wifi_set_config(iface, cfg) ((void)(cfg), 0)
#define esp_wifi_set_ps(x) ((void)0)
int esp_wifi_start(void);
int esp_wifi_connect(void);
