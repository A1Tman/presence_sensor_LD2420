#pragma once
typedef struct { int unused; } esp_sntp_config_t;
#define ESP_NETIF_SNTP_DEFAULT_CONFIG(server) { 0 }
#define esp_netif_sntp_init(cfg) ((void)(cfg), 0)
