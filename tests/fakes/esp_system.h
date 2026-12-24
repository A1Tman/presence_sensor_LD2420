#pragma once

#include "esp_err.h"

const char *esp_err_to_name(esp_err_t err);
void esp_restart(void);

typedef enum { ESP_RST_UNKNOWN = 0, ESP_RST_POWERON = 1, ESP_RST_SW = 3 } esp_reset_reason_t;
esp_reset_reason_t esp_reset_reason(void);
