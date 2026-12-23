#pragma once
#include <stdint.h>

int64_t esp_timer_get_time(void);

typedef struct {
    void (*callback)(void *arg);
    void *arg;
    const char *name;
} esp_timer_create_args_t;
typedef struct fake_timer *esp_timer_handle_t;

int esp_timer_create(const esp_timer_create_args_t *args, esp_timer_handle_t *out);
int esp_timer_start_once(esp_timer_handle_t timer, uint64_t timeout_us);
int esp_timer_stop(esp_timer_handle_t timer);
