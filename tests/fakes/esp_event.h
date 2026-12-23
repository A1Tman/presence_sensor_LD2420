#pragma once
#include <stdint.h>

typedef const char *esp_event_base_t;

#define ESP_EVENT_ANY_ID (-1)

typedef void (*esp_event_handler_t)(void *arg, esp_event_base_t base, int32_t id, void *data);
typedef void *esp_event_handler_instance_t;
int esp_event_handler_instance_register(esp_event_base_t base, int32_t id, esp_event_handler_t handler,
                                        void *arg, esp_event_handler_instance_t *instance);
#define esp_event_loop_create_default() 0
