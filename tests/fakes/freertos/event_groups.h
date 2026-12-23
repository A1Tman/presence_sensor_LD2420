#pragma once
#include "freertos/FreeRTOS.h"

typedef void *EventGroupHandle_t;
typedef unsigned int EventBits_t;
#define BIT0 1
#define BIT1 2

EventGroupHandle_t xEventGroupCreate(void);
EventBits_t xEventGroupSetBits(EventGroupHandle_t group, EventBits_t bits);
EventBits_t xEventGroupClearBits(EventGroupHandle_t group, EventBits_t bits);
EventBits_t xEventGroupWaitBits(EventGroupHandle_t group, EventBits_t bits, BaseType_t clear,
                                BaseType_t all, TickType_t ticks);
