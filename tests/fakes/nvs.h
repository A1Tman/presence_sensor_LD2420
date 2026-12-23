#pragma once
#include <stdint.h>
#include "esp_err.h"

typedef int nvs_handle_t;
enum { NVS_READONLY, NVS_READWRITE };

int nvs_open(const char *name, int mode, nvs_handle_t *out);
int nvs_get_i32(nvs_handle_t handle, const char *key, int32_t *out);
int nvs_set_i32(nvs_handle_t handle, const char *key, int32_t value);
#define nvs_commit(handle) 0
#define nvs_erase_all(handle) 0
#define nvs_close(handle) ((void)0)
