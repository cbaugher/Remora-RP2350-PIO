// Minimal HAL stand-in for host-side unit tests.
#pragma once
#include <stdint.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>
typedef volatile bool hal_bit_t;
typedef volatile double hal_float_t;
typedef volatile int32_t hal_s32_t;
typedef enum { HAL_IN = 16, HAL_OUT = 32, HAL_IO = 48 } hal_pin_dir_t;
typedef enum { HAL_RO = 64, HAL_RW = 192 } hal_param_dir_t;
#define STUB_PIN(name, type) \
    static inline int name(hal_pin_dir_t d, type **p, int c, const char *f, ...) \
    { (void)d; (void)c; (void)f; *p = calloc(1, sizeof(type)); return *p ? 0 : -1; }
STUB_PIN(hal_pin_bit_newf, hal_bit_t)
STUB_PIN(hal_pin_float_newf, hal_float_t)
STUB_PIN(hal_pin_s32_newf, hal_s32_t)
static inline int hal_param_float_newf(hal_param_dir_t d, hal_float_t *p, int c, const char *f, ...)
{ (void)d; (void)p; (void)c; (void)f; return 0; }
