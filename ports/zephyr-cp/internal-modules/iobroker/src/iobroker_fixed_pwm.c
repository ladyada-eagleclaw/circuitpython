// This file is part of the CircuitPython project: https://circuitpython.org
//
// SPDX-FileCopyrightText: Copyright (c) 2026 Adafruit Industries LLC
//
// SPDX-License-Identifier: MIT

// Each board-declared fixed route owns a dedicated timer with one output.
// A GPIO claim keeps digitalio and other allocators off that pin until deinit.
#define DT_DRV_COMPAT circuitpython_fixed_pwm

#include <errno.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/pwm.h>

#include "iobroker_internal.h"

typedef struct {
    struct gpio_dt_spec gpio;
    const struct device *pwm;
    uint32_t channel;
    const struct pinctrl_dev_config *pinctrl;
} fixed_pwm_t;

#define PWM_CTLR(inst) DT_PWMS_CTLR(DT_DRV_INST(inst))
#define DECLARE_ROUTE(inst) \
    PINCTRL_DT_DEV_CONFIG_DECLARE(PWM_CTLR(inst)); \
    BUILD_ASSERT(DT_PWMS_FLAGS(DT_DRV_INST(inst)) == PWM_POLARITY_NORMAL); \
    BUILD_ASSERT(DT_PROP(PWM_CTLR(inst), zephyr_deferred_init)); \
    BUILD_ASSERT(DT_PROP_LEN(PWM_CTLR(inst), pinctrl_0) == 1); \
    /* Each timer has exactly one allocatable output. */ \
    enum { UTIL_CAT(fixed_pwm_timer_, DT_DEP_ORD(PWM_CTLR(inst))) };

DT_INST_FOREACH_STATUS_OKAY(DECLARE_ROUTE)

#define ROUTE(inst) { \
        .gpio = GPIO_DT_SPEC_INST_GET(inst, gpios), \
        .pwm = DEVICE_DT_GET(PWM_CTLR(inst)), \
        .channel = DT_PWMS_CHANNEL(DT_DRV_INST(inst)), \
        .pinctrl = PINCTRL_DT_DEV_CONFIG_GET(PWM_CTLR(inst)), \
},
static const fixed_pwm_t routes[] = { DT_INST_FOREACH_STATUS_OKAY(ROUTE) };
static bool allocated[ARRAY_SIZE(routes)];

int iobroker_pwm_channel_allocate(package_pin_t pin, uint32_t frequency,
    bool exclusive, const struct device **dev_out, uint32_t *channel_out) {
    uint16_t soc_pad, gpio_pad;
    const struct device *port;
    gpio_pin_t number;
    if (iobroker_package_pin_soc_pad(pin, &soc_pad) < 0 ||
        iobroker_pad_gpio(soc_pad, &gpio_pad) < 0 ||
        iobroker_gpio_split(gpio_pad, &port, &number) < 0) {
        return -EINVAL;
    }
    for (size_t i = 0; i < ARRAY_SIZE(routes); i++) {
        const fixed_pwm_t *route = &routes[i];
        if (route->gpio.port != port || route->gpio.pin != number) {
            continue;
        }
        int ret = iobroker_gpio_allocate(pin, &port, &number);
        if (ret < 0) {
            return ret;
        }
        // The caller initializes the timer on first use. After release the
        // pad is disconnected, so restore the mux when the timer is reused.
        if (device_is_ready(route->pwm)) {
            ret = pinctrl_apply_state(route->pinctrl, PINCTRL_STATE_DEFAULT);
            if (ret < 0) {
                iobroker_gpio_release(port, number);
                return ret;
            }
        }
        allocated[i] = true;
        *dev_out = route->pwm;
        *channel_out = route->channel;
        return 0;
    }
    return -EINVAL;
}

bool iobroker_pwm_channel_release(const struct device *dev, uint32_t channel) {
    for (size_t i = 0; i < ARRAY_SIZE(routes); i++) {
        const fixed_pwm_t *route = &routes[i];
        if (allocated[i] && route->pwm == dev && route->channel == channel) {
            allocated[i] = false;
            return iobroker_gpio_release(route->gpio.port, route->gpio.pin);
        }
    }
    return false;
}
