/*
 * Copyright (c) 2026 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 */

#define DT_DRV_COMPAT zmk_input_processor_wheel_keys

#include <zephyr/dt-bindings/input/input-event-codes.h>

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <drivers/input_processor.h>

#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#include <zmk/behavior.h>
#include <zmk/virtual_key_position.h>
#include <zmk/events/position_state_changed.h>

struct ip_wheel_keys_config {
    uint8_t index;
    struct zmk_behavior_binding wheel_up;
    struct zmk_behavior_binding wheel_down;
    struct zmk_behavior_binding hwheel_up;
    struct zmk_behavior_binding hwheel_down;
};

static int ip_wheel_keys_tap(const struct ip_wheel_keys_config *cfg,
                             const struct zmk_behavior_binding *binding, uint32_t count,
                             uint8_t input_device_index) {
    for (uint32_t i = 0; i < count; i++) {
        struct zmk_behavior_binding_event event = {
            .position = ZMK_VIRTUAL_KEY_POSITION_BEHAVIOR_INPUT_PROCESSOR(input_device_index,
                                                                           cfg->index),
            .timestamp = k_uptime_get(),
#if IS_ENABLED(CONFIG_ZMK_SPLIT)
            .source = ZMK_POSITION_STATE_CHANGE_SOURCE_LOCAL,
#endif
        };

        int ret = zmk_behavior_invoke_binding(binding, event, true);
        if (ret < 0) {
            return ret;
        }

        ret = zmk_behavior_invoke_binding(binding, event, false);
        if (ret < 0) {
            return ret;
        }
    }

    return 0;
}

static int ip_wheel_keys_handle_event(const struct device *dev, struct input_event *event,
                                      uint32_t param1, uint32_t param2,
                                      struct zmk_input_processor_state *state) {
    const struct ip_wheel_keys_config *cfg = dev->config;

    if (event->type != INPUT_EV_REL) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    const struct zmk_behavior_binding *binding;

    switch (event->code) {
    case INPUT_REL_WHEEL:
        binding = (event->value > 0) ? &cfg->wheel_up : &cfg->wheel_down;
        break;
    case INPUT_REL_HWHEEL:
        binding = (event->value > 0) ? &cfg->hwheel_up : &cfg->hwheel_down;
        break;
    default:
        return ZMK_INPUT_PROC_CONTINUE;
    }

    uint32_t count = (event->value > 0) ? (uint32_t)event->value : (uint32_t)(-event->value);

    if (count > 0) {
        int ret = ip_wheel_keys_tap(cfg, binding, count, state->input_device_index);
        if (ret < 0) {
            return ret;
        }
    }

    /* Consume the event so it is not also reported as a scroll. In a
     * layer-override chain the listener still forwards the (mutated)
     * event afterwards, so zero the value as well. */
    event->value = 0;

    return ZMK_INPUT_PROC_STOP;
}

static struct zmk_input_processor_driver_api ip_wheel_keys_driver_api = {
    .handle_event = ip_wheel_keys_handle_event,
};

static int ip_wheel_keys_init(const struct device *dev) { return 0; }

#define WHEEL_KEYS_EXTRACT_BINDING(inst, prop)                                                     \
    {                                                                                              \
        .behavior_dev = DEVICE_DT_NAME(DT_INST_PHANDLE_BY_IDX(inst, prop, 0)),                     \
        .param1 = COND_CODE_0(DT_INST_PHA_HAS_CELL_AT_IDX(inst, prop, 0, param1), (0),             \
                              (DT_INST_PHA_BY_IDX(inst, prop, 0, param1))),                        \
        .param2 = COND_CODE_0(DT_INST_PHA_HAS_CELL_AT_IDX(inst, prop, 0, param2), (0),             \
                              (DT_INST_PHA_BY_IDX(inst, prop, 0, param2))),                        \
    }

#define IP_WHEEL_KEYS_INST(n)                                                                      \
    static const struct ip_wheel_keys_config ip_wheel_keys_config_##n = {                          \
        .index = n,                                                                                \
        .wheel_up = WHEEL_KEYS_EXTRACT_BINDING(n, wheel_up_binding),                               \
        .wheel_down = WHEEL_KEYS_EXTRACT_BINDING(n, wheel_down_binding),                           \
        .hwheel_up = WHEEL_KEYS_EXTRACT_BINDING(n, hwheel_up_binding),                             \
        .hwheel_down = WHEEL_KEYS_EXTRACT_BINDING(n, hwheel_down_binding),                         \
    };                                                                                             \
    DEVICE_DT_INST_DEFINE(n, &ip_wheel_keys_init, NULL, NULL, &ip_wheel_keys_config_##n,           \
                          POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEFAULT,                        \
                          &ip_wheel_keys_driver_api);

DT_INST_FOREACH_STATUS_OKAY(IP_WHEEL_KEYS_INST)
