/*
 * Copyright (c) 2026 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 */

#define DT_DRV_COMPAT zmk_input_processor_wheel_keys

#include <zephyr/dt-bindings/input/input-event-codes.h>

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/spinlock.h>
#include <drivers/input_processor.h>

#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#include <zmk/behavior.h>
#include <zmk/virtual_key_position.h>
#include <zmk/events/position_state_changed.h>

/*
 * Why the taps are deferred to a work item:
 *
 * Input processor handlers run in the Zephyr input subsystem thread,
 * whose stack is only CONFIG_INPUT_THREAD_STACK_SIZE (512 bytes by
 * default). Calling zmk_behavior_invoke_binding() inline from here --
 * which for &kp raises zmk_keycode_state_changed and synchronously fans
 * out through the event manager into the HID/endpoints send path --
 * overruns that stack (see zmkfirmware/zmk#3212: invoking a behavior
 * from an input processor needs ~860 bytes of stack). The overrun
 * corrupts the input thread, after which the pointing device stops
 * being processed entirely while the rest of the keyboard keeps
 * working. The previous version of this driver did exactly that (press
 * + release invokes in a loop, inline), which is why the trackball
 * died after the Number layer was used.
 *
 * So handle_event() below only does cheap integer accumulation and
 * submits a work item; the work handler performs the actual behavior
 * invocations from the system workqueue. This mirrors how cormoran's
 * runtime input processor defers its side effects (e.g. temp-layer
 * activation) to k_work_delayable handlers instead of doing them in
 * the input callback.
 */

/* Post-scaler wheel units that must accumulate on the dominant axis
 * before one key tap is emitted. Sub-threshold jitter never fires, and
 * the remainder carries over within a gesture, so the total number of
 * taps stays proportional to the total roll amount. */
#define WHEEL_KEYS_TAP_THRESHOLD 2

/* If no wheel event arrives for this long, the next event starts a
 * new gesture: the accumulators are reset so leftovers from a previous
 * roll never leak into the next one. */
#define WHEEL_KEYS_GESTURE_IDLE_MS 250

/* Upper bound on queued taps per binding, so a runaway roll can never
 * enqueue unbounded work. */
#define WHEEL_KEYS_MAX_PENDING_TAPS 24

struct ip_wheel_keys_config {
    uint8_t index;
    struct zmk_behavior_binding wheel_up;
    struct zmk_behavior_binding wheel_down;
    struct zmk_behavior_binding hwheel_up;
    struct zmk_behavior_binding hwheel_down;
};

struct ip_wheel_keys_data {
    const struct device *dev;
    struct k_work_delayable tap_work;
    struct k_spinlock lock;

    uint8_t input_device_index;

    /* Gesture accumulation (wheel units, post-scaler). */
    int32_t acc_wheel;
    int32_t acc_hwheel;
    int64_t last_event_ms;

    /* Pending tap counts: produced in the input callback, drained by
     * the work handler. */
    uint8_t pending_wheel_up;
    uint8_t pending_wheel_down;
    uint8_t pending_hwheel_up;
    uint8_t pending_hwheel_down;
};

static void ip_wheel_keys_invoke_tap(const struct ip_wheel_keys_config *cfg,
                                     const struct zmk_behavior_binding *binding,
                                     uint8_t input_device_index) {
    struct zmk_behavior_binding_event event = {
        .position = ZMK_VIRTUAL_KEY_POSITION_BEHAVIOR_INPUT_PROCESSOR(input_device_index,
                                                                       cfg->index),
        .timestamp = k_uptime_get(),
#if IS_ENABLED(CONFIG_ZMK_SPLIT)
        .source = ZMK_POSITION_STATE_CHANGE_SOURCE_LOCAL,
#endif
    };

    /* Errors are logged and swallowed on purpose: a failed tap must
     * never affect the input event stream. */
    int ret = zmk_behavior_invoke_binding(binding, event, true);
    if (ret < 0) {
        LOG_WRN("wheel-keys: press invoke failed (%d)", ret);
    }

    ret = zmk_behavior_invoke_binding(binding, event, false);
    if (ret < 0) {
        LOG_WRN("wheel-keys: release invoke failed (%d)", ret);
    }
}

static void ip_wheel_keys_tap_work_handler(struct k_work *work) {
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    struct ip_wheel_keys_data *data = CONTAINER_OF(dwork, struct ip_wheel_keys_data, tap_work);
    const struct ip_wheel_keys_config *cfg = data->dev->config;

    for (;;) {
        const struct zmk_behavior_binding *binding = NULL;

        k_spinlock_key_t key = k_spin_lock(&data->lock);
        if (data->pending_wheel_up > 0) {
            data->pending_wheel_up--;
            binding = &cfg->wheel_up;
        } else if (data->pending_wheel_down > 0) {
            data->pending_wheel_down--;
            binding = &cfg->wheel_down;
        } else if (data->pending_hwheel_up > 0) {
            data->pending_hwheel_up--;
            binding = &cfg->hwheel_up;
        } else if (data->pending_hwheel_down > 0) {
            data->pending_hwheel_down--;
            binding = &cfg->hwheel_down;
        }
        k_spin_unlock(&data->lock, key);

        if (binding == NULL) {
            return;
        }

        ip_wheel_keys_invoke_tap(cfg, binding, data->input_device_index);
    }
}

/* Add `count` taps to a pending counter, saturating at the cap.
 * Must be called with data->lock held. Returns true if at least one
 * tap is pending afterwards. */
static bool ip_wheel_keys_queue_taps(uint8_t *pending, int32_t count) {
    if (count <= 0) {
        return false;
    }

    uint32_t total = (uint32_t)*pending + (uint32_t)count;
    *pending = (total > WHEEL_KEYS_MAX_PENDING_TAPS) ? WHEEL_KEYS_MAX_PENDING_TAPS
                                                     : (uint8_t)total;
    return true;
}

static int ip_wheel_keys_handle_event(const struct device *dev, struct input_event *event,
                                      uint32_t param1, uint32_t param2,
                                      struct zmk_input_processor_state *state) {
    struct ip_wheel_keys_data *data = dev->data;

    if (event->type != INPUT_EV_REL) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    bool is_wheel = (event->code == INPUT_REL_WHEEL);
    bool is_hwheel = (event->code == INPUT_REL_HWHEEL);

    if (!is_wheel && !is_hwheel) {
        /* Not an event this processor converts: pass it through
         * completely untouched. */
        return ZMK_INPUT_PROC_CONTINUE;
    }

    /* From here on the event is always consumed: on this layer the
     * ball must produce neither scroll nor cursor motion. Fail-safe
     * rule for everything below: this handler only does bounded
     * integer math, never invokes behaviors, never returns an error,
     * so it can never block or wedge the input stream. */

    data->input_device_index = state->input_device_index;

    int64_t now = k_uptime_get();
    bool taps_queued = false;

    k_spinlock_key_t key = k_spin_lock(&data->lock);

    if (data->last_event_ms == 0 || (now - data->last_event_ms) > WHEEL_KEYS_GESTURE_IDLE_MS) {
        /* New gesture: drop leftovers from the previous roll. */
        data->acc_wheel = 0;
        data->acc_hwheel = 0;
    }
    data->last_event_ms = now;

    if (is_wheel) {
        data->acc_wheel += event->value;
    } else {
        data->acc_hwheel += event->value;
    }

    /* Dominant-axis decision, evaluated on the accumulated gesture
     * totals rather than per event: only the axis with the larger
     * accumulated magnitude may emit taps. Emitting consumes whole
     * threshold multiples from that axis (the remainder carries over,
     * keeping the tap count proportional to the roll amount) and
     * discards whatever the other axis had accumulated, so diagonal
     * motion or jitter on the cross axis can never fire it. */
    int32_t acc_w = data->acc_wheel;
    int32_t acc_h = data->acc_hwheel;
    int32_t mag_w = (acc_w >= 0) ? acc_w : -acc_w;
    int32_t mag_h = (acc_h >= 0) ? acc_h : -acc_h;

    if (mag_w >= WHEEL_KEYS_TAP_THRESHOLD || mag_h >= WHEEL_KEYS_TAP_THRESHOLD) {
        if (mag_w >= mag_h) {
            int32_t steps = acc_w / WHEEL_KEYS_TAP_THRESHOLD;
            data->acc_wheel = acc_w - (steps * WHEEL_KEYS_TAP_THRESHOLD);
            data->acc_hwheel = 0;
            taps_queued = ip_wheel_keys_queue_taps(
                (steps > 0) ? &data->pending_wheel_up : &data->pending_wheel_down,
                (steps > 0) ? steps : -steps);
        } else {
            int32_t steps = acc_h / WHEEL_KEYS_TAP_THRESHOLD;
            data->acc_hwheel = acc_h - (steps * WHEEL_KEYS_TAP_THRESHOLD);
            data->acc_wheel = 0;
            taps_queued = ip_wheel_keys_queue_taps(
                (steps > 0) ? &data->pending_hwheel_up : &data->pending_hwheel_down,
                (steps > 0) ? steps : -steps);
        }
    }

    k_spin_unlock(&data->lock, key);

    if (taps_queued) {
        /* Delayable work + reschedule: safe even if the handler is
         * currently running; the taps are then drained by the next
         * execution. */
        k_work_reschedule(&data->tap_work, K_NO_WAIT);
    }

    /* Consume the event so it is not also reported as a scroll. In a
     * layer-override chain the listener still runs its accumulation
     * step on the (mutated) event afterwards, so zero the value as
     * well. */
    event->value = 0;

    return ZMK_INPUT_PROC_STOP;
}

static struct zmk_input_processor_driver_api ip_wheel_keys_driver_api = {
    .handle_event = ip_wheel_keys_handle_event,
};

static int ip_wheel_keys_init(const struct device *dev) {
    struct ip_wheel_keys_data *data = dev->data;

    data->dev = dev;
    k_work_init_delayable(&data->tap_work, ip_wheel_keys_tap_work_handler);

    return 0;
}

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
    static struct ip_wheel_keys_data ip_wheel_keys_data_##n = {};                                  \
    DEVICE_DT_INST_DEFINE(n, &ip_wheel_keys_init, NULL, &ip_wheel_keys_data_##n,                   \
                          &ip_wheel_keys_config_##n, POST_KERNEL,                                  \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &ip_wheel_keys_driver_api);

DT_INST_FOREACH_STATUS_OKAY(IP_WHEEL_KEYS_INST)
