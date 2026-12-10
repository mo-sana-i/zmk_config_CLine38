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
 * What this processor does (v3):
 *
 * It sits in a layer-gated override chain of the trackball listener
 * (Number layer) and converts ball rolls into key taps along three
 * axes:
 *
 *   - vertical axis (up / down)             -> volume up / down
 *   - diagonal axis (down-right / up-left)  -> brightness up / down
 *   - diagonal axis (down-left / up-right)  -> zoom in / out
 *
 * v1 consumed REL_WHEEL / REL_HWHEEL events produced by an upstream
 * xy-to-scroll mapper, which can only express two orthogonal axes.
 * Three axes cannot be represented in wheel space, so since v2 this
 * processor consumes the raw REL_X / REL_Y motion directly and
 * projects the accumulated roll onto the three axes itself.
 *
 * Coordinate frame and sign derivation:
 *
 * The processor sees events after the chain's leading Y-invert
 * transform. The frame used below is: +Y = physical up roll,
 * +X = physical right roll.
 *
 * - Y: v1's chain applied the same Y-invert before the mapper, and a
 *   positive post-invert REL_Y became a positive REL_WHEEL, which
 *   fired volume-up. So the REL_Y value seen here is used as-is:
 *   positive = up roll = +Y.
 * - X: in v1, brightness-up was a positive REL_HWHEEL *after* the
 *   scroll chain's X-invert, i.e. brightness-up fired when the raw
 *   REL_X delivered to the mapper was negative. The brightness axis
 *   below has its positive direction down-right, whose X component is
 *   +X (right). For the same physical roll to keep meaning
 *   brightness-up, physical right must correspond to raw REL_X
 *   negative -- the same conclusion as the main cursor chain, which
 *   needs its own X-invert for the cursor to track the ball. So the
 *   REL_X value is negated here: dx = -value.
 *
 * Axes: the six roll directions are an even split of the circle,
 * 60 degrees apart, measured clockwise from straight up (a direction
 * at angle t in this notation is the unit vector (sin t, cos t) in
 * the frame above):
 *
 *   -    0 deg up         / 180 deg down     -> volume up / down
 *   -  120 deg down-right / 300 deg up-left  -> brightness up / down
 *   -  240 deg down-left  /  60 deg up-right -> zoom in / out
 *
 * (v2 used the 45-degree X/Y diagonals as the axis lines instead,
 * which put the two sideways directions at uneven distances from
 * their neighbours.) Unit vectors and projections:
 *
 *   - volume:     (0, +1)              proj = acc_y
 *   - brightness: (+sqrt(3)/2, -1/2)   proj = sqrt(3)/2 * acc_x - 1/2 * acc_y
 *   - zoom:       (-sqrt(3)/2, -1/2)   proj = -sqrt(3)/2 * acc_x - 1/2 * acc_y
 *
 * Judgment: only the axis with the largest absolute projection may
 * emit taps, and only when it clearly wins -- its magnitude must
 * reach the tap threshold AND be at least
 * WHEEL_KEYS_DOMINANCE_MARGIN_NUM / WHEEL_KEYS_DOMINANCE_MARGIN_DEN
 * (1.2x) times the runner-up axis's magnitude. Otherwise the roll
 * is judged "neither": nothing fires and nothing is discarded,
 * accumulation simply continues within the gesture, so a roll whose
 * direction becomes clearer can still fire; a roll that stays
 * ambiguous fires nothing (a pure sideways roll, for example, sits
 * exactly on the brightness/zoom boundary). Leftovers die with the
 * gesture, as before.
 *
 * On emission, the accumulators are rebuilt from the winning axis's
 * residual alone: the emitted whole steps are consumed, the sub-step
 * remainder carries over along the same axis, and whatever had
 * accumulated along the other two axes is discarded, so diagonal
 * drift or cross-axis jitter can never fire them.
 *
 * Rate: one tap per 32 sensor counts of projection on the winning
 * axis for volume and brightness, and per 48 counts for zoom (one
 * browser zoom notch is a bigger change than one volume or
 * brightness step, so zoom steps more coarsely; each axis's
 * threshold is a separate constant below). v1 fired per 16 net
 * counts: 1/8 scroll scaler with a threshold of 2 post-scaler
 * units; the user asked for half that rate. The remainder carries
 * over within a gesture, so the total number of taps stays
 * proportional to the total roll amount.
 *
 * Why the taps are deferred to a work item:
 *
 * Input processor handlers run in the Zephyr input subsystem thread,
 * whose stack is only CONFIG_INPUT_THREAD_STACK_SIZE (512 bytes by
 * default). Calling zmk_behavior_invoke_binding() inline from here --
 * which for &kp raises zmk_keycode_state_changed and synchronously
 * fans out through the event manager into the HID/endpoints send
 * path -- overruns that stack (see zmkfirmware/zmk#3212: invoking a
 * behavior from an input processor needs ~860 bytes of stack). The
 * overrun corrupts the input thread, after which the pointing device
 * stops being processed entirely while the rest of the keyboard keeps
 * working. The first version of this driver did exactly that (press +
 * release invokes in a loop, inline), which is why the trackball died
 * after the Number layer was used.
 *
 * So handle_event() below only does cheap integer accumulation and
 * submits a work item; the work handler performs the actual behavior
 * invocations from the system workqueue. This mirrors how cormoran's
 * runtime input processor defers its side effects (e.g. temp-layer
 * activation) to k_work_delayable handlers instead of doing them in
 * the input callback.
 */

/* Accumulators are fixed point: sensor counts scaled by this factor,
 * so diagonal residuals (which involve sqrt(3)/2 and 1/2 components)
 * can be carried without floating point. */
#define WHEEL_KEYS_ACC_SCALE 1024

/* Axis unit-vector components in fixed point with the accumulator
 * scale: 1024 * sqrt(3)/2 = 886.8..., approximated as 887; the 1/2
 * component is exactly 512. */
#define WHEEL_KEYS_SQRT3_2_FP 887
#define WHEEL_KEYS_HALF_FP 512

/* Sensor counts of projection on the winning axis per key tap,
 * per axis: volume and brightness step at 32 counts per tap, zoom
 * at 48 (one browser zoom notch is a bigger change than one volume
 * or brightness step). Each constant is a one-line tune for that
 * axis's rate. */
#define WHEEL_KEYS_TAP_THRESHOLD_VOLUME_COUNTS 32
#define WHEEL_KEYS_TAP_THRESHOLD_BRIGHTNESS_COUNTS 32
#define WHEEL_KEYS_TAP_THRESHOLD_ZOOM_COUNTS 48
#define WHEEL_KEYS_TAP_THRESHOLD_VOLUME_FP                                                 \
    (WHEEL_KEYS_TAP_THRESHOLD_VOLUME_COUNTS * WHEEL_KEYS_ACC_SCALE)
#define WHEEL_KEYS_TAP_THRESHOLD_BRIGHTNESS_FP                                             \
    (WHEEL_KEYS_TAP_THRESHOLD_BRIGHTNESS_COUNTS * WHEEL_KEYS_ACC_SCALE)
#define WHEEL_KEYS_TAP_THRESHOLD_ZOOM_FP                                                   \
    (WHEEL_KEYS_TAP_THRESHOLD_ZOOM_COUNTS * WHEEL_KEYS_ACC_SCALE)

/* Dominance margin for the "neither" judgment: the winning axis's
 * |projection| must be at least NUM/DEN (6/5 = 1.2x) times the
 * runner-up axis's, otherwise nothing fires and nothing is
 * discarded. This pair of numbers is the one-line tune for how
 * decisive a roll must be before it counts as any direction. */
#define WHEEL_KEYS_DOMINANCE_MARGIN_NUM 6
#define WHEEL_KEYS_DOMINANCE_MARGIN_DEN 5

/* If no motion event arrives for this long, the next event starts a
 * new gesture: the accumulators are reset so leftovers from a
 * previous roll never leak into the next one. */
#define WHEEL_KEYS_GESTURE_IDLE_MS 250

/* Upper bound on queued taps per binding, so a runaway roll can never
 * enqueue unbounded work. */
#define WHEEL_KEYS_MAX_PENDING_TAPS 24

enum wheel_keys_axis {
    WHEEL_KEYS_AXIS_VOLUME = 0,
    WHEEL_KEYS_AXIS_BRIGHTNESS = 1,
    WHEEL_KEYS_AXIS_ZOOM = 2,
};

struct ip_wheel_keys_config {
    uint8_t index;
    /* DT property names predate v2: wheel-* is the vertical (volume)
     * axis, hwheel-* is the diagonal brightness axis. */
    struct zmk_behavior_binding wheel_up;
    struct zmk_behavior_binding wheel_down;
    struct zmk_behavior_binding hwheel_up;
    struct zmk_behavior_binding hwheel_down;
    struct zmk_behavior_binding zoom_in;
    struct zmk_behavior_binding zoom_out;
};

struct ip_wheel_keys_data {
    const struct device *dev;
    struct k_work_delayable tap_work;
    struct k_spinlock lock;

    uint8_t input_device_index;

    /* Gesture accumulation, fixed point (counts * WHEEL_KEYS_ACC_SCALE)
     * in the frame documented above: +X = right roll, +Y = up roll. */
    int32_t acc_x;
    int32_t acc_y;
    int64_t last_event_ms;

    /* Pending tap counts: produced in the input callback, drained by
     * the work handler. */
    uint8_t pending_wheel_up;
    uint8_t pending_wheel_down;
    uint8_t pending_hwheel_up;
    uint8_t pending_hwheel_down;
    uint8_t pending_zoom_in;
    uint8_t pending_zoom_out;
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
        } else if (data->pending_zoom_in > 0) {
            data->pending_zoom_in--;
            binding = &cfg->zoom_in;
        } else if (data->pending_zoom_out > 0) {
            data->pending_zoom_out--;
            binding = &cfg->zoom_out;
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

static int32_t ip_wheel_keys_abs32(int32_t v) { return (v >= 0) ? v : -v; }

/* Tap threshold (fixed-point counts of projection per tap) for an
 * axis. The dominance judgment compares raw projection magnitudes
 * and does not involve these; they only set how much roll on the
 * winning axis makes one tap, and how the remainder carries. */
static int32_t ip_wheel_keys_threshold_fp(enum wheel_keys_axis axis) {
    switch (axis) {
    case WHEEL_KEYS_AXIS_BRIGHTNESS:
        return WHEEL_KEYS_TAP_THRESHOLD_BRIGHTNESS_FP;
    case WHEEL_KEYS_AXIS_ZOOM:
        return WHEEL_KEYS_TAP_THRESHOLD_ZOOM_FP;
    case WHEEL_KEYS_AXIS_VOLUME:
    default:
        return WHEEL_KEYS_TAP_THRESHOLD_VOLUME_FP;
    }
}

static int ip_wheel_keys_handle_event(const struct device *dev, struct input_event *event,
                                      uint32_t param1, uint32_t param2,
                                      struct zmk_input_processor_state *state) {
    struct ip_wheel_keys_data *data = dev->data;

    if (event->type != INPUT_EV_REL) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    bool is_x = (event->code == INPUT_REL_X);
    bool is_y = (event->code == INPUT_REL_Y);

    if (!is_x && !is_y) {
        /* Not an event this processor converts: pass it through
         * completely untouched. */
        return ZMK_INPUT_PROC_CONTINUE;
    }

    /* From here on the event is always consumed: on this layer the
     * ball must produce neither cursor motion nor scroll. Fail-safe
     * rule for everything below: this handler only does bounded
     * integer math, never invokes behaviors, never returns an error,
     * so it can never block or wedge the input stream. */

    data->input_device_index = state->input_device_index;

    int64_t now = k_uptime_get();
    bool taps_queued = false;

    k_spinlock_key_t key = k_spin_lock(&data->lock);

    if (data->last_event_ms == 0 || (now - data->last_event_ms) > WHEEL_KEYS_GESTURE_IDLE_MS) {
        /* New gesture: drop leftovers from the previous roll. */
        data->acc_x = 0;
        data->acc_y = 0;
    }
    data->last_event_ms = now;

    if (is_x) {
        /* Raw REL_X is negated: physical right is raw negative on
         * this device (see the frame derivation at the top). */
        data->acc_x -= event->value * WHEEL_KEYS_ACC_SCALE;
    } else {
        /* REL_Y arrives already Y-inverted by the chain transform;
         * positive is an up roll. */
        data->acc_y += event->value * WHEEL_KEYS_ACC_SCALE;
    }

    /* Projections of the accumulated roll onto the three axes, in
     * fixed-point counts (unit vectors per the table at the top). */
    int32_t proj_vol = data->acc_y;
    int32_t proj_bri = (int32_t)(((int64_t)data->acc_x * WHEEL_KEYS_SQRT3_2_FP -
                                  (int64_t)data->acc_y * WHEEL_KEYS_HALF_FP) /
                                 WHEEL_KEYS_ACC_SCALE);
    int32_t proj_zoom = (int32_t)((-(int64_t)data->acc_x * WHEEL_KEYS_SQRT3_2_FP -
                                   (int64_t)data->acc_y * WHEEL_KEYS_HALF_FP) /
                                  WHEEL_KEYS_ACC_SCALE);

    int32_t mag_vol = ip_wheel_keys_abs32(proj_vol);
    int32_t mag_bri = ip_wheel_keys_abs32(proj_bri);
    int32_t mag_zoom = ip_wheel_keys_abs32(proj_zoom);

    /* Dominant-axis decision, evaluated on the accumulated gesture
     * totals rather than per event: find the axis with the largest
     * projected magnitude (the winner) and the second largest (the
     * runner-up, needed for the dominance margin below). */
    enum wheel_keys_axis axis = WHEEL_KEYS_AXIS_VOLUME;
    int32_t proj = proj_vol;
    int32_t mag = mag_vol;
    int32_t runner_up = (mag_bri > mag_zoom) ? mag_bri : mag_zoom;

    if (mag_bri > mag) {
        axis = WHEEL_KEYS_AXIS_BRIGHTNESS;
        proj = proj_bri;
        mag = mag_bri;
        runner_up = (mag_vol > mag_zoom) ? mag_vol : mag_zoom;
    }
    if (mag_zoom > mag) {
        axis = WHEEL_KEYS_AXIS_ZOOM;
        proj = proj_zoom;
        mag = mag_zoom;
        runner_up = (mag_vol > mag_bri) ? mag_vol : mag_bri;
    }

    /* "Neither" judgment: the winner must also dominate the
     * runner-up by the margin (winner * DEN >= runner-up * NUM,
     * i.e. winner >= 1.2x runner-up). If the margin is not met,
     * nothing fires and the accumulators are left exactly as they
     * are, so the gesture can still resolve on later events. */
    bool dominant = (int64_t)mag * WHEEL_KEYS_DOMINANCE_MARGIN_DEN >=
                    (int64_t)runner_up * WHEEL_KEYS_DOMINANCE_MARGIN_NUM;

    int32_t threshold_fp = ip_wheel_keys_threshold_fp(axis);

    if (mag >= threshold_fp && dominant) {
        /* Signed step count: C division truncates toward zero, so
         * |steps| = floor(|proj| / threshold) and the sign follows
         * the projection. */
        int32_t steps = proj / threshold_fp;
        int32_t residual = proj - (steps * threshold_fp);

        /* Rebuild the accumulators from the winning axis's residual
         * alone, along that axis's unit vector: the emitted whole
         * steps are consumed, the sub-step remainder carries over
         * along the same axis, and whatever had accumulated along
         * the other two axes is discarded, so diagonal drift or
         * cross-axis jitter can never fire them. */
        int32_t res_x = (int32_t)((int64_t)residual * WHEEL_KEYS_SQRT3_2_FP /
                                  WHEEL_KEYS_ACC_SCALE);
        int32_t res_y = (int32_t)((int64_t)residual * WHEEL_KEYS_HALF_FP /
                                  WHEEL_KEYS_ACC_SCALE);

        switch (axis) {
        case WHEEL_KEYS_AXIS_VOLUME:
            data->acc_x = 0;
            data->acc_y = residual;
            break;
        case WHEEL_KEYS_AXIS_BRIGHTNESS:
            /* Unit vector (+sqrt(3)/2, -1/2). */
            data->acc_x = res_x;
            data->acc_y = -res_y;
            break;
        case WHEEL_KEYS_AXIS_ZOOM:
            /* Unit vector (-sqrt(3)/2, -1/2). */
            data->acc_x = -res_x;
            data->acc_y = -res_y;
            break;
        }

        uint8_t *pending = NULL;
        switch (axis) {
        case WHEEL_KEYS_AXIS_VOLUME:
            pending = (steps > 0) ? &data->pending_wheel_up : &data->pending_wheel_down;
            break;
        case WHEEL_KEYS_AXIS_BRIGHTNESS:
            pending = (steps > 0) ? &data->pending_hwheel_up : &data->pending_hwheel_down;
            break;
        case WHEEL_KEYS_AXIS_ZOOM:
            pending = (steps > 0) ? &data->pending_zoom_in : &data->pending_zoom_out;
            break;
        }

        taps_queued = ip_wheel_keys_queue_taps(pending, (steps > 0) ? steps : -steps);
    }

    k_spin_unlock(&data->lock, key);

    if (taps_queued) {
        /* Delayable work + reschedule: safe even if the handler is
         * currently running; the taps are then drained by the next
         * execution. */
        k_work_reschedule(&data->tap_work, K_NO_WAIT);
    }

    /* Consume the event so it is not also reported as cursor motion.
     * In a layer-override chain the listener still runs its
     * accumulation step on the (mutated) event afterwards, so zero
     * the value as well. */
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
        .zoom_in = WHEEL_KEYS_EXTRACT_BINDING(n, zoom_in_binding),                                 \
        .zoom_out = WHEEL_KEYS_EXTRACT_BINDING(n, zoom_out_binding),                               \
    };                                                                                             \
    static struct ip_wheel_keys_data ip_wheel_keys_data_##n = {};                                  \
    DEVICE_DT_INST_DEFINE(n, &ip_wheel_keys_init, NULL, &ip_wheel_keys_data_##n,                   \
                          &ip_wheel_keys_config_##n, POST_KERNEL,                                  \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &ip_wheel_keys_driver_api);

DT_INST_FOREACH_STATUS_OKAY(IP_WHEEL_KEYS_INST)
