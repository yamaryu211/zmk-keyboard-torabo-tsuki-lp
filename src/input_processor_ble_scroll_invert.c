// SPDX-License-Identifier: MIT

#define DT_DRV_COMPAT zmk_input_processor_ble_scroll_invert

#include <drivers/input_processor.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>
#include <zmk/endpoints.h>

static int invert_scroll(const struct device *dev, struct input_event *event,
                         uint32_t param1, uint32_t param2,
                         struct zmk_input_processor_state *state) {
    const int *profile_index = dev->config;
    const struct zmk_endpoint_instance endpoint = zmk_endpoint_get_selected();

    if (endpoint.transport == ZMK_TRANSPORT_BLE && endpoint.ble.profile_index == *profile_index &&
        event->type == INPUT_EV_REL &&
        (event->code == INPUT_REL_WHEEL || event->code == INPUT_REL_HWHEEL)) {
        event->value = -event->value;
    }
    return ZMK_INPUT_PROC_CONTINUE;
}

static const struct zmk_input_processor_driver_api api = {
    .handle_event = invert_scroll,
};

#define DEFINE_PROCESSOR(n)                                                                        \
    static const int profile_index_##n = DT_INST_PROP(n, profile_index);                           \
    DEVICE_DT_INST_DEFINE(n, NULL, NULL, NULL, &profile_index_##n, POST_KERNEL,                    \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &api);

DT_INST_FOREACH_STATUS_OKAY(DEFINE_PROCESSOR)
