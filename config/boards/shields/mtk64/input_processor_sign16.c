/*
 * Copyright (c) 2026 The ZMK Contributors
 * SPDX-License-Identifier: MIT
 *
 * badjeff/zmk-input-processor-xyz の &zip_zxy は X/Y を (val & 0xFFFF) のまま
 * input_report するため、負の移動量が 65535 などの正の値になって届く。
 * カーソルは HID 送信時の int16 切り詰めで偶然正しく動くが、後段の
 * scaler / scroll mapper / AML は大きな正の値として扱ってしまう。
 * &zip_zxy の直後に置いて、REL_X / REL_Y を int16 として符号拡張し直す。
 */

#define DT_DRV_COMPAT zmk_input_processor_sign16

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <drivers/input_processor.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>

static int sign16_handle_event(const struct device *dev, struct input_event *event,
                               uint32_t param1, uint32_t param2,
                               struct zmk_input_processor_state *state) {
    ARG_UNUSED(dev);
    ARG_UNUSED(param1);
    ARG_UNUSED(param2);
    ARG_UNUSED(state);

    if (event->type == INPUT_EV_REL &&
        (event->code == INPUT_REL_X || event->code == INPUT_REL_Y)) {
        event->value = (int16_t)(uint16_t)event->value;
    }

    return ZMK_INPUT_PROC_CONTINUE;
}

static const struct zmk_input_processor_driver_api sign16_driver_api = {
    .handle_event = sign16_handle_event,
};

#define SIGN16_INST(n)                                                                             \
    DEVICE_DT_INST_DEFINE(n, NULL, NULL, NULL, NULL, POST_KERNEL,                                  \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &sign16_driver_api);

DT_INST_FOREACH_STATUS_OKAY(SIGN16_INST)
