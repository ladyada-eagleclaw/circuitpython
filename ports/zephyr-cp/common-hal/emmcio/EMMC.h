// This file is part of the CircuitPython project: https://circuitpython.org
//
// SPDX-FileCopyrightText: Copyright (c) 2026 Adafruit Industries LLC
//
// SPDX-License-Identifier: MIT

#pragma once

#include "common-hal/microcontroller/Pin.h"
#include "shared-bindings/emmcio/EMMC.h"

typedef struct {
    mp_obj_base_t base;
    bool deinited;
    bool write_enabled;
    bool high_speed;
    uint32_t frequency;
    uint8_t cid[16];
} emmcio_emmc_obj_t;

emmcio_construct_result_t common_hal_emmcio_emmc_construct(emmcio_emmc_obj_t *self,
    const mcu_pin_obj_t *clock, const mcu_pin_obj_t *command, const mcu_pin_obj_t *data,
    const mcu_pin_obj_t *reset, const mcu_pin_obj_t *vccq,
    bool high_speed, bool write_enabled, int *detail);
void common_hal_emmcio_emmc_deinit(emmcio_emmc_obj_t *self);
bool common_hal_emmcio_emmc_deinited(emmcio_emmc_obj_t *self);

bool common_hal_emmcio_emmc_readblocks(uint32_t block_addr, uint8_t *buf, uint32_t count);

bool common_hal_emmcio_emmc_writeblocks(uint32_t block_addr, const uint8_t *buf, uint32_t count);

bool common_hal_emmcio_emmc_ioctl(uint32_t op, uint32_t arg, uint32_t *out_value);

bool common_hal_emmcio_emmc_read_ext_csd(uint8_t *buf);

bool common_hal_emmcio_emmc_read_status(uint8_t *r1_out);

uint32_t common_hal_emmcio_emmc_get_block_count(emmcio_emmc_obj_t *self);
uint32_t common_hal_emmcio_emmc_get_frequency(emmcio_emmc_obj_t *self);
bool common_hal_emmcio_emmc_get_high_speed(emmcio_emmc_obj_t *self);
const uint8_t *common_hal_emmcio_emmc_get_cid(emmcio_emmc_obj_t *self);
