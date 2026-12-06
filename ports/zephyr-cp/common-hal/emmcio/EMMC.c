// This file is part of the CircuitPython project: https://circuitpython.org
//
// SPDX-FileCopyrightText: Copyright (c) 2026 Adafruit Industries LLC
//
// SPDX-License-Identifier: MIT

#include "common-hal/emmcio/EMMC.h"
#include "shared-bindings/emmcio/__init__.h"
#include "extmod/vfs.h"
#include "mpconfigboard.h"

#include <string.h>
#include <iobroker/iobroker.h>
#include <zephyr/drivers/disk/sdmmc_stm32.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/storage/disk_access.h>
#include <zephyr/sys/byteorder.h>

#define EMMC_NODE DT_CHOSEN(circuitpython_emmc)
#define DISK_NAME DT_PROP(EMMC_NODE, disk_name)

static const struct device *const disk_dev = DEVICE_DT_GET(EMMC_NODE);
static const struct gpio_dt_spec power = GPIO_DT_SPEC_GET(EMMC_NODE, pwr_gpios);
static const mcu_pin_obj_t *const pins[] = {
    EMMC_CLK_PIN, EMMC_CMD_PIN, EMMC_DAT0_PIN, EMMC_DAT1_PIN, EMMC_DAT2_PIN, EMMC_DAT3_PIN, EMMC_POWER_PIN,
};
static struct {
    const struct device *port;
    gpio_pin_t number;
} claims[ARRAY_SIZE(pins)];
static size_t claimed;
static uint32_t block_count;
static bool writable;

// VM buffers may be unaligned, in flash, or share cache lines with other data.
// Pass private, whole cache lines in DMA-accessible SRAM to the disk driver.
static uint32_t dma_buffer[4 * EMMC_BLOCK_SIZE / sizeof(uint32_t)] __aligned(MAX(32, CONFIG_DCACHE_LINE_SIZE));

static void release_pins(void) {
    while (claimed) {
        claimed--;
        iobroker_gpio_release(claims[claimed].port, claims[claimed].number);
    }
}

static void power_off(void) {
    release_pins();
    // Keep the rail gated after the power pin's claim is released.
    gpio_pin_configure_dt(&power, GPIO_OUTPUT_INACTIVE);
}

void emmcio_reset(void) {
    if (block_count != 0) {
        (void)disk_access_ioctl(DISK_NAME, DISK_IOCTL_CTRL_DEINIT, NULL);
        block_count = 0;
        writable = false;
        power_off();
    }
}

emmcio_construct_result_t common_hal_emmcio_emmc_construct(emmcio_emmc_obj_t *self,
    const mcu_pin_obj_t *clock, const mcu_pin_obj_t *command, const mcu_pin_obj_t *data,
    const mcu_pin_obj_t *reset, const mcu_pin_obj_t *vccq,
    bool high_speed, bool write_enabled, int *detail) {
    self->deinited = true;
    if (block_count != 0) {
        return EMMCIO_ERR_IN_USE;
    }
    if (clock != EMMC_CLK_PIN) {
        *detail = MP_QSTR_clock;
    } else if (command != EMMC_CMD_PIN) {
        *detail = MP_QSTR_command;
    } else if (data != EMMC_DAT0_PIN) {
        *detail = MP_QSTR_data;
    } else if (reset != NULL) {
        *detail = MP_QSTR_reset;
    } else if (vccq != NULL && vccq != EMMC_POWER_PIN) {
        *detail = MP_QSTR_vccq;
    } else {
        *detail = 0;
    }
    if (*detail) {
        return EMMCIO_ERR_PIN_PORT;
    }

    for (; claimed < ARRAY_SIZE(pins); claimed++) {
        if (iobroker_gpio_allocate(pins[claimed]->package_pin, &claims[claimed].port, &claims[claimed].number) < 0) {
            release_pins();
            return EMMCIO_ERR_PIN_IN_USE;
        }
    }

    int ret = disk_access_ioctl(DISK_NAME, DISK_IOCTL_CTRL_INIT, NULL);
    if (ret < 0) {
        power_off();
        *detail = ret;
        return EMMCIO_ERR_INIT;
    }

    uint32_t physical_blocks = 0, block_size = 0;
    ret = disk_access_ioctl(DISK_NAME, DISK_IOCTL_GET_SECTOR_SIZE, &block_size);
    if (ret == 0) {
        ret = disk_access_ioctl(DISK_NAME, DISK_IOCTL_GET_SECTOR_COUNT, &physical_blocks);
    }
    if (ret == 0 && (block_size != EMMC_BLOCK_SIZE || physical_blocks <= EMMC_USER_START_BLOCK)) {
        ret = -EINVAL;
    }
    if (ret == 0) {
        ret = stm32_sdmmc_set_emmc_speed(disk_dev, high_speed, &self->frequency);
    }
    if (ret < 0) {
        (void)disk_access_ioctl(DISK_NAME, DISK_IOCTL_CTRL_DEINIT, NULL);
        power_off();
        *detail = ret;
        return EMMCIO_ERR_INIT;
    }

    uint32_t cid[4];
    stm32_sdmmc_get_card_cid(disk_dev, cid);
    for (size_t i = 0; i < ARRAY_SIZE(cid); i++) {
        sys_put_be32(cid[i], &self->cid[sizeof(uint32_t) * i]);
    }
    block_count = physical_blocks - EMMC_USER_START_BLOCK;
    writable = write_enabled;
    self->write_enabled = write_enabled;
    self->high_speed = high_speed;
    self->deinited = false;
    return EMMCIO_OK;
}

bool common_hal_emmcio_emmc_deinited(emmcio_emmc_obj_t *self) {
    return self->deinited;
}

void common_hal_emmcio_emmc_deinit(emmcio_emmc_obj_t *self) {
    if (!self->deinited) {
        self->deinited = true;
        emmcio_reset();
    }
}

uint32_t common_hal_emmcio_emmc_get_block_count(emmcio_emmc_obj_t *self) {
    return block_count;
}

uint32_t common_hal_emmcio_emmc_get_frequency(emmcio_emmc_obj_t *self) {
    return self->frequency;
}

bool common_hal_emmcio_emmc_get_high_speed(emmcio_emmc_obj_t *self) {
    return self->high_speed;
}

const uint8_t *common_hal_emmcio_emmc_get_cid(emmcio_emmc_obj_t *self) {
    return self->cid;
}

bool common_hal_emmcio_emmc_read_ext_csd(uint8_t *buf) {
    if (!block_count || stm32_sdmmc_read_ext_csd(disk_dev, dma_buffer) < 0) {
        return false;
    }
    memcpy(buf, dma_buffer, EMMC_BLOCK_SIZE);
    return true;
}

bool common_hal_emmcio_emmc_read_status(uint8_t *r1) {
    uint32_t status;
    if (!block_count || stm32_sdmmc_read_card_status(disk_dev, &status) < 0) {
        return false;
    }
    sys_put_be32(status, r1 + 1);
    return true;
}

static bool valid_range(uint32_t start, uint32_t count) {
    return count && start < block_count && count <= block_count - start;
}

bool common_hal_emmcio_emmc_readblocks(uint32_t start, uint8_t *buf, uint32_t count) {
    if (!valid_range(start, count)) {
        return false;
    }
    start += EMMC_USER_START_BLOCK;
    while (count > 0) {
        uint32_t n = MIN(count, sizeof(dma_buffer) / EMMC_BLOCK_SIZE);
        if (disk_access_read(DISK_NAME, (uint8_t *)dma_buffer, start, n) < 0) {
            return false;
        }
        memcpy(buf, dma_buffer, n * EMMC_BLOCK_SIZE);
        buf += n * EMMC_BLOCK_SIZE;
        start += n;
        count -= n;
    }
    return true;
}

bool common_hal_emmcio_emmc_writeblocks(uint32_t start, const uint8_t *buf, uint32_t count) {
    if (!writable || !valid_range(start, count)) {
        return false;
    }
    start += EMMC_USER_START_BLOCK;
    while (count > 0) {
        uint32_t n = MIN(count, sizeof(dma_buffer) / EMMC_BLOCK_SIZE);
        memcpy(dma_buffer, buf, n * EMMC_BLOCK_SIZE);
        if (disk_access_write(DISK_NAME, (const uint8_t *)dma_buffer, start, n) < 0) {
            return false;
        }
        buf += n * EMMC_BLOCK_SIZE;
        start += n;
        count -= n;
    }
    return true;
}

bool common_hal_emmcio_emmc_ioctl(uint32_t op, uint32_t arg, uint32_t *out_value) {
    *out_value = 0;
    switch (op) {
        case MP_BLOCKDEV_IOCTL_INIT:
            *out_value = block_count ? 0 : 1;
            return true;
        case MP_BLOCKDEV_IOCTL_DEINIT:
        case MP_BLOCKDEV_IOCTL_BLOCK_ERASE:
            return true;
        case MP_BLOCKDEV_IOCTL_SYNC:
            *out_value = disk_access_ioctl(DISK_NAME, DISK_IOCTL_CTRL_SYNC, NULL) != 0;
            return true;
        case MP_BLOCKDEV_IOCTL_BLOCK_COUNT:
            *out_value = block_count;
            return true;
        case MP_BLOCKDEV_IOCTL_BLOCK_SIZE:
            *out_value = EMMC_BLOCK_SIZE;
            return true;
        default:
            return false;
    }
}
