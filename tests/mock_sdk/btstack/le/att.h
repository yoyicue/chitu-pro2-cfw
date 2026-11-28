/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Host unit-test mock BLE ATT definitions (used only by `make test`).
 */
#ifndef __MOCK_BTSTACK_ATT_H__
#define __MOCK_BTSTACK_ATT_H__
#include <stdint.h>
void     att_ccc_config_init(void);
void     att_set_ccc_config(uint16_t handle, uint16_t cfg);
uint16_t att_get_ccc_config(uint16_t handle);
#endif
