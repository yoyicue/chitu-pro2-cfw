/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Host unit-test mock BLE LE user parameter types (used only by `make test`).
 */
#ifndef __MOCK_BTSTACK_LE_USER_H__
#define __MOCK_BTSTACK_LE_USER_H__
#include <stdint.h>
struct conn_update_param_t {
    uint16_t interval_min;
    uint16_t interval_max;
    uint16_t latency;
    uint16_t timeout;
};
#endif
