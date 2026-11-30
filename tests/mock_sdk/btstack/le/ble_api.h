/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Host unit-test mock BLE API definitions (used only by `make test`).
 */
#ifndef __MOCK_BTSTACK_BLE_API_H__
#define __MOCK_BTSTACK_BLE_API_H__
#include <stdint.h>
#define ATT_OP_AUTO_READ_CCC 1U
#define BLE_CMD_RET_SUCESS   0
typedef int ble_cmd_ret_e;
int ble_op_att_get_remain(int *remain);
int ble_op_att_send_data(uint16_t handle, uint8_t *data, uint16_t len, uint8_t att_op_type);
int ble_op_conn_param_request(uint16_t handle, void *param);
#endif
