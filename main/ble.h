/*
 * This file is part of the WiCAN project.
 *
 * Copyright (C) 2022  Meatpi Electronics.
 * Written by Ali Slim <ali@meatpi.com>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#ifndef __BLE_H__
#define __BLE_H__

#include <stddef.h>

void ble_init(QueueHandle_t *xTXp_Queue, QueueHandle_t *xRXp_Queue, uint8_t connected_led, int passkey, uint8_t* uid);
bool ble_connected(void);
void ble_send(uint8_t* buf, uint8_t buf_len);
bool ble_tx_ready(void);
void ble_disable(void);
void ble_enable(void);
// Asks for the connected phone's link RSSI; the answer goes to
// autolock_note_rssi(). Does nothing when no phone is connected.
void ble_read_rssi(void);
// "XTP:<adv dBm>,<default dBm>,<link dBm>" (-128 = no link), for ATXTP.
void ble_tx_power_report(char *out, size_t len);
// Parked standby with the phone idle at Home: ask for a slow link (400-500 ms
// interval, latency 2) or back to a responsive one. Within Apple's limits.
void ble_set_slow_link(bool slow);
// Ask the phone for a 15 ms interval, the shortest iOS grants, for a firmware
// transfer (ble_ota.c); false goes back to the responsive link. Any task.
void ble_set_transfer_link(bool on);
#endif
