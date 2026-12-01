/* SPDX-License-Identifier: Apache-2.0 */
/*
 * BandBox mode: the Nexfoot connects as BLE central to a JBL BandBox
 * (Trio/Solo) and drives it with the amp's own control frames instead of
 * BLE MIDI. Frame: 00 DD | cmd:2 LE | count | index | len:2 LE |
 * feature:2 LE | vlen:2 LE | value, len = 4 + vlen.
 */
#ifndef MD400_BANDBOX_H
#define MD400_BANDBOX_H

#include "typedef.h"

#define MD400_BB_NAME_MATCH "BandBox"

/* GATT, big-endian as in the search table (65786365-6c70-6f69-6e74-2e636f6d000x). */
extern const u8 md400_bb_service_uuid128[16];
extern const u8 md400_bb_write_uuid128[16];
extern const u8 md400_bb_notify_uuid128[16];

/* Mode state (UI side, ble_trans.c). */
u8 md400_bb_is_active(void);
void md400_bb_enter(void);
void md400_bb_leave(void);
void md400_bb_switch_press(u8 sw);       /* footswitch 0..3 pressed */
void md400_bb_switch_release(u8 sw);     /* footswitch 0..3 released */
void md400_bb_edit_short(void);          /* next page */
void md400_bb_expression(u8 value7);     /* 0..127 */
u8 md400_bb_led_mask(void);
void md400_bb_bt_state(u8 enabled);      /* user BT switch */

/* Link (BLE side, ble_trans_search.c). */
u8 md400_bb_adv_match(const u8 *adv, u8 len);
void md400_bb_link_up(void);
void md400_bb_link_down(void);
void md400_bb_on_notify(const u8 *data, u16 len);

/* Provided by ble_trans_search.c / ble_trans.c. */
int trans_bb_client_send(const u8 *data, u16 len);  /* 0 = queued in the stack */
u8 trans_bb_client_ready(void);
u16 trans_bb_client_payload(void);        /* negotiated ATT MTU - 3 */
void trans_bb_mode_changed(void);

#endif
