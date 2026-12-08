/*
 * Copyright (C) 2014, 2017 BlueKitchen GmbH
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name of the copyright holders nor the names of
 *    contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 * 4. Any redistribution, use, or modification is done solely for
 *    personal benefit and not for any commercial purpose or for
 *    monetary gain.
 *
 * THIS SOFTWARE IS PROVIDED BY BLUEKITCHEN GMBH AND CONTRIBUTORS
 * ``AS IS'' AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL BLUEKITCHEN
 * GMBH OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF
 * THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 *
 * Please inquire about commercial licensing options at
 * contact@bluekitchen-gmbh.com
 *
 */

// =============================================================================
// ble_hid.c - BLE keyboard + mouse (see ble_hid.h).
//
// Combined and stripped down from BTstack's hog_keyboard_demo.c and
// hog_mouse_demo.c (BlueKitchen license above). Report mode only: no boot
// protocol (only a PC BIOS uses it) and no keyboard LED report.
//
// HOW SENDING WORKS
//   BTstack only lets us send a report when the radio has room, so nothing is
//   sent straight away: ble_hid_type() / _mouse_move() / _mouse_click() queue
//   the input and ask for a HIDS_SUBEVENT_CAN_SEND_NOW event. Each time that
//   event arrives, send_next() sends ONE report and asks again if more is
//   waiting. A key or click is two reports: press, then release.
//
// THREADS
//   BTstack runs in a background interrupt (pico_cyw43_arch_none =
//   "threadsafe background" mode); packet_handler() is called from there.
//   The public functions run in main(), so they take the BTstack lock while
//   touching the queue. packet_handler() must not printf: if it interrupts a
//   printf in main(), USB serial waits up to 1 s for its lock.
// =============================================================================

#define BTSTACK_FILE__ "ble_hid.c"

#include "ble_hid.h"

#include "pico/cyw43_arch.h"
#include "btstack.h"
#include "ble/gatt-service/battery_service_server.h"
#include "ble/gatt-service/device_information_service_server.h"
#include "ble/gatt-service/hids_device.h"

#include "glove_gatt.h"   // profile_data[], generated from glove_gatt.gatt

#define REPORT_ID_KEYBOARD  1
#define REPORT_ID_MOUSE     2

// HID report descriptor: tells the computer what our reports look like.
// The report ids must match the REPORT_REFERENCE lines in glove_gatt.gatt.
static const uint8_t k_hid_descriptor[] = {
    // ---- Keyboard, report id 1: [modifiers, reserved, key1..key6] ----
    0x05, 0x01,        // Usage Page (Generic Desktop)
    0x09, 0x06,        // Usage (Keyboard)
    0xa1, 0x01,        // Collection (Application)
    0x85, REPORT_ID_KEYBOARD,

    0x05, 0x07,        //   Usage Page (Key codes)
    0x19, 0xe0,        //   Usage Minimum (Left Control)
    0x29, 0xe7,        //   Usage Maximum (Right GUI)
    0x15, 0x00,        //   Logical Minimum (0)
    0x25, 0x01,        //   Logical Maximum (1)
    0x75, 0x01,        //   Report Size (1)
    0x95, 0x08,        //   Report Count (8)
    0x81, 0x02,        //   Input (Data, Variable, Absolute)   modifier bits

    0x75, 0x08,        //   Report Size (8)
    0x95, 0x01,        //   Report Count (1)
    0x81, 0x03,        //   Input (Constant)                   reserved byte

    0x19, 0x00,        //   Usage Minimum (0)
    0x29, 0x65,        //   Usage Maximum (101)
    0x15, 0x00,        //   Logical Minimum (0)
    0x25, 0x65,        //   Logical Maximum (101)
    0x75, 0x08,        //   Report Size (8)
    0x95, 0x06,        //   Report Count (6)
    0x81, 0x00,        //   Input (Data, Array)                up to 6 keys held
    0xc0,              // End Collection

    // ---- Mouse, report id 2: [buttons (2 bits + 6 padding), dx, dy] ----
    0x05, 0x01,        // Usage Page (Generic Desktop)
    0x09, 0x02,        // Usage (Mouse)
    0xa1, 0x01,        // Collection (Application)
    0x85, REPORT_ID_MOUSE,
    0x09, 0x01,        //   Usage (Pointer)
    0xa1, 0x00,        //   Collection (Physical)

    0x05, 0x09,        //     Usage Page (Button)
    0x19, 0x01,        //     Usage Minimum (Button 1 = left)
    0x29, 0x02,        //     Usage Maximum (Button 2 = right)
    0x15, 0x00,        //     Logical Minimum (0)
    0x25, 0x01,        //     Logical Maximum (1)
    0x75, 0x01,        //     Report Size (1)
    0x95, 0x02,        //     Report Count (2)
    0x81, 0x02,        //     Input (Data, Variable, Absolute)  button bits
    0x75, 0x06,        //     Report Size (6)
    0x95, 0x01,        //     Report Count (1)
    0x81, 0x03,        //     Input (Constant)                  padding

    0x05, 0x01,        //     Usage Page (Generic Desktop)
    0x09, 0x30,        //     Usage (X)
    0x09, 0x31,        //     Usage (Y)
    0x15, 0x81,        //     Logical Minimum (-127)
    0x25, 0x7f,        //     Logical Maximum (127)
    0x75, 0x08,        //     Report Size (8)
    0x95, 0x02,        //     Report Count (2)
    0x81, 0x06,        //     Input (Data, Variable, Relative)  dx, dy
    0xc0,              //   End Collection
    0xc0,              // End Collection
};

// Advertising packet: what shows up in the computer's Bluetooth settings.
static const uint8_t k_adv_data[] = {
    // Flags: general discoverable, BR/EDR not supported
    0x02, BLUETOOTH_DATA_TYPE_FLAGS, 0x06,
    // Name (keep the same as GAP_DEVICE_NAME in glove_gatt.gatt; first byte = length + 1)
    0x0a, BLUETOOTH_DATA_TYPE_COMPLETE_LOCAL_NAME, 'A', 'S', 'L', ' ', 'G', 'l', 'o', 'v', 'e',
    // 16-bit Service UUIDs: HID
    0x03, BLUETOOTH_DATA_TYPE_COMPLETE_LIST_OF_16_BIT_SERVICE_CLASS_UUIDS,
          ORG_BLUETOOTH_SERVICE_HUMAN_INTERFACE_DEVICE & 0xff, ORG_BLUETOOTH_SERVICE_HUMAN_INTERFACE_DEVICE >> 8,
    // Appearance: generic HID device (0x03C0)
    0x03, BLUETOOTH_DATA_TYPE_APPEARANCE, 0xC0, 0x03,
};

// One entry per REPORT characteristic in glove_gatt.gatt.
static hids_device_report_t s_reports[2];

static btstack_packet_callback_registration_t s_hci_event_reg;
static btstack_packet_callback_registration_t s_sm_event_reg;

static volatile ble_hid_state_t s_state = BLE_HID_ADVERTISING;
static hci_con_handle_t s_con = HCI_CON_HANDLE_INVALID;
static bool s_send_requested;          // waiting for HIDS_SUBEVENT_CAN_SEND_NOW

static void lock(void)   { async_context_acquire_lock_blocking(cyw43_arch_async_context()); }
static void unlock(void) { async_context_release_lock(cyw43_arch_async_context()); }

// ---------------------------------------------------------------------------
// Send queue
// ---------------------------------------------------------------------------
#define KEY_QUEUE_SIZE 32

typedef struct { uint8_t modifier, keycode; } hid_key_t;

static hid_key_t s_keys[KEY_QUEUE_SIZE];   // ring buffer of key presses to send
static unsigned s_key_head, s_key_count;
static bool s_key_down;                // a key press was sent; its release goes next

static int s_dx, s_dy;                 // movement not sent yet
static uint8_t s_click;                // buttons to click next
static bool s_buttons_down;            // a click press was sent; its release goes next

static bool work_pending(void) {
    return s_key_down || s_buttons_down || s_key_count || s_click || s_dx || s_dy;
}

static void clear_queue(void) {
    s_key_head = s_key_count = 0;
    s_key_down = s_buttons_down = false;
    s_click = 0;
    s_dx = s_dy = 0;
}

static void request_send(void) {
    if (s_send_requested) return;
    s_send_requested = true;
    hids_device_request_can_send_now_event(s_con);
}

// Take up to +-127 (what fits in one report) out of *v.
static int8_t take_movement(int *v) {
    int part = *v > 127 ? 127 : (*v < -127 ? -127 : *v);
    *v -= part;
    return (int8_t)part;
}

static void send_keyboard(uint8_t modifier, uint8_t keycode) {
    uint8_t report[8] = { modifier, 0, keycode, 0, 0, 0, 0, 0 };
    hids_device_send_input_report_for_id(s_con, REPORT_ID_KEYBOARD, report, sizeof report);
}

static void send_mouse(uint8_t buttons, int8_t dx, int8_t dy) {
    uint8_t report[3] = { buttons, (uint8_t)dx, (uint8_t)dy };
    hids_device_send_input_report_for_id(s_con, REPORT_ID_MOUSE, report, sizeof report);
}

// Send ONE report (called on HIDS_SUBEVENT_CAN_SEND_NOW). Releases first, so a
// key or button is never left held down.
static void send_next(void) {
    if (s_key_down) {
        send_keyboard(0, 0);
        s_key_down = false;
    } else if (s_buttons_down) {
        send_mouse(0, 0, 0);
        s_buttons_down = false;
    } else if (s_key_count) {
        hid_key_t k = s_keys[s_key_head];
        s_key_head = (s_key_head + 1) % KEY_QUEUE_SIZE;
        s_key_count--;
        send_keyboard(k.modifier, k.keycode);
        s_key_down = true;
    } else if (s_click) {
        send_mouse(s_click, take_movement(&s_dx), take_movement(&s_dy));
        s_click = 0;
        s_buttons_down = true;
    } else if (s_dx || s_dy) {
        send_mouse(0, take_movement(&s_dx), take_movement(&s_dy));
    }
    if (work_pending()) request_send();
}

// ---------------------------------------------------------------------------
// ASCII -> HID key code, from hog_keyboard_demo.c. The index in each table is
// the key code; CHAR_ILLEGAL = no character on that key. Cut down to what the
// glove types: letters, Enter, Backspace, space and '.'.
// ---------------------------------------------------------------------------
#define CHAR_ILLEGAL     0xff
#define CHAR_RETURN     '\n'
#define CHAR_BACKSPACE   0x7f

// Simplified US Keyboard with Shift modifier

/**
 * English (US)
 */
static const uint8_t keytable_us_none [] = {
    CHAR_ILLEGAL, CHAR_ILLEGAL, CHAR_ILLEGAL, CHAR_ILLEGAL,             /*   0-3 */
    'a', 'b', 'c', 'd', 'e', 'f', 'g', 'h', 'i', 'j',                   /*  4-13 */
    'k', 'l', 'm', 'n', 'o', 'p', 'q', 'r', 's', 't',                   /* 14-23 */
    'u', 'v', 'w', 'x', 'y', 'z',                                       /* 24-29 */
    CHAR_ILLEGAL, CHAR_ILLEGAL, CHAR_ILLEGAL, CHAR_ILLEGAL, CHAR_ILLEGAL, /* 30-34 */
    CHAR_ILLEGAL, CHAR_ILLEGAL, CHAR_ILLEGAL, CHAR_ILLEGAL, CHAR_ILLEGAL, /* 35-39 */
    CHAR_RETURN, CHAR_ILLEGAL, CHAR_BACKSPACE, CHAR_ILLEGAL, ' ',       /* 40-44 */
    CHAR_ILLEGAL, CHAR_ILLEGAL, CHAR_ILLEGAL, CHAR_ILLEGAL, CHAR_ILLEGAL, /* 45-49 */
    CHAR_ILLEGAL, CHAR_ILLEGAL, CHAR_ILLEGAL, CHAR_ILLEGAL, CHAR_ILLEGAL, /* 50-54 */
    '.',                                                                /* 55    */
};

static const uint8_t keytable_us_shift[] = {
    CHAR_ILLEGAL, CHAR_ILLEGAL, CHAR_ILLEGAL, CHAR_ILLEGAL,             /*  0-3  */
    'A', 'B', 'C', 'D', 'E', 'F', 'G', 'H', 'I', 'J',                   /*  4-13 */
    'K', 'L', 'M', 'N', 'O', 'P', 'Q', 'R', 'S', 'T',                   /* 14-23 */
    'U', 'V', 'W', 'X', 'Y', 'Z',                                       /* 24-29 */
    CHAR_ILLEGAL, CHAR_ILLEGAL, CHAR_ILLEGAL, CHAR_ILLEGAL, CHAR_ILLEGAL, /* 30-34 */
    CHAR_ILLEGAL, CHAR_ILLEGAL, CHAR_ILLEGAL, CHAR_ILLEGAL, CHAR_ILLEGAL, /* 35-39 */
    CHAR_RETURN, CHAR_ILLEGAL, CHAR_BACKSPACE, CHAR_ILLEGAL, ' ',       /* 40-44 */
    CHAR_ILLEGAL, CHAR_ILLEGAL, CHAR_ILLEGAL, CHAR_ILLEGAL, CHAR_ILLEGAL, /* 45-49 */
    CHAR_ILLEGAL, CHAR_ILLEGAL, CHAR_ILLEGAL, CHAR_ILLEGAL, CHAR_ILLEGAL, /* 50-54 */
    CHAR_ILLEGAL,                                                       /* 55: shift + '.' = '>' */
};

// HID Keyboard lookup
static int lookup_keycode(uint8_t character, const uint8_t * table, int size, uint8_t * keycode){
    int i;
    for (i=0;i<size;i++){
        if (table[i] != character) continue;
        *keycode = i;
        return 1;
    }
    return 0;
}

static int keycode_and_modifer_us_for_character(uint8_t character, uint8_t * keycode, uint8_t * modifier){
    int found;
    found = lookup_keycode(character, keytable_us_none, sizeof(keytable_us_none), keycode);
    if (found) {
        *modifier = 0;  // none
        return 1;
    }
    found = lookup_keycode(character, keytable_us_shift, sizeof(keytable_us_shift), keycode);
    if (found) {
        *modifier = 2;  // shift
        return 1;
    }
    return 0;
}

// ---------------------------------------------------------------------------
// Public API (called from main: take the lock)
// ---------------------------------------------------------------------------

ble_hid_state_t ble_hid_state(void) {
    return s_state;
}

bool ble_hid_type(char c) {
    uint8_t character = (uint8_t)c;
    // Serial monitors send '\r' for Enter and '\b' (or DEL) for Backspace
    if (character == '\r') character = CHAR_RETURN;
    if (character == '\b') character = CHAR_BACKSPACE;
    if (character == CHAR_ILLEGAL) return false;   // would match an unused table slot

    hid_key_t k;
    if (!keycode_and_modifer_us_for_character(character, &k.keycode, &k.modifier)) return false;
    lock();
    bool ok = s_state == BLE_HID_READY && s_key_count < KEY_QUEUE_SIZE;
    if (ok) {
        s_keys[(s_key_head + s_key_count) % KEY_QUEUE_SIZE] = k;
        s_key_count++;
        request_send();
    }
    unlock();
    return ok;
}

bool ble_hid_mouse_move(int dx, int dy) {
    lock();
    bool ok = s_state == BLE_HID_READY;
    if (ok) {
        s_dx += dx;
        s_dy += dy;
        request_send();
    }
    unlock();
    return ok;
}

bool ble_hid_mouse_click(uint8_t buttons) {
    lock();
    bool ok = s_state == BLE_HID_READY;
    if (ok) {
        s_click |= buttons & (BLE_HID_BUTTON_LEFT | BLE_HID_BUTTON_RIGHT);
        request_send();
    }
    unlock();
    return ok;
}

// ---------------------------------------------------------------------------
// BTstack events (background interrupt: no printf here, see THREADS above)
// ---------------------------------------------------------------------------

static void packet_handler(uint8_t packet_type, uint16_t channel, uint8_t *packet, uint16_t size) {
    UNUSED(channel);
    UNUSED(size);
    if (packet_type != HCI_EVENT_PACKET) return;

    switch (hci_event_packet_get_type(packet)) {
    case HCI_EVENT_DISCONNECTION_COMPLETE:
        s_state = BLE_HID_ADVERTISING;   // BTstack restarts advertising by itself
        s_con = HCI_CON_HANDLE_INVALID;
        s_send_requested = false;
        clear_queue();                   // don't replay old input on the next connection
        break;

    case HCI_EVENT_META_GAP:
        if (hci_event_gap_meta_get_subevent_code(packet) == GAP_SUBEVENT_LE_CONNECTION_COMPLETE)
            s_state = BLE_HID_CONNECTING;
        break;

    // Pairing: "Just Works", the glove has no screen or buttons to confirm with
    case SM_EVENT_JUST_WORKS_REQUEST:
        sm_just_works_confirm(sm_event_just_works_request_get_handle(packet));
        break;

    case HCI_EVENT_HIDS_META:
        switch (hci_event_hids_meta_get_subevent_code(packet)) {
        case HIDS_SUBEVENT_INPUT_REPORT_ENABLE:   // computer subscribed: we may send
            s_con = hids_subevent_input_report_enable_get_con_handle(packet);
            s_state = BLE_HID_READY;
            break;
        case HIDS_SUBEVENT_CAN_SEND_NOW:
            s_send_requested = false;
            send_next();
            break;
        default:
            break;
        }
        break;

    default:
        break;
    }
}

void ble_hid_init(void) {
    lock();
    l2cap_init();

    // Pairing: no display/keyboard on the device -> "Just Works", bonded
    // (the computer reconnects by itself after the first pairing).
    sm_init();
    sm_set_io_capabilities(IO_CAPABILITY_NO_INPUT_NO_OUTPUT);
    sm_set_authentication_requirements(SM_AUTHREQ_SECURE_CONNECTION | SM_AUTHREQ_BONDING);

    // GATT server. A BLE HID device must also have Battery and Device
    // Information services (HID over GATT profile), or some computers refuse it.
    att_server_init(profile_data, NULL, NULL);
    battery_service_server_init(100);
    device_information_service_server_init();
    hids_device_init_with_storage(0, k_hid_descriptor, sizeof k_hid_descriptor,
                                  sizeof s_reports / sizeof s_reports[0], s_reports);

    bd_addr_t null_addr = {0};
    gap_advertisements_set_params(0x0030, 0x0030, 0, 0, null_addr, 0x07, 0x00);
    gap_advertisements_set_data(sizeof k_adv_data, (uint8_t *)k_adv_data);
    gap_advertisements_enable(1);

    s_hci_event_reg.callback = &packet_handler;
    hci_add_event_handler(&s_hci_event_reg);
    s_sm_event_reg.callback = &packet_handler;
    sm_add_event_handler(&s_sm_event_reg);
    hids_device_register_packet_handler(packet_handler);

    hci_power_control(HCI_POWER_ON);
    unlock();
}
