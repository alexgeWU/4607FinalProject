// =============================================================================
// ble_hid.h - the glove as a Bluetooth LE keyboard + mouse (HID over GATT).
//
// PURPOSE
//   One BLE device that is both a keyboard and a mouse, so the computer pairs
//   once and gets both. Built from the BTstack hog_keyboard_demo and
//   hog_mouse_demo examples, stripped down to what the glove needs.
//
//   Bluetooth runs by itself in the background (an interrupt), so main() can
//   keep its own while(true) loop and even block for a while. These functions
//   only queue input; it is sent as soon as the radio has room. They take the
//   Bluetooth lock, so call them from main(), not from an interrupt.
//
// FILES
//   ble_hid.c        - HID report layout, advertising, pairing, send queue
//   glove_gatt.gatt  - the BLE services (built into glove_gatt.h by CMake)
//   btstack_config.h - BTstack build options
// =============================================================================
#ifndef BLE_HID_H
#define BLE_HID_H

#include <stdbool.h>
#include <stdint.h>

#define BLE_HID_BUTTON_LEFT   0x01
#define BLE_HID_BUTTON_RIGHT  0x02

typedef enum {
    BLE_HID_ADVERTISING,   // waiting for a computer to connect
    BLE_HID_CONNECTING,    // connected; pairing / subscribing to reports
    BLE_HID_READY,         // input is delivered
} ble_hid_state_t;

// Set up the services, start advertising as "ASL Glove" and turn Bluetooth on.
// Call once, after cyw43_arch_init().
void ble_hid_init(void);

ble_hid_state_t ble_hid_state(void);

// Queue one key press + release for an ASCII character. Only these have a key:
// 'a'..'z', 'A'..'Z' (shift added), ' ', '.', '\n' or '\r' = Enter,
// '\b' or 0x7f (DEL) = Backspace.
// Returns false if not READY, the queue is full, or c has no key.
bool ble_hid_type(char c);

// Add cursor movement (in mouse counts; +x right, +y down). Movements are
// added up and sent at the next chance, up to 127 per report.
// Returns false if not READY.
bool ble_hid_mouse_move(int dx, int dy);

// Queue a click (press + release) of BLE_HID_BUTTON_* buttons.
// Returns false if not READY.
bool ble_hid_mouse_click(uint8_t buttons);

#endif
