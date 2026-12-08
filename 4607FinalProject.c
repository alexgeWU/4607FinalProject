// =============================================================================
// 4607FinalProject.c - main program (ASL glove + air mouse, Pico 2 W).
//
// PURPOSE (current stage: IMU orientation + Bluetooth keyboard/mouse)
//   Starts USB serial and the CYW43 radio, looks for the BNO08x IMU on the
//   back of the hand, starts Bluetooth as a keyboard + mouse, then loops
//   forever reading the IMU and streaming the values over USB.
//
//   Bluetooth runs by itself in a background interrupt, so this loop is ours
//   (see ble_hid.h).
//
// WHEN SOMETHING IS MISSING
//   - CYW43 radio: required (it IS the Bluetooth) -> panic at start-up.
//   - IMU: may be missing or come loose. imu.ok says whether it works; the
//     IMU code keeps looking for it in the background. IMU_REQUIRED below
//     picks what the rest of the program does meanwhile.
//
//   - IMU report choice + read/decode: imu.c / imu.h
//   - Low-level BNO08x driver:          bno08x.c / bno08x.h
//   - Bluetooth keyboard + mouse:       ble_hid.c / ble_hid.h, glove_gatt.gatt
//   - Recording + plotting:             tools/imu_logger.py (needs OUTPUT_CSV 1)
//
//   Later: flex sensors, tap/click detection, mouse/keyboard modes go in the
//   loop (all on the Pico, not on the IMU).
// =============================================================================
#include <stdio.h>
#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"

#include "imu.h"
#include "ble_hid.h"

// IMU wiring: I2C0 on GP16 (SDA) / GP17 (SCL) from PICO datasheet, BNO08x RST on GP5, 400 kHz,
// I2C address 0x4A (confirmed with a bus scan).
static const bno08x_config_t k_imu_cfg = {
    .i2c = i2c0,
    .sda_pin = 16,
    .scl_pin = 17,
    .rst_pin = 5,
    .baud = 400000,
    .addr = 0x4A,
};

// What to do while the IMU is missing:
//   0 = carry on: everything that doesn't need the IMU keeps working (testing)
//   1 = pause: send no keys or mouse input until the IMU is back. Bluetooth
//       stays connected and the IMU keeps being retried, so it recovers by
//       itself once the IMU answers again.
#define IMU_REQUIRED    0

// Serial output:
//   1 = CSV stream for the recorder (python3 tools/imu_logger.py)
//   0 = human-readable screen for the serial monitor
#define OUTPUT_CSV      0
#define CSV_RATE_HZ     100   // samples per second sent to the logger

#define MOUSE_TEST_STEP 30    // cursor move per w/a/s/d key in the serial console

static imu_data_t imu;        // latest values, e.g. imu.ok, imu.quat, imu.gyro.z

// May keys / mouse input go to the computer right now?
static bool hid_allowed(void) {
    return imu.ok || !IMU_REQUIRED;
}

// LED (driven through the CYW43 chip, so only written when it changes):
//   slow blink (1 Hz)  = waiting for a computer to connect over Bluetooth
//   fast blink (5 Hz)  = connected, but the IMU is missing
//   on                 = connected and the IMU works
static void led_update(uint32_t now) {
    static int last = -1;
    bool on;
    if (ble_hid_state() != BLE_HID_READY) on = (now / 500) % 2;
    else if (!imu.ok)                     on = (now / 100) % 2;
    else                                  on = true;
    if (on != last) {
        cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, on);
        last = on;
    }
}

// ---------------------------------------------------------------------------
// Serial test console (until the flex sensors and air mouse exist)
//   command mode: w/a/s/d move the cursor, l/r click, z zeros the IMU heading
//   type mode:    every character is typed on the computer
//   ` (backtick) switches between them
// ---------------------------------------------------------------------------
static bool s_type_mode;
static const char *s_note = "";   // result of the last command, shown on screen

static void note(const char *msg) {
    s_note = msg;
    if (OUTPUT_CSV) printf("%s\n", msg);   // the logger shows it as a log message
}

static void note_sent(bool sent) {
    if (sent)                                 note("sent");
    else if (!hid_allowed())                  note("not sent: paused, IMU offline");
    else if (ble_hid_state() != BLE_HID_READY) note("not sent: Bluetooth not connected");
    else                                      note("not sent: no key for it, or queue full");
}

static void serial_input(char c) {
    static bool last_was_cr;
    if (c == '`') {
        s_type_mode = !s_type_mode;
        note(s_type_mode ? "type mode" : "command mode");
        return;
    }

    if (s_type_mode) {
        // Serial monitors end lines with \r, \n or \r\n: one Enter either way.
        bool skip = (c == '\n' && last_was_cr);
        last_was_cr = (c == '\r');
        if (!skip) note_sent(hid_allowed() && ble_hid_type(c));
        return;
    }

    switch (c) {
    case 'z': case 'Z':
        note(imu_zero_heading(&imu) ? "heading zeroed" : "heading not zeroed (IMU offline or fingers vertical)");
        break;
    case 'w': note_sent(hid_allowed() && ble_hid_mouse_move(0, -MOUSE_TEST_STEP)); break;
    case 's': note_sent(hid_allowed() && ble_hid_mouse_move(0,  MOUSE_TEST_STEP)); break;
    case 'a': note_sent(hid_allowed() && ble_hid_mouse_move(-MOUSE_TEST_STEP, 0)); break;
    case 'd': note_sent(hid_allowed() && ble_hid_mouse_move( MOUSE_TEST_STEP, 0)); break;
    case 'l': note_sent(hid_allowed() && ble_hid_mouse_click(BLE_HID_BUTTON_LEFT));  break;
    case 'r': note_sent(hid_allowed() && ble_hid_mouse_click(BLE_HID_BUTTON_RIGHT)); break;
    default: break;
    }
}

// ---------------------------------------------------------------------------
// Serial output
// ---------------------------------------------------------------------------
static void print_screen(void) {
    static const char *const k_ble_text[] = {
        [BLE_HID_ADVERTISING] = "advertising as \"ASL Glove\" - pair it in the computer's Bluetooth settings",
        [BLE_HID_CONNECTING]  = "connected, pairing...",
        [BLE_HID_READY]       = "ready",
    };
    printf("\033[2J\033[H");   // clear the serial monitor screen
    printf("BLE    %s\n", k_ble_text[ble_hid_state()]);
    if (!hid_allowed())
        printf("Input  PAUSED - IMU_REQUIRED is on and the IMU is offline\n");
    printf("Serial %s   (` switches mode)   %s\n",
           s_type_mode ? "TYPE mode: characters are typed on the computer"
                       : "COMMAND mode: w/a/s/d move, l/r click, z zero heading",
           s_note);
    imu_print(&imu);
}

int main(void)
{
    stdio_init_all();

    // Give the USB serial port a moment to connect so startup messages are visible.
    for (int i = 0; i < 30 && !stdio_usb_connected(); i++) sleep_ms(100);

    // The CYW43 chip is the Bluetooth radio (and drives the LED): required.
    if (cyw43_arch_init() != PICO_OK) {
        panic("failed to init cyw43 (Bluetooth radio)");
    }

    imu_init(&imu, &k_imu_cfg);     // one quick try; carries on without it
    ble_hid_init();                 // starts advertising

    uint32_t last_print_ms = 0;
#if OUTPUT_CSV
    uint32_t last_header_ms = 0;
#endif

    while (true) {
        imu_update(&imu);           // finds / loses the IMU by itself
        uint32_t now = to_ms_since_boot(get_absolute_time());

        int c = getchar_timeout_us(0);
        if (c != PICO_ERROR_TIMEOUT) serial_input((char)c);

        // Later: flex sensors, letters and air mouse go here, e.g.
        //   if (hid_allowed() && imu.ok) ble_hid_mouse_move(dx_from_gyro, dy_from_gyro);
        // Anything that needs the IMU must check imu.ok first.

        led_update(now);

#if OUTPUT_CSV
        if (imu.ok) {               // no data rows without the IMU
            if (now - last_header_ms >= 1000) {   // resend column names every second
                last_header_ms = now;
                imu_csv_header();
            }
            if (now - last_print_ms >= 1000 / CSV_RATE_HZ) {
                last_print_ms = now;
                imu_csv_row(&imu, now);
            }
        }
#else
        if (now - last_print_ms >= 100) {         // 10 Hz so the serial port isn't flooded
            last_print_ms = now;
            print_screen();
        }
#endif
    }
}
