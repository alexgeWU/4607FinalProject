# ASL Glove + Air Mouse (4607 Final Project)

A glove that reads American Sign Language letters and can act as an air mouse,
built on a **Raspberry Pi Pico 2 W**. A **BNO08x IMU** on the back of the hand
reports hand orientation; flex sensors for the fingers come next.

**Current stage:** IMU hand-pose detection, plus the glove showing up on the
computer as a Bluetooth keyboard + mouse. The Pico reports which way the palm
and fingers point (up / down / away / toward / left / right) and whether the
hand is holding still. Keys and mouse input come from a serial test console
until the flex sensors and air mouse exist.

## Hardware

| BNO08x pin | Pico 2 W pin |
|------------|--------------|
| SDA        | GP16 (I2C0 SDA) |
| SCL        | GP17 (I2C0 SCL) |
| RST        | GP5          |
| VIN / GND  | 3V3 / GND    |

I2C address 0x4A, 400 kHz. The wiring lives in `k_imu_cfg` at the top of
`4607FinalProject.c`.

## Build and flash

Open the folder in VS Code with the **Raspberry Pi Pico** extension (Pico SDK
2.3.1), then use *Compile Project* and *Run Project*. If flashing fails with
"No accessible RP-series devices", hold **BOOTSEL** while plugging the Pico
in and run again.

## Bluetooth keyboard + mouse

The glove advertises as **ASL Glove**. Pair it from the computer's Bluetooth
settings (no PIN). It is one device that is both a keyboard and a mouse, and
the computer reconnects by itself after a reboot. If pairing breaks after
reflashing, remove "ASL Glove" from the computer's Bluetooth list and pair
again.

On-board LED:

| LED | Meaning |
|-----|---------|
| slow blink (1 Hz) | waiting for a computer to connect |
| fast blink (10 Hz) | connected, but the IMU is missing |
| on | connected and the IMU works |

Code sends input through `ble_hid.h`; each call returns at once, `true` if
the input was queued (it reaches the computer within a few ms):

```c
ble_hid_type('a');                       // a-z, A-Z (adds shift), ' ', '.', '\n' = Enter, '\b' = Backspace
ble_hid_mouse_move(dx, dy);              // mouse counts, +x right, +y down
ble_hid_mouse_click(BLE_HID_BUTTON_LEFT);
```

## Missing IMU

The program never waits for the IMU. If it isn't found at start-up, or stops
sending for 500 ms, `imu.ok` goes false, all IMU values are cleared, and the
Pico looks for it again every second (well under 1 ms per try while nothing
is wired). It reconnects on its own when the IMU comes back.

Bluetooth and the serial console keep working meanwhile. Code whose input
depends on the IMU (letters, air mouse) should check `imu.ok` before sending.

## Serial output and test console

Set `OUTPUT_CSV` in `4607FinalProject.c`:

- `0`: readable screen for a serial monitor (Bluetooth/IMU status, pose,
  still/moving, raw values)
- `1`: CSV stream for the recording tool below

Typed into the serial monitor:

| Mode | Keys |
|------|------|
| command (default) | `w` `a` `s` `d` move the cursor, `l` / `r` click, `z` re-zeros the heading (the direction the fingers point becomes "away") |
| type | letters, space, `.`, Enter and Backspace are typed on the connected computer |

`` ` `` (backtick) switches between the two modes.

## Hand pose

- **Palm / finger direction** comes from the IMU's Game Rotation Vector
  (quaternion). Up/down is locked to gravity; away/toward/left/right is
  relative to the zeroed heading, which drifts slowly, so re-zero now and then.
- **Smoothing:** the pose only changes after a new pose holds briefly.
- **Stillness:** `imu.still` is true once the gyro shows the hand has stopped
  rotating. Letter logic should only accept a letter while it's true.
- Tuning constants (`POSE_MIN_COS`, `POSE_HOLD_MS`, `STILL_MS`, `STILL_DEG_S`)
  and the IMU mounting axes are in the pose section of `imu.c`.

## Recording tool

```sh
python3 -m venv .venv
.venv/bin/pip install -r tools/requirements.txt

.venv/bin/python tools/imu_logger.py record   # live plot, saves labeled episodes
.venv/bin/python tools/imu_logger.py plot     # plot the latest recording
```

Needs `OUTPUT_CSV 1` and no other serial monitor open. In the plot window: `z`
zeros the heading, `SPACE` drops a marker, `q` stops and saves to
`recordings/`. Each recording prints which poses the hand was in while still.

## Project layout

| File | What it does |
|------|--------------|
| `4607FinalProject.c` | `main()`: IMU wiring, start-up, main loop, serial test console, LED, serial screen / CSV (`OUTPUT_CSV`) |
| `imu.c` / `imu.h` | Which IMU reports are on; reads the IMU, finds/loses it, works out hand pose and stillness, prints / CSV |
| `bno08x.c` / `bno08x.h` | Minimal BNO08x driver: I2C + reset pin glue for the SH-2 library |
| `ble_hid.c` / `ble_hid.h` | Bluetooth LE keyboard + mouse: letters, mouse moves, clicks (from the BTstack HOG demos) |
| `glove_gatt.gatt` | The BLE services; CMake turns it into `glove_gatt.h` |
| `btstack_config.h` | BTstack build options (BLE peripheral only) |
| `sh2/` | CEVA (Hillcrest) SH-2 sensor hub library, unmodified, Apache-2.0 (see `sh2/include/NOTICE.txt`) |
| `tools/imu_logger.py` | Records and plots IMU data on the computer |
| `recordings/` | Saved recordings (CSV) |
