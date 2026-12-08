// =============================================================================
// imu.h - high-level IMU interface, built on the bno08x driver.
//
// PURPOSE
//   Hides the SH-2 details from main(): find the sensor, turn on the reports
//   chosen at the top of imu.c, read them, and keep the latest values in one
//   imu_data_t struct. Also works out the hand pose (palm/finger direction)
//   and whether the hand is holding still, and prints everything (serial
//   screen or CSV for tools/imu_logger.py).
//
// MISSING OR LOST SENSOR
//   Nothing here waits for the sensor. If it isn't there at start-up, or stops
//   sending, imu.ok goes false, every reading is cleared (so nothing acts on
//   old data) and imu_update() keeps looking for it in the background. The
//   rest of the program decides what to do without it - check imu.ok.
//
// TYPICAL USE
//   imu_data_t imu;
//   imu_init(&imu, &cfg);        // once; one quick attempt, never blocks
//   while (1) {
//       imu_update(&imu);        // as often as possible
//       if (imu.ok && imu.still) ... use imu.pose.palm / imu.pose.fingers ...
//   }
// =============================================================================
#ifndef IMU_H
#define IMU_H

#include <stdbool.h>
#include <stdint.h>
#include "bno08x.h"

typedef struct { float x, y, z; } imu_vec3_t;
typedef struct { float r, i, j, k; } imu_quat_t;   // r = real part

// Hand pose: which way the palm and the fingers point in the room (from the
// quaternion). Up/down are locked to gravity; away/toward/left/right are
// relative to the heading set by imu_zero_heading(). BETWEEN = tilted between
// two directions, or heading not zeroed yet. See the pose section of imu.c.
typedef enum {
    IMU_DIR_BETWEEN = 0,
    IMU_DIR_UP, IMU_DIR_DOWN,
    IMU_DIR_AWAY, IMU_DIR_TOWARD,
    IMU_DIR_LEFT, IMU_DIR_RIGHT,
} imu_dir_t;

typedef struct { imu_dir_t palm, fingers; } imu_pose_t;

// Latest value of each enabled report. A field stays 0 if its report is OFF,
// and everything is 0 while ok is false.
typedef struct {
    bool ok;                     // sensor connected and sending. While false,
                                 // the other fields are all 0 (still = false).
    uint32_t last_report_ms;     // when the last reading arrived (ms since boot)

    // From the Game Rotation Vector
    imu_quat_t quat;             // unit quaternion: the real orientation data
    uint8_t accuracy;           // status bits: 0 = unreliable ... 3 = high
    float heading0;              // room heading counted as "away" (set by imu_zero_heading)
    bool heading_set;

    imu_vec3_t gravity;          // m/s^2, "down" in the sensor frame (Gravity report)
    imu_vec3_t gyro;             // rad/s (Gyroscope calibrated report)

    // Where the fingers / palm point in the room, unit length:
    // x = away, y = left, z = up. The pose is picked from these; use them to
    // see how close a sign sits to a zone edge (+-0.8 = POSE_MIN_COS).
    imu_vec3_t finger_dir, palm_dir;

    // ADDED: worked out by imu_update() (see the ADDED section in imu.c)
    imu_pose_t pose;             // smoothed: only changes after a new pose holds POSE_HOLD_MS
    bool still;                  // hand has barely rotated for STILL_MS.
                                 // Letter code: only accept a letter while this is true.
} imu_data_t;

// Clear *d and try once to find the sensor and enable the reports turned on at
// the top of imu.c. Sets d->ok. If the sensor isn't there this returns at
// once (under 1 ms) and imu_update() keeps looking for it.
void imu_init(imu_data_t *d, const bno08x_config_t *cfg);

// Call often from the main loop.
//   Sensor connected: reads every waiting report into *d, re-enables reports
//     if the sensor reset itself, and updates d->pose / d->still. If no
//     reading arrives for IMU_TIMEOUT_MS, the sensor counts as lost: d->ok
//     goes false and *d is cleared.
//   Sensor missing: looks for it again every IMU_RETRY_MS (see imu.c).
// Prints one line whenever the sensor is found or lost.
void imu_update(imu_data_t *d);

// Make the direction the fingers point right now "away". Done automatically on
// the first reading and after a sensor reset. Returns false (nothing changed)
// if the fingers point nearly straight up or down, or the sensor is missing.
bool imu_zero_heading(imu_data_t *d);

// Print one human-readable line per enabled report (for the serial monitor),
// or one "offline" line if the sensor is missing.
void imu_print(const imu_data_t *d);

// CSV streaming for tools/imu_logger.py: a header naming the enabled columns,
// then one row per sample. The header is resent every second so the logger
// can start listening at any time.
void imu_csv_header(void);
void imu_csv_row(const imu_data_t *d, uint32_t t_ms);

#endif
