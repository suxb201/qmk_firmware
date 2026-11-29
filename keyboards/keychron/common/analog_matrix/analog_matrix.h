/* Copyright 2024 @ Keychron (https://www.keychron.com)
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "keycodes.h"
#include "matrix.h"
#include "analog_matrix_eeconfig.h"
#include "analog_matrix_type.h"

#define FULL_TRAVEL_UNIT 40

#ifndef DEFAULT_ACTUATION_POINT
#    define DEFAULT_ACTUATION_POINT 20
#endif

#ifndef DEFAULT_RAPID_TRIGGER_SENSITIVITY
#    define DEFAULT_RAPID_TRIGGER_SENSITIVITY 4
#endif

#ifndef DEFAULT_ZERO_TRAVEL_VALUE
#    define DEFAULT_ZERO_TRAVEL_VALUE 3000
#endif

#ifndef DEFAULT_FULL_RANGE
#    define DEFAULT_FULL_RANGE 900
#endif

#define DEFAULT_FULL_TRAVEL_VALUE (DEFAULT_ZERO_TRAVEL_VALUE - DEFAULT_FULL_RANGE)

#ifndef VALID_ANALOG_RAW_VALUE_MIN
#    define VALID_ANALOG_RAW_VALUE_MIN 800
#endif

#ifndef VALID_ANALOG_RAW_VALUE_MAX
#    define VALID_ANALOG_RAW_VALUE_MAX 4090
#endif

// Automatic environmental magnetic-field compensation (RAM-only, preserves EEPROM span)
#ifndef ENV_MAG_SAMPLE_INTERVAL_MS
#    define ENV_MAG_SAMPLE_INTERVAL_MS 20
#endif

#ifndef ENV_MAG_JITTER_THRESHOLD
#    define ENV_MAG_JITTER_THRESHOLD 6
#endif

#ifndef ENV_MAG_MUTE_JITTER_THRESHOLD
#    define ENV_MAG_MUTE_JITTER_THRESHOLD 10
#endif

#ifndef ENV_MAG_SHIFT_THRESHOLD
#    define ENV_MAG_SHIFT_THRESHOLD 15
#endif

#ifndef ENV_MAG_TRANSIENT_UP_DELTA
#    define ENV_MAG_TRANSIENT_UP_DELTA 30
#endif

#ifndef ENV_MAG_TRANSIENT_SINGLE_UP
#    define ENV_MAG_TRANSIENT_SINGLE_UP 60
#endif

#ifndef ENV_MAG_MUTE_SETTLE_MS
#    define ENV_MAG_MUTE_SETTLE_MS 100
#endif

#ifndef ENV_MAG_MUTE_MAX_MS
#    define ENV_MAG_MUTE_MAX_MS 800
#endif

#ifndef ENV_MAG_MUTE_STABLE_RATIO_PCT
#    define ENV_MAG_MUTE_STABLE_RATIO_PCT 75
#endif

// v4: 2D spatial common-mode rejection (real-time degaussing for smooth moving magnetic fields)
#ifndef ENV_MAG_CMR_INTERVAL_MS
#    define ENV_MAG_CMR_INTERVAL_MS 5
#endif

#ifndef ENV_MAG_CMR_MAX_OFFSET
#    define ENV_MAG_CMR_MAX_OFFSET 220
#endif

#ifndef ENV_MAG_CMR_EXCLUDE_PRESS
#    define ENV_MAG_CMR_EXCLUDE_PRESS -200
#endif

#ifndef ENV_MAG_CMR_AGREE_DELTA
#    define ENV_MAG_CMR_AGREE_DELTA 12
#endif

// v4: Localized zone mute radius (protects nearby keys without halting whole-board typing)
#ifndef ENV_MAG_ZONE_RADIUS
#    define ENV_MAG_ZONE_RADIUS 2
#endif

// v4: Ultra-gentle slow baseline drift tracker (active only while key is idle and released)
#ifndef ENV_MAG_SLOW_DRIFT_INTERVAL_MS
#    define ENV_MAG_SLOW_DRIFT_INTERVAL_MS 200
#endif

#ifndef ENV_MAG_SLOW_DRIFT_STABLE_MS
#    define ENV_MAG_SLOW_DRIFT_STABLE_MS 1000
#endif

#ifndef ENV_MAG_SLOW_DRIFT_MIN
#    define ENV_MAG_SLOW_DRIFT_MIN 4
#endif

#ifndef ENV_MAG_SLOW_DRIFT_MAX
#    define ENV_MAG_SLOW_DRIFT_MAX 35
#endif

#ifndef ENV_MAG_UP_STABLE_MS
#    define ENV_MAG_UP_STABLE_MS 350
#endif

#ifndef ENV_MAG_GLOBAL_STABLE_MS
#    define ENV_MAG_GLOBAL_STABLE_MS 400
#endif

#ifndef ENV_MAG_MIN_SHIFTED_KEYS
#    define ENV_MAG_MIN_SHIFTED_KEYS 8
#endif

#ifndef ENV_MAG_MIN_BIDIR_KEYS
#    define ENV_MAG_MIN_BIDIR_KEYS 3
#endif

#ifndef ENV_MAG_MIN_REST_VALUE
#    define ENV_MAG_MIN_REST_VALUE 2150
#endif

#ifndef ENV_MAG_MIN_STABLE_RATIO_PCT
#    define ENV_MAG_MIN_STABLE_RATIO_PCT 95
#endif

#ifndef STATIC_HYSTERESIS
#    define STATIC_HYSTERESIS 5
#endif

#ifndef RAPID_TRIGGER_TICK
#    define RAPID_TRIGGER_TICK 10
#endif

#ifndef MIN_ACTUATION
#    define MIN_ACTUATION 5
#endif

#ifndef ZERO_TRAVEL_DEAD_ZONE
#    define ZERO_TRAVEL_DEAD_ZONE 20
#endif

#ifndef BOTTOM_DEAD_ZONE
#    define BOTTOM_DEAD_ZONE 38
#endif

#ifndef BOTTOM_JITTER
#    define BOTTOM_JITTER 80
#endif

#define TRAVEL_SCALE 6

#ifndef ANALOG_DEBOUCE_TIME
#    define ANALOG_DEBOUCE_TIME 3
#endif

// Threshold value when the magnet switch is not installed
#ifndef ABNORMAL_ANALOG_RAW_THRESHOLD_VALUE
#    define ABNORMAL_ANALOG_RAW_THRESHOLD_VALUE 3250
#endif

//
#ifndef AUTO_CALIB_FULL_TRAVEL_THRESHOLD_VALUE
#    define AUTO_CALIB_FULL_TRAVEL_THRESHOLD_VALUE (DEFAULT_ZERO_TRAVEL_VALUE - DEFAULT_FULL_RANGE + 100)
#endif

#ifndef AUTO_CALIB_ZERO_TRAVEL_JITTER_VALUE
#    define AUTO_CALIB_ZERO_TRAVEL_JITTER_VALUE 50
#endif

#ifndef AUTO_CALIB_FULL_TRAVEL_JITTER_VALUE
#    define AUTO_CALIB_FULL_TRAVEL_JITTER_VALUE 100
#endif

#ifndef AUTO_CALIB_ZERO_TRAVEL_THRESHOLD_VALUE
#    define AUTO_CALIB_ZERO_TRAVEL_THRESHOLD_VALUE (DEFAULT_FULL_RANGE - AUTO_CALIB_FULL_TRAVEL_JITTER_VALUE)
#endif

#ifndef AUTO_CALIB_VALID_RELASING_TIME
#    define AUTO_CALIB_VALID_RELASING_TIME 1000
#endif

void analog_matrix_init(void);
void analog_matrix_eeconfig_init(void);
bool update_raw_value(uint8_t row, uint8_t col, uint16_t value);
void update_travel_configs(void);
void update_key_config(uint8_t row, uint8_t col);
void analog_matrix_eeprom_update(const void *buf, void *addr, size_t len);

void analog_matrix_set_mins(uint16_t *min);
void analog_matrix_set_maxs(uint16_t *max);

uint8_t      analog_matrix_get_travel(uint8_t row, uint8_t col);
uint8_t      analog_matrix_get_key_mode(uint8_t row, uint8_t col);
bool         analog_matrix_get_key_state(uint8_t row, uint8_t col);
bool         analog_matrix_calibrating(void);
matrix_row_t analog_matrix_get_row(uint8_t row);
void         analog_matrix_rx(uint8_t *data, uint8_t length);
void         analog_matrix_task(void);
void         analog_matrix_indicator(void);
void         analog_matrix_clear(void);
void         analog_matrix_clear_advance_keys(void);
