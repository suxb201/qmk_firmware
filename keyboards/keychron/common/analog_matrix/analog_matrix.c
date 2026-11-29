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

#include "quantum.h"
#include "analog_matrix.h"
#include "keymap_introspection.h"
#include "raw_hid.h"
#include "eeprom.h"
#include "eeprom_he.h"
#include "usb_main.h"
#include <stdio.h>
#include "profile.h"
#include "sqrt.h"
#include "game_controller_common.h"
#include "nvm_eeprom_eeconfig_internal.h"

#ifndef CAL_SAMPL_CNT
#    define CAL_SAMPL_CNT 8
#endif

#ifndef REF_ZERO_TRAVEL
#    define REF_ZERO_TRAVEL 3121
#endif
#ifndef REF_FULL_TRAVEL
#    define REF_FULL_TRAVEL 1940
#endif
#define REF_RANGE (REF_ZERO_TRAVEL - REF_FULL_TRAVEL)

#ifndef CONST_A1
#    define CONST_A1 426.88962
#endif
#ifndef CONST_B1
#    define CONST_B1 -0.48358
#endif
#ifndef CONST_C1
#    define CONST_C1 2.04637e-4
#endif
#ifndef CONST_D1
#    define CONST_D1 -2.99368e-8
#endif

#define TRAVEL_POLYNOMIAL(x) (CONST_A1 + CONST_B1 * x + CONST_C1 * x * x + CONST_D1 * x * x * x)

enum {
    CALIB_OFF = 0,
    CALIB_ZERO_TRAVEL_POWER_ON,
    CALIB_ZERO_TRAVEL_MANUAL,
    CALIB_FULL_TRAVEL_MANUAL,
    CALIB_SAVE_AND_EXIT,
    CALIB_CLEAR,
    CALIB_MAX,
};

enum {
    CALI_ZERO_TRAVEL = 0x01 << 0,
    CALI_FULL_TRAVEL = 0x01 << 1,
};

enum {
    AUTO_CALIB_OFF = 0,
    AUTO_CALIB_NEXT_LOOP,
    AUTO_CALIB_ZERO_TRAVEL,
    AUTO_CALIB_FULL_TRAVEL,
    AUTO_CALIB_FINISHED,
};

enum {
    AMC_GET_VERSION = 0x01,

    AMC_GET_PROFILES_INFO = 0x10,
    AMC_SELECT_PROFILE,
    AMC_GET_PROFILE_RAW,
    AMC_SET_PROFILE_NAME,
    AMC_SET_TRAVAL,
    AMC_SET_ADVANCE_MODE,
    AMC_SET_SOCD,
    AMC_RESET_PROFILE = 0x1E,
    AMC_SAVE_PROFILE  = 0x1F,
    AMC_GET_CURVE     = 0x20,
    AMC_SET_CURVE,
    AMC_GET_GAME_CONTROLLER_MODE,
    AMC_SET_GAME_CONTROLLER_MODE,

    AMC_GET_REALTIME_TRAVEL = 0x30,

    AMC_CALIBRATE = 0x40,
    AMC_GET_CALIBRATE_STATE,
    AMC_GET_CALIBRATED_VALUE,
};

extern const matrix_row_t analog_matrix_mask[];
extern const matrix_row_t okmc_matrix[MATRIX_ROWS];
extern matrix_row_t       virtual_matrix[MATRIX_ROWS];

extern bool regular_trigger_action(analog_key_t *key);
extern bool okmc_action(analog_key_t *key);
extern bool rapid_trigger_action(analog_key_t *key);
extern bool toggle_action(analog_key_t *key);
extern bool xinput_update(analog_key_t *key);
extern bool joystick_update(analog_key_t *key);
extern void socd_action(void);

static calibrated_value_t calib_values[MATRIX_ROWS][MATRIX_COLS];
static calibrated_value_t saved_calib_values[MATRIX_ROWS][MATRIX_COLS];
static analog_key_t       analog_key_matrix[MATRIX_ROWS][MATRIX_COLS];

static uint16_t      calibrate_values[MATRIX_ROWS][MATRIX_COLS][CAL_SAMPL_CNT];
static calibration_t auto_calib[MATRIX_ROWS][MATRIX_COLS];
static uint8_t       cali_state = CALIB_OFF;
static uint8_t       last_cali_state;
static uint8_t       cur_calib = 0;
traval_config_t      regular;
static float         scale_factor[MATRIX_ROWS][MATRIX_COLS];
static matrix_row_t  calib_state_matrix[MATRIX_ROWS];
// Mark invalid key on abnormal value of manual zero travel calibration, for manufacturing use
static matrix_row_t manual_calib_zero_invalid[MATRIX_ROWS];

uint8_t calibrated, rapid_actuation, rapid_sensitivity;

static uint32_t calib_ind_timer = 0;
static uint8_t  last_calib_row  = 0xFF;
static uint8_t  last_calib_col  = 0xFF;

typedef struct {
    uint16_t latest_raw;
    uint16_t stable_ref;
    uint16_t stable_ms;
} env_mag_key_t;

static env_mag_key_t env_mag[MATRIX_ROWS][MATRIX_COLS];
static int16_t       env_mag_cmr[MATRIX_ROWS][MATRIX_COLS];
static matrix_row_t  env_mag_zone_mute[MATRIX_ROWS];
static uint32_t      env_mag_timer      = 0;
static uint32_t      env_mag_cmr_timer  = 0;
static uint32_t      env_mag_slow_timer = 0;
static bool          env_mag_muted      = false;
static uint32_t      env_mag_mute_start = 0;
static uint32_t      env_mag_zone_start = 0;

static void env_mag_init(void);

uint32_t debug_interval = 0;

uint8_t analog_matrix_get_travel(uint8_t row, uint8_t col) {
    return analog_key_matrix[row][col].travel;
}

static uint8_t convert_to_travel(uint8_t row, uint8_t col, uint16_t value) {
    uint16_t travel;

    calibrated_value_t *p_calib = &calib_values[row][col];

    int32_t offset = (int32_t)p_calib->zero_travel - REF_ZERO_TRAVEL;
    int32_t x      = (int32_t)value - offset;

    if (x > REF_ZERO_TRAVEL) return 0;
    if (x < 500) x = 500;

    travel = (uint16_t)((TRAVEL_POLYNOMIAL((float)x) - TRAVEL_POLYNOMIAL((float)REF_ZERO_TRAVEL)) * scale_factor[row][col] * TRAVEL_SCALE + 0.5f);
    if (travel > (FULL_TRAVEL_UNIT + 1) * TRAVEL_SCALE - 1) travel = (FULL_TRAVEL_UNIT + 1) * TRAVEL_SCALE - 1;

    return travel & 0xFF;
}

void update_key_config(uint8_t row, uint8_t col) {
    analog_key_t *           p_key;
    analog_key_config_t *    p_key_cfg;
    analog_matrix_profile_t *cur_prof = profile_get_current();

    p_key     = &analog_key_matrix[row][col];
    p_key_cfg = &cur_prof->key_config[row][col];
    // For debug purpose
    p_key->r = row;
    p_key->c = col;

    // Update basic mode
    if (p_key_cfg->mode == AKM_GLOBAL)
        p_key->mode = cur_prof->global.mode;
    else
        p_key->mode = p_key_cfg->mode;

    //  Override mode if advance mode setting exists
    if (p_key_cfg->adv_mode != 0) {
        p_key->mode = p_key_cfg->adv_mode;
    }

    // Update actuaction point
    if (p_key_cfg->act_pt == 0)
        p_key->regular.actn_pt = cur_prof->global.act_pt;
    else
        p_key->regular.actn_pt = p_key_cfg->act_pt;

    // Update deactuaction point
    p_key->regular.deactn_pt = p_key->regular.actn_pt - 3 > 0 ? p_key->regular.actn_pt - 3 : 0;

    // Update rapid trigger sensitivity
    if (p_key_cfg->rpd_trig_sen == 0)
        p_key->rpd_trig_sen = cur_prof->global.rpd_trig_sen;
    else
        p_key->rpd_trig_sen = p_key_cfg->rpd_trig_sen;

    // Update rapid trigger release sensitivity
    if (p_key_cfg->rpd_trig_sen_deact == 0)
        p_key->rpd_trig_sen_rls = cur_prof->global.rpd_trig_sen_deact == 0 ? cur_prof->global.rpd_trig_sen : cur_prof->global.rpd_trig_sen_deact;
    else
        p_key->rpd_trig_sen_rls = p_key_cfg->rpd_trig_sen_deact;

    /* Scale by TRAVEL_SCALE */
    p_key->regular.actn_pt *= TRAVEL_SCALE;
    p_key->regular.deactn_pt *= TRAVEL_SCALE;
    p_key->rpd_trig_sen *= TRAVEL_SCALE;
    p_key->rpd_trig_sen_rls *= TRAVEL_SCALE;

    // Update advance mode information
    if (p_key_cfg->adv_mode == AKM_DKS && p_key_cfg->okmc_idx < OKMC_COUNT) {
        p_key->okmc_idx = p_key_cfg->okmc_idx;
    } else if (p_key_cfg->adv_mode == AKM_GAMEPAD && p_key_cfg->js_axis < GC_BUTTON_MAX && p_key_cfg->js_axis != GC_MAX) {
        p_key->js_axis = p_key_cfg->js_axis;
    } else if (p_key_cfg->adv_mode == AKM_TOGGLE) {
        p_key->hold = 0;
    } else
        p_key_cfg->adv_mode = 0;
}

void update_travel_configs(void) {
    for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            update_key_config(r, c);
        }
    }
}

static void update_default_travel(void) {
    // clang-format off
    for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            if ((analog_matrix_mask[r] & (0x01<<c)) == 0) continue;

            if (saved_calib_values[r][c].zero_travel == 0)
                saved_calib_values[r][c].zero_travel = DEFAULT_ZERO_TRAVEL_VALUE;

            if (saved_calib_values[r][c].full_travel == 0)
                saved_calib_values[r][c].full_travel = saved_calib_values[r][c].zero_travel - DEFAULT_FULL_RANGE;
        }
    }
    // clang-format off
}

static inline void update_scale_factor(uint8_t row, uint8_t col) {
    calibrated_value_t *p_calib = &calib_values[row][col];

    if (calibrated & CALI_FULL_TRAVEL) {
        int32_t offset      = (int32_t)p_calib->zero_travel - REF_ZERO_TRAVEL;
        int32_t x           = (int32_t)p_calib->full_travel - offset;
        if (x < 500) x = 500;

        float full_travel = (TRAVEL_POLYNOMIAL((float)x) - TRAVEL_POLYNOMIAL((float)REF_ZERO_TRAVEL));
        scale_factor[row][col] = (full_travel > 1.0f) ? (FULL_TRAVEL_UNIT / full_travel) : 1.0f;
    } else
        scale_factor[row][col] = 1.0f;
}

static void update_scale_factors(void) {
    for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            update_scale_factor(r, c);
        }
    }
}

static inline uint16_t get_calibrated_span(uint8_t row, uint8_t col) {
    uint16_t sz = saved_calib_values[row][col].zero_travel;
    uint16_t sf = saved_calib_values[row][col].full_travel;
    if (sz > sf) {
        uint16_t span = sz - sf;
        if (span >= 700 && span <= 1600) {
            return span;
        }
    }
    return DEFAULT_FULL_RANGE;
}

static inline void apply_ram_zero_shift(uint8_t row, uint8_t col, uint16_t new_zero) {
    uint16_t span = get_calibrated_span(row, col);
    if (new_zero > VALID_ANALOG_RAW_VALUE_MAX) new_zero = VALID_ANALOG_RAW_VALUE_MAX;
    if (new_zero <= span + VALID_ANALOG_RAW_VALUE_MIN) {
        new_zero = span + VALID_ANALOG_RAW_VALUE_MIN;
    }
    calib_values[row][col].zero_travel = new_zero;
    calib_values[row][col].full_travel = new_zero - span;
    update_scale_factor(row, col);
}

void analog_matrix_eeprom_update(const void *buf, void *addr, size_t len) {
    addr += EECONFIG_BASE_ANALOG_MATRIX;
    eeprom_update_block(buf, addr, len);
}

static void save_calibration_values(void) {
    // Save to external EEPROM
    static uint8_t eeprom_calibrated;

    if (eeprom_calibrated != calibrated) {
        eeprom_calibrated = calibrated;
        he_eeprom_write_block(&calibrated, (void *)(EXTERNAL_EEPROM_OFFSET + OFFSET_CALIBRATION), 1);
    }

    he_eeprom_write_block(saved_calib_values, (void *)(EXTERNAL_EEPROM_OFFSET + OFFSET_CALIBRATED_DATA_START), sizeof(saved_calib_values));

    // Save a copy to emulate EEPROM
    if (!eeconfig_is_kb_datablock_valid()) eeprom_update_dword(EECONFIG_KEYBOARD, (EECONFIG_KB_DATA_VERSION));

    analog_matrix_eeprom_update(&calibrated, OFFSET_CALIBRATION, 1);
    analog_matrix_eeprom_update(saved_calib_values, (uint8_t *)OFFSET_CALIBRATED_DATA_START, sizeof(saved_calib_values));

    update_default_travel();
    update_travel_configs();
    update_scale_factors();
}

static bool calibrate(void) {
    static uint32_t calib_timer = 0;

    if (cali_state == CALIB_OFF) return false;

    bool update = false;

    if (cali_state == CALIB_FULL_TRAVEL_MANUAL) {
        bool done = true;

        for (uint8_t r = 0; r < MATRIX_ROWS; r++)
            for (uint8_t c = 0; c < MATRIX_COLS; c++) {
                if ((analog_matrix_mask[r] & (0x01<<c)) == 0) continue;

                uint32_t sum = 0;
                for (uint8_t i=0; i<CAL_SAMPL_CNT; i++) {
                    if (calibrate_values[r][c][cur_calib] > VALID_ANALOG_RAW_VALUE_MIN)
                        sum += calibrate_values[r][c][cur_calib];
                    else {
                        sum = 0;
                        break;
                    }
                }

                if (sum) {
                    uint16_t avg = sum/CAL_SAMPL_CNT;
                    // clang-format off
                    if ((calib_values[r][c].full_travel == 0 && avg < calib_values[r][c].zero_travel - DEFAULT_FULL_RANGE + 100) ||
                        (calib_values[r][c].full_travel != 0 && avg + BOTTOM_JITTER < calib_values[r][c].full_travel)) {
                        // clang-format on
                        saved_calib_values[r][c].zero_travel = calib_values[r][c].zero_travel;
                        saved_calib_values[r][c].full_travel = calib_values[r][c].full_travel = avg + BOTTOM_JITTER;

                        calib_state_matrix[r] |= (0x01 << c);
                        calib_ind_timer = timer_read32();
                        last_calib_row  = r;
                        last_calib_col  = c;
                    }
                }

                // Check if calibration is finished
                if (calib_values[r][c].full_travel == 0) {
                    done = false;
                }
            }

        if (++cur_calib >= CAL_SAMPL_CNT) cur_calib = 0;

        // Set the timer to delay exit calibrating so that we can get enough samples of last key
        if (done && calib_timer == 0) calib_timer = timer_read32();

        if (calib_timer && timer_elapsed32(calib_timer) > 3000) {
            calib_timer = 0;
            update      = true;
            calibrated |= CALI_FULL_TRAVEL;
            profile_indication_enable();
        }
        if (!update) return false;
    } else if (cali_state == CALIB_ZERO_TRAVEL_POWER_ON || cali_state == CALIB_ZERO_TRAVEL_MANUAL) {
        if (cur_calib + 1 < CAL_SAMPL_CNT) {
            ++cur_calib;
            return false;
        }

        bool valid = true;

        for (uint8_t r = 0; r < MATRIX_ROWS; r++)
            for (uint8_t c = 0; c < MATRIX_COLS; c++) {
                if ((analog_matrix_mask[r] & (0x01 << c)) == 0) continue;

                uint32_t sum = 0;
                for (uint8_t i = 0; i < CAL_SAMPL_CNT; i++)
                    sum += calibrate_values[r][c][i];

                uint16_t avg_val = sum / CAL_SAMPL_CNT;

                // Check validity
                if (avg_val > VALID_ANALOG_RAW_VALUE_MAX || avg_val < ENV_MAG_MIN_REST_VALUE) {
                    if (cali_state == CALIB_ZERO_TRAVEL_POWER_ON) valid = false;
                    manual_calib_zero_invalid[r] |= 0x01 << c;
                    if (avg_val < ENV_MAG_MIN_REST_VALUE && cali_state == CALIB_ZERO_TRAVEL_POWER_ON) {
                        auto_calib[r][c].pressed = true;
                    }
                } else {
                    avg_val -= ZERO_TRAVEL_DEAD_ZONE;
                    if (cali_state == CALIB_ZERO_TRAVEL_MANUAL) {
                        calib_values[r][c].zero_travel = avg_val;
                    } else if (abs((int32_t)avg_val - (int32_t)calib_values[r][c].zero_travel) > ENV_MAG_SHIFT_THRESHOLD) {
                        auto_calib[r][c].new_calib_value = true;
                        // Preserve calibrated full-stroke span while adapting RAM zero-point to current magnetic environment
                        apply_ram_zero_shift(r, c, avg_val);
                    }
                }
            }

        if (cali_state == CALIB_ZERO_TRAVEL_MANUAL) {
            cali_state = CALIB_FULL_TRAVEL_MANUAL;
        } else if (valid && (calibrated & CALI_ZERO_TRAVEL) == 0) {
            for (uint8_t r = 0; r < MATRIX_ROWS; r++)
                for (uint8_t c = 0; c < MATRIX_COLS; c++) {
                    saved_calib_values[r][c].zero_travel = calib_values[r][c].zero_travel;
                }

            update = true;
        }

        if (valid)
            calibrated |= CALI_ZERO_TRAVEL;
        else
            cali_state = CALIB_OFF;
    } else if (cali_state == CALIB_SAVE_AND_EXIT) {
        if (last_cali_state == CALIB_FULL_TRAVEL_MANUAL) {
            update = true;
            for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
                for (uint8_t c = 0; c < MATRIX_COLS; c++) {
                    if ((analog_matrix_mask[r] & (0x01 << c)) && calib_values[r][c].full_travel == 0) {
                        calib_values[r][c].full_travel = saved_calib_values[r][c].full_travel;
                    }
                }
            }
        }
        cali_state = CALIB_OFF;
    }

    if (update) {
        save_calibration_values();
        env_mag_init();

        switch (cali_state) {
            case CALIB_ZERO_TRAVEL_POWER_ON:
            case CALIB_FULL_TRAVEL_MANUAL:
                cali_state = CALIB_OFF;
                break;

            default:
                break;
        }

    } else if (cali_state == CALIB_ZERO_TRAVEL_POWER_ON) {
        update_scale_factors();
        cali_state = CALIB_OFF;
    }

    return true;
}

void calibration_validate(void) {
    for (uint8_t r = 0; r < MATRIX_ROWS; r++)
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            if ((analog_matrix_mask[r] & (0x01 << c)) == 0) continue;

            if (saved_calib_values[r][c].zero_travel < DEFAULT_ZERO_TRAVEL_VALUE - DEFAULT_FULL_RANGE / 5) {
                saved_calib_values[r][c].zero_travel = DEFAULT_ZERO_TRAVEL_VALUE;
                saved_calib_values[r][c].full_travel = saved_calib_values[r][c].zero_travel - DEFAULT_FULL_RANGE;
            }
        }
}

static void env_mag_init(void) {
    memset(env_mag, 0, sizeof(env_mag));
    memset(env_mag_cmr, 0, sizeof(env_mag_cmr));
    memset(env_mag_zone_mute, 0, sizeof(env_mag_zone_mute));
    uint32_t now       = timer_read32();
    env_mag_timer      = now;
    env_mag_cmr_timer  = now;
    env_mag_slow_timer = now;
    env_mag_muted      = false;
    env_mag_mute_start = 0;
    env_mag_zone_start = 0;
}

static inline void env_mag_rezero_key_ram(uint8_t r, uint8_t c, uint16_t raw) {
    uint16_t new_zero = (raw > ZERO_TRAVEL_DEAD_ZONE) ? (raw - ZERO_TRAVEL_DEAD_ZONE) : raw;
    apply_ram_zero_shift(r, c, new_zero);
    env_mag_cmr[r][c] = 0;

    analog_key_t *k = &analog_key_matrix[r][c];
    k->value        = raw;
    k->last_val     = raw;
    k->travel       = 0;
    k->last_travel  = 0;
    k->state        = AKS_REGULAR_RELEASED;
}

static void env_mag_rezero_all_ram(void) {
    for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            if ((analog_matrix_mask[r] & (0x01U << c)) == 0) continue;
            uint16_t raw = env_mag[r][c].latest_raw;
            if (raw >= ENV_MAG_MIN_REST_VALUE && raw <= VALID_ANALOG_RAW_VALUE_MAX) {
                env_mag_rezero_key_ram(r, c, raw);
            } else if (raw >= VALID_ANALOG_RAW_VALUE_MIN && raw < ENV_MAG_MIN_REST_VALUE) {
                // Key is currently being pressed by the user during unlock: restore clean EEPROM baseline
                // in RAM if available so releasing it won't cause a false upward spike against an old laptop zero.
                uint16_t sz = saved_calib_values[r][c].zero_travel;
                if (sz >= 2800 && sz <= 3300) {
                    apply_ram_zero_shift(r, c, sz);
                    env_mag_cmr[r][c] = 0;
                }
            }
        }
    }
    memset(env_mag_zone_mute, 0, sizeof(env_mag_zone_mute));
    env_mag_zone_start = 0;
}

static void env_mag_update_cmr(void) {
    if (timer_elapsed32(env_mag_cmr_timer) < ENV_MAG_CMR_INTERVAL_MS) return;
    env_mag_cmr_timer = timer_read32();

    // Compute per-key residual against current RAM baseline
    int16_t res[MATRIX_ROWS][MATRIX_COLS];
    for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            if ((analog_matrix_mask[r] & (0x01U << c)) == 0) {
                res[r][c] = 0;
                continue;
            }
            uint16_t raw = env_mag[r][c].latest_raw;
            if (raw < VALID_ANALOG_RAW_VALUE_MIN || raw > VALID_ANALOG_RAW_VALUE_MAX) {
                res[r][c] = 0;
                continue;
            }
            int32_t d = (int32_t)raw - ((int32_t)calib_values[r][c].zero_travel + ZERO_TRAVEL_DEAD_ZONE);
            if (d > 2000) d = 2000;
            if (d < -2000) d = -2000;
            res[r][c] = (int16_t)d;
        }
    }

    // 2D spatial common-mode background estimation via trimmed neighborhood median
    for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            if ((analog_matrix_mask[r] & (0x01U << c)) == 0) {
                env_mag_cmr[r][c] = 0;
                continue;
            }

            int16_t vals[16];
            uint8_t cnt = 0;
            for (int8_t rad_c = 1; rad_c <= 2; rad_c++) {
                cnt = 0;
                for (int8_t dr = -1; dr <= 1; dr++) {
                    int8_t nr = (int8_t)r + dr;
                    if (nr < 0 || nr >= MATRIX_ROWS) continue;
                    for (int8_t dc = -rad_c; dc <= rad_c; dc++) {
                        if (dr == 0 && dc == 0) continue;
                        int8_t nc = (int8_t)c + dc;
                        if (nc < 0 || nc >= MATRIX_COLS) continue;
                        if ((analog_matrix_mask[nr] & (0x01U << nc)) == 0) continue;
                        int16_t rn = res[nr][nc];
                        if (rn >= ENV_MAG_CMR_EXCLUDE_PRESS && cnt < 16) {
                            vals[cnt++] = rn;
                        }
                    }
                }
                if (cnt >= 3) break;
            }

            if (cnt < 3) {
                env_mag_cmr[r][c] = 0;
                continue;
            }

            // Insertion sort (cnt <= 14)
            for (uint8_t i = 1; i < cnt; i++) {
                int16_t key = vals[i];
                int8_t  j   = (int8_t)i - 1;
                while (j >= 0 && vals[j] > key) {
                    vals[j + 1] = vals[j];
                    j--;
                }
                vals[j + 1] = key;
            }

            int16_t med       = vals[cnt / 2];
            uint8_t pos_agree = 0;
            uint8_t neg_agree = 0;
            for (uint8_t i = 0; i < cnt; i++) {
                if (vals[i] >= ENV_MAG_CMR_AGREE_DELTA) pos_agree++;
                else if (vals[i] <= -ENV_MAG_CMR_AGREE_DELTA) neg_agree++;
            }

            // Require strict spatial coherence (4+ agreeing neighbors in dense 6+ neighborhoods)
            uint8_t req_agree = (cnt >= 6) ? 4 : 3;
            if ((med > 0 && pos_agree >= req_agree) || (med < 0 && neg_agree >= req_agree)) {
                if (med > ENV_MAG_CMR_MAX_OFFSET) med = ENV_MAG_CMR_MAX_OFFSET;
                if (med < -ENV_MAG_CMR_MAX_OFFSET) med = -ENV_MAG_CMR_MAX_OFFSET;
                env_mag_cmr[r][c] = med;
            } else {
                env_mag_cmr[r][c] = 0;
            }
        }
    }
}

static void env_mag_compensation_task(void) {
    if (cali_state != CALIB_OFF) {
        env_mag_muted = false;
        memset(env_mag_zone_mute, 0, sizeof(env_mag_zone_mute));
        return;
    }

    // Fast per-scan (~1ms) magnetic transient guard: runs BEFORE socd_action() populates raw_matrix.
    // Distinguishes widespread board movement (full-board mute) from localized magnet approach (zone mute).
    uint8_t      fast_up_keys   = 0;
    uint8_t      fast_down_mid  = 0;
    bool         fast_deep_down = false;
    int32_t      max_up_delta   = 0;
    matrix_row_t up_spike_mask[MATRIX_ROWS] = {0};

    for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            if ((analog_matrix_mask[r] & (0x01U << c)) == 0) continue;
            uint16_t raw = env_mag[r][c].latest_raw;
            if (raw < VALID_ANALOG_RAW_VALUE_MIN || raw > VALID_ANALOG_RAW_VALUE_MAX) continue;

            int32_t expected_rest = (int32_t)calib_values[r][c].zero_travel + ZERO_TRAVEL_DEAD_ZONE;
            int32_t diff          = (int32_t)raw - expected_rest;

            if (diff > ENV_MAG_TRANSIENT_UP_DELTA) {
                fast_up_keys++;
                up_spike_mask[r] |= (0x01U << c);
                if (diff > max_up_delta) max_up_delta = diff;
            } else if (diff < -ENV_MAG_TRANSIENT_UP_DELTA) {
                if (raw < ENV_MAG_MIN_REST_VALUE) {
                    fast_deep_down = true;
                } else {
                    fast_down_mid++;
                }
            }
        }
    }

    if (!env_mag_muted) {
        bool widespread = (fast_up_keys >= 5) ||
                          ((fast_up_keys + fast_down_mid) >= 8 && fast_up_keys >= 1 && !fast_deep_down) ||
                          (fast_down_mid >= 6 && !fast_deep_down);
        bool localized  = (fast_up_keys >= 2) || (max_up_delta >= ENV_MAG_TRANSIENT_SINGLE_UP);

        if (widespread) {
            env_mag_muted      = true;
            env_mag_mute_start = timer_read32();
            memset(env_mag_zone_mute, 0, sizeof(env_mag_zone_mute));
            env_mag_zone_start = 0;
            for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
                for (uint8_t c = 0; c < MATRIX_COLS; c++) {
                    env_mag[r][c].stable_ref = env_mag[r][c].latest_raw;
                    env_mag[r][c].stable_ms  = 0;
                }
            }
        } else if (localized) {
            // Mute only the local neighborhood around upward-spiking keys; keep rest of keyboard live!
            bool had_zone = (env_mag_zone_start != 0);
            for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
                for (uint8_t c = 0; c < MATRIX_COLS; c++) {
                    if ((up_spike_mask[r] & (0x01U << c)) == 0) continue;
                    for (int8_t dr = -ENV_MAG_ZONE_RADIUS; dr <= ENV_MAG_ZONE_RADIUS; dr++) {
                        int8_t nr = (int8_t)r + dr;
                        if (nr < 0 || nr >= MATRIX_ROWS) continue;
                        for (int8_t dc = -ENV_MAG_ZONE_RADIUS; dc <= ENV_MAG_ZONE_RADIUS; dc++) {
                            int8_t nc = (int8_t)c + dc;
                            if (nc < 0 || nc >= MATRIX_COLS) continue;
                            if ((analog_matrix_mask[nr] & (0x01U << nc)) == 0) continue;
                            if ((env_mag_zone_mute[nr] & (0x01U << nc)) == 0) {
                                env_mag_zone_mute[nr] |= (0x01U << nc);
                                env_mag[nr][nc].stable_ref = env_mag[nr][nc].latest_raw;
                                env_mag[nr][nc].stable_ms  = 0;
                            }
                        }
                    }
                }
            }
            if (!had_zone) env_mag_zone_start = timer_read32();
        }
    }

    // Apply full-board or localized zone mute BEFORE socd_action() copies analog_raw_matrix -> raw_matrix
    if (env_mag_muted) {
        extern matrix_row_t analog_raw_matrix[MATRIX_ROWS];
        for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
            analog_raw_matrix[r] = 0;
            for (uint8_t c = 0; c < MATRIX_COLS; c++) {
                analog_key_matrix[r][c].state       = AKS_REGULAR_RELEASED;
                analog_key_matrix[r][c].travel      = 0;
                analog_key_matrix[r][c].last_travel = 0;
            }
        }
    } else if (env_mag_zone_start != 0) {
        extern matrix_row_t analog_raw_matrix[MATRIX_ROWS];
        for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
            if (env_mag_zone_mute[r] == 0) continue;
            analog_raw_matrix[r] &= ~env_mag_zone_mute[r];
            for (uint8_t c = 0; c < MATRIX_COLS; c++) {
                if ((env_mag_zone_mute[r] & (0x01U << c)) == 0) continue;
                analog_key_matrix[r][c].state       = AKS_REGULAR_RELEASED;
                analog_key_matrix[r][c].travel      = 0;
                analog_key_matrix[r][c].last_travel = 0;
            }
        }
    }

    // Update 2D spatial CMR background (200 Hz) whenever not in full-board mute
    if (!env_mag_muted) {
        env_mag_update_cmr();
    }

    uint32_t dt = timer_elapsed32(env_mag_timer);
    if (dt < ENV_MAG_SAMPLE_INTERVAL_MS) return;
    if (dt > 200) dt = ENV_MAG_SAMPLE_INTERVAL_MS;
    env_mag_timer = timer_read32();

    uint16_t req_stable_ms     = env_mag_muted ? ENV_MAG_MUTE_SETTLE_MS : ENV_MAG_GLOBAL_STABLE_MS;
    int32_t  jitter_thr        = env_mag_muted ? ENV_MAG_MUTE_JITTER_THRESHOLD : ENV_MAG_JITTER_THRESHOLD;
    uint8_t  total_keys        = 0;
    uint8_t  stable_keys       = 0;
    uint8_t  up_shifted_keys   = 0;
    uint8_t  down_shifted_keys = 0;
    uint8_t  deep_down_keys    = 0;

    uint8_t  zone_total        = 0;
    uint8_t  zone_stable       = 0;
    uint8_t  zone_deep_down    = 0;

    // Pass 1: update per-key stability timers and collect board/zone shift statistics
    for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            if ((analog_matrix_mask[r] & (0x01U << c)) == 0) continue;
            uint16_t raw = env_mag[r][c].latest_raw;
            if (raw < VALID_ANALOG_RAW_VALUE_MIN || raw > VALID_ANALOG_RAW_VALUE_MAX) continue;
            total_keys++;

            env_mag_key_t *em = &env_mag[r][c];
            if (em->stable_ref == 0 || abs((int32_t)raw - (int32_t)em->stable_ref) > jitter_thr) {
                em->stable_ref = raw;
                em->stable_ms  = 0;
            } else if (em->stable_ms < 2000) {
                em->stable_ms = (em->stable_ms + dt > 2000) ? 2000 : (uint16_t)(em->stable_ms + dt);
            }

            if (env_mag_zone_mute[r] & (0x01U << c)) {
                zone_total++;
                if (em->stable_ms >= ENV_MAG_MUTE_SETTLE_MS) {
                    zone_stable++;
                    if (raw < ENV_MAG_MIN_REST_VALUE) zone_deep_down++;
                }
            }

            if (em->stable_ms >= req_stable_ms) {
                stable_keys++;
                int32_t expected_rest = (int32_t)calib_values[r][c].zero_travel + ZERO_TRAVEL_DEAD_ZONE;
                int32_t diff          = (int32_t)raw - expected_rest;

                if (diff > ENV_MAG_SHIFT_THRESHOLD) {
                    up_shifted_keys++;
                } else if (diff < -ENV_MAG_SHIFT_THRESHOLD) {
                    down_shifted_keys++;
                    if (raw < ENV_MAG_MIN_REST_VALUE) {
                        deep_down_keys++;
                    }
                }
            }
        }
    }

    if (total_keys == 0) return;

    if (env_mag_muted) {
        // Unlock as soon as >=75% of keys have settled for 100ms — never let 1..5 keys being typed block unlock!
        bool chassis_still = ((uint32_t)stable_keys * 100U >= (uint32_t)total_keys * ENV_MAG_MUTE_STABLE_RATIO_PCT);
        bool timed_out     = (timer_elapsed32(env_mag_mute_start) >= ENV_MAG_MUTE_MAX_MS);
        if ((chassis_still && deep_down_keys < 6) || timed_out) {
            env_mag_rezero_all_ram();
            env_mag_muted = false;
        }
        return;
    }

    bool board_still   = ((uint32_t)stable_keys * 100U >= (uint32_t)total_keys * ENV_MAG_MIN_STABLE_RATIO_PCT);
    bool any_deep_down = (deep_down_keys > 0);

    // Settle localized zone mute once >=75% of the affected zone stabilizes for 100ms (or timeout)
    if (env_mag_zone_start != 0 && zone_total > 0) {
        bool zone_still = ((uint32_t)zone_stable * 100U >= (uint32_t)zone_total * ENV_MAG_MUTE_STABLE_RATIO_PCT);
        bool zone_tout  = (timer_elapsed32(env_mag_zone_start) >= ENV_MAG_MUTE_MAX_MS);
        if ((zone_still && zone_deep_down < 3) || zone_tout) {
            for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
                if (env_mag_zone_mute[r] == 0) continue;
                for (uint8_t c = 0; c < MATRIX_COLS; c++) {
                    if ((env_mag_zone_mute[r] & (0x01U << c)) == 0) continue;
                    uint16_t raw = env_mag[r][c].latest_raw;
                    if (raw >= ENV_MAG_MIN_REST_VALUE && raw <= VALID_ANALOG_RAW_VALUE_MAX) {
                        env_mag_rezero_key_ram(r, c, raw);
                    }
                }
            }
            memset(env_mag_zone_mute, 0, sizeof(env_mag_zone_mute));
            env_mag_zone_start = 0;
        }
    }

    // Channel B: correlated multi-key environmental magnetic shift (e.g., placing on or lifting off a laptop)
    uint8_t total_shift = up_shifted_keys + down_shifted_keys;
    bool    multi_shift = (total_shift >= ENV_MAG_MIN_SHIFTED_KEYS) ||
                          (up_shifted_keys >= ENV_MAG_MIN_BIDIR_KEYS && down_shifted_keys >= ENV_MAG_MIN_BIDIR_KEYS);

    if (board_still && multi_shift && !any_deep_down) {
        env_mag_rezero_all_ram();
        return;
    }

    // Channel A: single/local key upward-only drift (human fingers cannot pull a switch above its top stop)
    for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            if ((analog_matrix_mask[r] & (0x01U << c)) == 0) continue;
            env_mag_key_t *em  = &env_mag[r][c];
            uint16_t       raw = em->latest_raw;
            if (em->stable_ms < ENV_MAG_UP_STABLE_MS || raw < ENV_MAG_MIN_REST_VALUE || raw > VALID_ANALOG_RAW_VALUE_MAX) continue;

            int32_t expected_rest = (int32_t)calib_values[r][c].zero_travel + ZERO_TRAVEL_DEAD_ZONE;
            if ((int32_t)raw - expected_rest > ENV_MAG_SHIFT_THRESHOLD) {
                env_mag_rezero_key_ram(r, c, raw);
            }
        }
    }

    // v4: Ultra-gentle slow baseline drift tracker (5 ADC/s max, only when idle >= 1s and released)
    if (timer_elapsed32(env_mag_slow_timer) >= ENV_MAG_SLOW_DRIFT_INTERVAL_MS) {
        env_mag_slow_timer = timer_read32();
        for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
            for (uint8_t c = 0; c < MATRIX_COLS; c++) {
                if ((analog_matrix_mask[r] & (0x01U << c)) == 0) continue;
                analog_key_t *k = &analog_key_matrix[r][c];
                if (k->state != AKS_REGULAR_RELEASED) continue;
                env_mag_key_t *em  = &env_mag[r][c];
                uint16_t       raw = em->latest_raw;
                if (em->stable_ms < ENV_MAG_SLOW_DRIFT_STABLE_MS || raw < ENV_MAG_MIN_REST_VALUE || raw > VALID_ANALOG_RAW_VALUE_MAX) continue;

                int32_t expected_rest = (int32_t)calib_values[r][c].zero_travel + ZERO_TRAVEL_DEAD_ZONE;
                int32_t diff          = (int32_t)raw - expected_rest;
                int32_t adiff         = (diff < 0) ? -diff : diff;
                if (adiff >= ENV_MAG_SLOW_DRIFT_MIN && adiff <= ENV_MAG_SLOW_DRIFT_MAX) {
                    uint16_t cur_z = calib_values[r][c].zero_travel;
                    uint16_t new_z = (diff > 0) ? (cur_z + 1) : (cur_z > 0 ? cur_z - 1 : 0);
                    apply_ram_zero_shift(r, c, new_z);
                }
            }
        }
    }
}

void auto_calibration_init(void) {
    for (uint8_t r = 0; r < MATRIX_ROWS; r++)
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            memset(&auto_calib[r][c], 0, sizeof(auto_calib[0][0]));
        }
    env_mag_init();
}

void auto_caliration_check(uint8_t row, uint8_t col, uint16_t value) {
    // Once manual full-travel calibration is saved in EEPROM, never overwrite EEPROM during typing
    // (prevents EEPROM wear/corruption and preserves manual calibration; RAM tracking handles drift).
    if (calibrated & CALI_FULL_TRAVEL) return;

    calibration_t *p = &auto_calib[row][col];

    switch (p->state) {
        case AUTO_CALIB_OFF:
            if (p->pressed) {
                if (value > DEFAULT_ZERO_TRAVEL_VALUE - DEFAULT_FULL_RANGE / 5) {
                    p->pressed = false;
                } else
                    return;
            }
            p->state      = AUTO_CALIB_NEXT_LOOP; // fall through
            p->confidence = 0;
            break;

        case AUTO_CALIB_NEXT_LOOP:
            if (value < AUTO_CALIB_FULL_TRAVEL_THRESHOLD_VALUE) {
                p->value.full_travel = value;
                p->state             = AUTO_CALIB_FULL_TRAVEL;
                p->full_travel_time  = timer_read32();
            }
            break;

        case AUTO_CALIB_ZERO_TRAVEL:
            if (value > p->value.zero_travel) {
                // Key continues releasing
                p->value.zero_travel = value;
                p->cycle             = 0;
            } else if (abs(p->value.zero_travel - value) <= AUTO_CALIB_ZERO_TRAVEL_JITTER_VALUE) {
                //  Add the data to buffer
                calibrate_values[row][col][p->cycle++] = value;
                if (p->cycle >= CAL_SAMPL_CNT) {
                    if (timer_elapsed32(p->full_travel_time) < AUTO_CALIB_VALID_RELASING_TIME) {
                        uint32_t avg_val = 0;
                        for (uint8_t i = 0; i < CAL_SAMPL_CNT; i++)
                            avg_val += calibrate_values[row][col][i];

                        avg_val /= CAL_SAMPL_CNT;
                        avg_val -= ZERO_TRAVEL_DEAD_ZONE;

                        p->value.zero_travel = avg_val;

                        // Update confidence
                        if (avg_val - p->value.full_travel > 1100) {
                            p->confidence += p->calibrated ? 12 : 6;
                        } else if (avg_val - p->value.full_travel > 1000) {
                            p->confidence += p->calibrated ? 4 : 3;
                        } else if (avg_val - p->value.full_travel > 900) {
                            p->confidence += p->calibrated ? 3 : 2;
                        }
                    }

                    p->state = AUTO_CALIB_NEXT_LOOP;
                }
            } else {
                p->state = AUTO_CALIB_NEXT_LOOP;
            }

            if (p->confidence >= 12) {
                p->state = AUTO_CALIB_FINISHED;

                if (abs(p->value.zero_travel - calib_values[row][col].zero_travel) > 10 || abs(p->value.full_travel + BOTTOM_JITTER - calib_values[row][col].full_travel) > 30) {
                    calib_values[row][col].zero_travel = p->value.zero_travel;
                    calib_values[row][col].full_travel = p->value.full_travel + BOTTOM_JITTER;
                    update_scale_factor(row, col);
                }
            }
            break;

        case AUTO_CALIB_FULL_TRAVEL:
            if (value < p->value.full_travel) {
                // Key continues pressing
                p->value.full_travel = value;
                p->full_travel_time  = timer_read32();
            } else if (value - p->value.full_travel <= AUTO_CALIB_FULL_TRAVEL_JITTER_VALUE) {
                // Key is still pressed, we encounter system noise value jitter, just update the time
                p->full_travel_time = timer_read32();
            } else if (value - p->value.full_travel > AUTO_CALIB_ZERO_TRAVEL_THRESHOLD_VALUE) {
                // Key releasing detected
                p->value.zero_travel = value;
                p->state             = AUTO_CALIB_ZERO_TRAVEL;
                p->cycle             = 0;
            }
            break;

        case AUTO_CALIB_FINISHED:
            if (value > p->value.zero_travel + 50) p->state = AUTO_CALIB_OFF;
            break;

        default:
            break;
    }
}

void analog_matrix_eeconfig_init(void) {
    bool reset_profiles = false;
    if (!eeconfig_is_enabled()) {
        eeconfig_init();
        reset_profiles = true;
    }

    profile_init(reset_profiles);

    uint8_t *buf = (uint8_t *)malloc(EECONFIG_SIZE_ANALOG_MATRIX);
    memset(buf, 0, EECONFIG_SIZE_ANALOG_MATRIX);

    eeprom_read_block(buf, (void *)EECONFIG_BASE_ANALOG_MATRIX, EECONFIG_SIZE_ANALOG_MATRIX);

    // Load curve points
    point_t curve[CURVE_POINTS_COUNT];
    memcpy(curve, buf + OFFSET_CURVE_PTS_START, CURVE_POINTS_COUNT * SIZE_OF_POINT_T);
    game_controller_curve_init(curve);
    game_controller_mode_init(buf[OFFSET_GAME_CONTROLLER_MODE_START]);

    // Load calibration data
    calibrated = buf[OFFSET_CALIBRATION];
    memset(calib_values, 0, sizeof(calib_values));
    memset(saved_calib_values, 0, sizeof(saved_calib_values));

    if (calibrated) {
        memcpy(saved_calib_values, buf + OFFSET_CALIBRATED_DATA_START, sizeof(saved_calib_values));
    } else {
        uint32_t buf;
        he_eeprom_read_block(&buf, 0, 4); // Magic number

        if (buf != VENDOR_ID) {
            he_eeprom_driver_erase();
            buf = VENDOR_ID;
            he_eeprom_write_block(&buf, 0, 4);
            // cali_state = CALIB_ZERO_TRAVEL;
        } else {
            he_eeprom_read_block(&calibrated, (void *)(EXTERNAL_EEPROM_OFFSET + OFFSET_CALIBRATION), 1);
            if (calibrated) {
                he_eeprom_read_block(saved_calib_values, (void *)(EXTERNAL_EEPROM_OFFSET + OFFSET_CALIBRATED_DATA_START), sizeof(calib_values));
                // Save to emulated EEPROM
                analog_matrix_eeprom_update(&calibrated, OFFSET_CALIBRATION, 1);
                analog_matrix_eeprom_update(saved_calib_values, (uint8_t *)OFFSET_CALIBRATED_DATA_START, sizeof(saved_calib_values));
            }
        }
    }

    // Reset to default if calibrated data is invalid
    for (uint8_t r = 0; r < MATRIX_ROWS; r++)
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            if ((analog_matrix_mask[r] & (0x01U << c)) == 0) continue;
            if (saved_calib_values[r][c].zero_travel > VALID_ANALOG_RAW_VALUE_MAX || saved_calib_values[r][c].zero_travel < DEFAULT_ZERO_TRAVEL_VALUE - 300) saved_calib_values[r][c].zero_travel = DEFAULT_ZERO_TRAVEL_VALUE;

            if (saved_calib_values[r][c].full_travel > DEFAULT_FULL_TRAVEL_VALUE + 400 || saved_calib_values[r][c].full_travel < VALID_ANALOG_RAW_VALUE_MIN) saved_calib_values[r][c].full_travel = saved_calib_values[r][c].zero_travel - DEFAULT_FULL_RANGE;
        }

    if (calibrated) {
        calibration_validate();
        update_default_travel();
    }
    memcpy(calib_values, saved_calib_values, sizeof(saved_calib_values));

    // Load actuation/deacuation dat
    memset(analog_key_matrix, 0, sizeof(analog_key_matrix));
    update_travel_configs();
    update_scale_factors();

    auto_calibration_init();
    cali_state = CALIB_ZERO_TRAVEL_POWER_ON;

    free(buf);
}

void analog_matrix_init(void) {
    he_eeprom_driver_init();

    analog_matrix_eeconfig_init();

    cur_calib = 0;
    memset(calibrate_values, 0, MATRIX_ROWS * MATRIX_COLS * CAL_SAMPL_CNT * sizeof(calibrate_values[0][0][0]));

    // 解决 boot magic 扫描无效, TODO: 这里会增加启动时间
    for (uint8_t i = 0; i < CAL_SAMPL_CNT; i++)
        matrix_scan();
}

bool update_raw_value(uint8_t row, uint8_t col, uint16_t value) {
    if (value < VALID_ANALOG_RAW_VALUE_MIN || value > VALID_ANALOG_RAW_VALUE_MAX) return false;

    env_mag[row][col].latest_raw = value;

    if (cali_state) {
        calibrate_values[row][col][cur_calib] = value;
        analog_key_matrix[row][col].value     = value; // for debug
        return false;
    }
    auto_caliration_check(row, col, value);

    analog_key_t *k = &analog_key_matrix[row][col];

    // Apply v4 real-time 2D spatial common-mode background subtraction for travel computation,
    // while keeping k->value as the true raw ADC for diagnostic visibility.
    int32_t adj = (int32_t)value - (int32_t)env_mag_cmr[row][col];
    if (adj < VALID_ANALOG_RAW_VALUE_MIN) adj = VALID_ANALOG_RAW_VALUE_MIN;
    if (adj > VALID_ANALOG_RAW_VALUE_MAX) adj = VALID_ANALOG_RAW_VALUE_MAX;
    uint16_t eff_value = (uint16_t)adj;

    k->value = value;
    if (abs((int32_t)k->last_val - (int32_t)eff_value) < 5) return false;

    k->last_val = eff_value;
    k->travel   = convert_to_travel(row, col, eff_value);

    if (k->travel == k->last_travel) return false;

    k->last_travel = k->travel;

    bool ret = false;

    switch (k->mode) {
        case AKM_RAPID:
            ret = rapid_trigger_action(k);
            break;
        case AKM_DKS:
            ret = okmc_action(k);
            break;
        case AKM_GAMEPAD:
#if defined(XINPUT_ENABLE)
#    if defined(JOYSTICK_ENABLE)
            if (game_controller_xinput_enabled())
#    endif
                ret = xinput_update(k);

#    if defined(JOYSTICK_ENABLE)
            else
#    endif
#endif
#ifdef JOYSTICK_ENABLE
                ret = joystick_update(k);
#endif
            break;
        case AKM_TOGGLE:
            ret = toggle_action(k);
            break;
        default:
            ret = regular_trigger_action(k);
            break;
    }

    return ret;
}

uint8_t analog_matrix_get_key_mode(uint8_t row, uint8_t col) {
    return analog_key_matrix[row][col].mode;
}

bool analog_matrix_get_key_state(uint8_t row, uint8_t col) {
    analog_key_t *k = &analog_key_matrix[row][col];

    switch (k->mode) {
        case AKM_REGULAR: // fall through
            return (k->state == AKS_REGULAR_PRESSED);

        case AKM_RAPID:
            return (k->state == AKS_REGULAR_PRESSED || k->state == AKS_RAPID_PRESSED);

        case AKM_GAMEPAD:
            return (game_controller_type_enabled() && k->state == AKS_REGULAR_PRESSED);

        case AKM_TOGGLE:
            return k->hold;

        default:
            return false;
    }
}

uint16_t pos2actuation(uint8_t row, uint8_t col, uint8_t point) {
    return 2000;
}

bool set_calibrate(uint8_t *data) {
    uint8_t new_cali_state = data[0];

    switch (new_cali_state) {
        case CALIB_ZERO_TRAVEL_MANUAL:
            cali_state = data[0];
            cur_calib  = 0;
            memset(calibrate_values, 0, MATRIX_ROWS * MATRIX_COLS * CAL_SAMPL_CNT * sizeof(calibrate_values[0][0][0]));
            calib_ind_timer = 0;

            memset(calib_values, 0, sizeof(calib_values));
            memset(calib_state_matrix, 0, sizeof(calib_state_matrix));
            memset(manual_calib_zero_invalid, 0, sizeof(manual_calib_zero_invalid));
            break;

        case CALIB_SAVE_AND_EXIT:
            if (cali_state == CALIB_ZERO_TRAVEL_MANUAL || cali_state == CALIB_FULL_TRAVEL_MANUAL) {
                last_cali_state = cali_state;
                cali_state      = data[0];
            }
            break;

        default:
            return false;
    }

    return true;
}

bool get_realtime_travel(uint8_t *data) {
    uint8_t             i   = 1;
    uint8_t             row = data[0];
    uint8_t             col = data[1];
    extern matrix_row_t analog_raw_matrix[MATRIX_ROWS];

    if (row >= MATRIX_ROWS || col >= MATRIX_COLS) return false;

    data[i++] = row;
    data[i++] = col;
    data[i++] = analog_key_matrix[row][col].travel / TRAVEL_SCALE;
    data[i++] = analog_key_matrix[row][col].travel;
    data[i++] = analog_key_matrix[row][col].value & 0xFF;
    data[i++] = (analog_key_matrix[row][col].value >> 8) & 0xFF;
    data[i++] = calib_values[row][col].zero_travel & 0xFF;
    data[i++] = (calib_values[row][col].zero_travel >> 8) & 0xFF;
    data[i++] = calib_values[row][col].full_travel & 0xFF;
    data[i++] = (calib_values[row][col].full_travel >> 8) & 0xFF;
    data[i++] = analog_raw_matrix[row] & (0x01 << col) ? 0x11 : 0x10;

    return true;
}

void analog_matrix_task(void) {
    calibrate();
    env_mag_compensation_task();
    profile_indication_timer_check();
    socd_action();
#ifdef JOYSTICK_ENABLE
    extern void joystick_action_task(void);
    joystick_action_task();
#endif
#ifdef XINPUT_ENABLE
    extern void xinput_task(void);
    xinput_task();
#endif
}

static void get_calibrate_state(uint8_t *data) {
    uint32_t rows[MATRIX_ROWS] = {0};

    for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
        rows[r] = calib_state_matrix[r];
    }

    data[0] = calibrated;
    data[1] = cali_state;
    for (uint8_t i = 0; i < MATRIX_ROWS; i++)
        memcpy(data + 2 + i * 3, &rows[i], 3);
}

static bool get_calibrated_value(uint8_t row, uint8_t col, uint8_t *data) {
    uint8_t i = 0;

    if (row == 0xFF && col == 0xFF) {
        data[i++] = MATRIX_ROWS;
        data[i++] = 0;
        data[i++] = MATRIX_COLS;
        data[i++] = 0;
    } else if (row >= MATRIX_ROWS || col >= MATRIX_COLS)
        return false;

    if (analog_matrix_mask[row] & (0x01 << col)) {
        data[i++] = saved_calib_values[row][col].zero_travel & 0xFF;
        data[i++] = (saved_calib_values[row][col].zero_travel >> 8) & 0xFF;
        data[i++] = saved_calib_values[row][col].full_travel & 0xFF;
        data[i++] = (saved_calib_values[row][col].full_travel >> 8) & 0xFF;
    } else {
        memset(data + i, 0, 4);
        i += 4;
    }
    memcpy(&data[i], &scale_factor[row][col], sizeof(float));
    i += sizeof(float);

    return true;
}

void analog_matrix_rx(uint8_t *data, uint8_t length) {
    if (data[0] != 0xA9) return;

    uint8_t cmd     = data[1];
    bool    success = true;

    switch (cmd) {
        case AMC_GET_VERSION:
            data[2] = KC_ANALOG_MATRIX_VERSION & 0xFF;
            break;

        case AMC_GET_PROFILES_INFO:
            data[2] = profile_get_current_index();
            data[3] = PROFILE_COUNT;
            data[4] = PROFILE_SIZE & 0xFF;
            data[5] = (PROFILE_SIZE >> 8) & 0xFF;
            data[6] = OKMC_COUNT;
            data[7] = SOCD_COUNT;
            break;

        case AMC_GET_PROFILE_RAW: {
            uint8_t  index  = data[2];
            uint16_t offset = (data[4] << 8) | data[3];
            uint8_t  size   = data[5];
            success         = profile_get_raw_data(index, offset, size, &data[6]);
        } break;

        case AMC_SET_PROFILE_NAME:
            success = profile_set_name(data[2], data[3], &data[4]);
            data[2] = success ? 0 : 1;
            break;

        case AMC_SELECT_PROFILE:
            success = profile_select(data[2], false);
            data[2] = success ? 0 : 1;
            break;

        case AMC_SET_TRAVAL: {
            uint8_t  profile               = data[2];
            uint8_t  mode                  = data[3];
            uint8_t  act_pt                = data[4];
            uint8_t  sens                  = data[5];
            uint8_t  rls_sens              = data[6];
            bool     entire                = data[7];
            uint32_t row_mask[MATRIX_ROWS] = {0};
            if (!entire) {
                for (uint8_t i = 0, j = 8; i < MATRIX_ROWS; i++, j += 3) {
                    memcpy(&row_mask[i], &data[j], 3);
                }
            }

            success = profile_set_traval(profile, mode, act_pt, sens, rls_sens, entire, row_mask);
            data[2] = success ? 0 : 1;
        } break;

        case AMC_SET_ADVANCE_MODE:
            success = profile_set_adv_mode(&data[2]);
            data[2] = success ? 0 : 1;
            break;

        case AMC_SET_SOCD:
            success = profile_set_socd(&data[2]);
            data[2] = success ? 0 : 1;
            break;

        case AMC_GET_REALTIME_TRAVEL:
            success = get_realtime_travel(&data[2]);
            data[2] = success ? 0 : 1;
            break;

        case AMC_RESET_PROFILE:
            success = profile_reset(data[2]);
            update_travel_configs();
            data[2] = success ? 0 : 1;
            break;

        case AMC_SAVE_PROFILE:
            success = profile_save(data[2]);
            data[2] = success ? 0 : 1;
            break;

        case AMC_GET_CURVE:
            game_controller_get_curve(&data[2]);
            break;

        case AMC_SET_CURVE:
            success = game_controller_set_curve((point_t *)&data[2]);
            data[2] = success ? 0 : 1;
            break;

        case AMC_GET_GAME_CONTROLLER_MODE:
            success = game_controller_mode_get(&data[2]);
            data[2] = success ? 0 : 1;
            break;

        case AMC_SET_GAME_CONTROLLER_MODE:
            success = game_controller_mode_set(data[2]);
            break;

        case AMC_CALIBRATE:
            success = set_calibrate(&data[2]);
            data[2] = success ? 0 : 1;
            break;

        case AMC_GET_CALIBRATE_STATE:
            get_calibrate_state(&data[2]);
            break;

        case AMC_GET_CALIBRATED_VALUE:
            success = get_calibrated_value(data[2], data[3], &data[5]);
            data[4] = success ? 0 : 1;
            break;
    }

    raw_hid_send(data, length);
}

void analog_matrix_indicator(void) {
    if (cali_state == CALIB_FULL_TRAVEL_MANUAL) {
        rgb_matrix_set_color_all(150, 0, 150);

        for (uint8_t r = 0; r < MATRIX_ROWS; r++)
            for (uint8_t c = 0; c < MATRIX_COLS; c++) {
                if ((analog_matrix_mask[r] & (0x01 << c)) == 0) continue;

                // clang-format off
                if (calib_state_matrix[r] & (0x01 << c)) {
                    // clang-format on
                    if (last_calib_row == r && last_calib_col == c && timer_elapsed32(calib_ind_timer) < 500) continue;

                    uint8_t index = g_led_config.matrix_co[r][c];
                    rgb_matrix_set_color(index, 0, 255, 0);
                } else if (manual_calib_zero_invalid[r] & (0x01 << c)) {
                    uint8_t index = g_led_config.matrix_co[r][c];
                    rgb_matrix_set_color(index, 255, 0, 0);
                }
            }
        return;
    }
    profile_indication();
}

inline matrix_row_t analog_matrix_get_row(uint8_t row) {
    return virtual_matrix[row];
}

void analog_matrix_clear(void) {
    memset(analog_key_matrix, 0, sizeof(analog_key_matrix));
}

void analog_matrix_clear_advance_keys(void) {
    extern void okmc_clear(void);
    okmc_clear();
    game_controller_clear();
}
