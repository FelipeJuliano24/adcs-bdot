#ifndef ADCS_H
#define ADCS_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * ADCS operating modes selectable via CSP ADCS_CMD_SET_MODE (0x01):
 *   0 (SAFE):           Torquers Coast/Sleep, Reaction Wheels Coast.
 *   1 (DETUMBLING):     B-dot magnetic detumbling active, Reaction Wheels Coast (boot default).
 *   2 (RW_CONTROL):     3-axis RW angular-rate damping + automatic magnetic momentum dumping.
 *   3 (RW_MANUAL_TEST): Manual RW target from ADCS_CMD_SET_RW_CMD, torquers Coast.
 */
typedef enum {
    ADCS_MODE_SAFE           = 0U,
    ADCS_MODE_DETUMBLING     = 1U,
    ADCS_MODE_RW_CONTROL     = 2U,
    ADCS_MODE_RW_MANUAL_TEST = 3U,
    ADCS_MODE_MAX            = 3U
} adcs_mode_t;

/* Sets ADCS operating mode (0..ADCS_MODE_MAX). Returns false if out of range. */
bool adcs_set_mode(uint8_t mode);
uint8_t adcs_get_mode(void);

/* Sets B-dot gain (A*m^2*s/T). Returns true if finite and within [0, BDOT_MAX_GAIN]. */
bool adcs_set_bdot_gain(float gain);

/* Backward-compatible B-dot enable: 0 -> ADCS_MODE_SAFE, non-zero -> ADCS_MODE_DETUMBLING. */
void adcs_set_bdot_enabled(uint8_t enabled);

/* Stores manual RW command used in ADCS_MODE_RW_MANUAL_TEST (mode 0..2, finite 3-axis target). */
bool adcs_set_rw_manual_cmd(uint8_t rw_mode, const float target[3]);

#ifdef __cplusplus
}
#endif

#endif /* ADCS_H */
