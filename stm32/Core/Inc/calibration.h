/**
 * calibration.h — Range calibration and soft limit system
 *
 * Calibration procedure (driven from Jetson):
 *   1. CMD_SYNC          — zero both motor steps and encoder
 *   2. CMD_SAVE_MIN      — store current position as minimum limit
 *   3. (move to max pos) — via normal move commands
 *   4. CMD_SAVE_MAX      — store current position as maximum limit
 *   5. CMD_SET_MODE(1)   — enable BOUNDED mode
 *
 * In BOUNDED mode every move command is validated against [min, max].
 * Rejected moves set ERR_LIMIT and leave motor in IDLE.
 *
 * The steps_per_count ratio is computed automatically once both min and
 * max are saved, using the simultaneously recorded motor step and encoder
 * count at each calibration point.
 *
 * Persistence:
 *   CalibrationData_t is stored in SRAM. A dedicated flash-save call
 *   (Calib_SaveToFlash / Calib_LoadFromFlash) can be added in Task 3.
 *   The structure is kept plain-C copyable for this reason.
 */

#pragma once
#include <stdint.h>

typedef enum {
    CAL_MODE_MANUAL  = 0,   /* no limits enforced; full range allowed    */
    CAL_MODE_BOUNDED = 1,   /* motion restricted to [min_steps, max_steps]*/
} CalMode_t;

typedef struct {
    /* Calibration points in motor step space */
    int32_t  min_steps;
    int32_t  max_steps;

    /* Corresponding encoder counts at those points */
    int32_t  min_encoder;
    int32_t  max_encoder;

    /*
     * Ratio: motor steps per encoder count (signed — handles direction).
     * Computed when both points are saved.
     * Stored as fixed-point Q16.16 for integer math.
     */
    int32_t  steps_per_count_fp;   /* × 65536 */

    uint8_t  min_saved;     /* 1 = min has been recorded                 */
    uint8_t  max_saved;     /* 1 = max has been recorded                 */
    uint8_t  calibrated;    /* 1 = both saved → ratio valid              */
    CalMode_t mode;
} CalibrationData_t;

extern CalibrationData_t calib;

/* ── API ──────────────────────────────────────────────────────────────── */
void    Calib_Init(void);
void    Calib_SaveMin(int32_t motor_steps, int32_t enc_counts);
void    Calib_SaveMax(int32_t motor_steps, int32_t enc_counts);
void    Calib_SetMode(CalMode_t mode);
void    Calib_Reset(void);

/*
 * Check whether a target_steps value is within the calibrated range.
 * Returns 1 (allowed) or 0 (rejected — sets ERR_LIMIT).
 * Always returns 1 in MANUAL mode or when not yet calibrated.
 */
uint8_t Calib_IsAllowed(int32_t target_steps);

/* Coordinate conversion (requires calibrated == 1) */
int32_t Calib_EncoderToSteps(int32_t enc_counts);
int32_t Calib_StepsToEncoder(int32_t steps);

/* System flag bitmask for the SPI response */
uint8_t Calib_SysFlags(int32_t current_steps);
