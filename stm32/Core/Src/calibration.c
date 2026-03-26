/**
 * calibration.c — Range calibration and soft limit enforcement
 */

#include "calibration.h"
#include "packets.h"
#include <string.h>

CalibrationData_t calib = {0};

/* ── Init ─────────────────────────────────────────────────────────────── */
void Calib_Init(void)
{
    memset(&calib, 0, sizeof(calib));
    calib.mode = CAL_MODE_MANUAL;
}

/* ── Save calibration points ──────────────────────────────────────────── */
void Calib_SaveMin(int32_t motor_steps, int32_t enc_counts)
{
    calib.min_steps   = motor_steps;
    calib.min_encoder = enc_counts;
    calib.min_saved   = 1u;
    calib.calibrated  = calib.min_saved && calib.max_saved;
    if (calib.calibrated) {
        /* Recompute ratio */
        int32_t ds = calib.max_steps   - calib.min_steps;
        int32_t de = calib.max_encoder - calib.min_encoder;
        if (de != 0)
            calib.steps_per_count_fp = (int32_t)(((int64_t)ds << 16) / de);
    }
}

void Calib_SaveMax(int32_t motor_steps, int32_t enc_counts)
{
    calib.max_steps   = motor_steps;
    calib.max_encoder = enc_counts;
    calib.max_saved   = 1u;
    calib.calibrated  = calib.min_saved && calib.max_saved;
    if (calib.calibrated) {
        int32_t ds = calib.max_steps   - calib.min_steps;
        int32_t de = calib.max_encoder - calib.min_encoder;
        if (de != 0)
            calib.steps_per_count_fp = (int32_t)(((int64_t)ds << 16) / de);
    }
}

/* ── Mode ─────────────────────────────────────────────────────────────── */
void Calib_SetMode(CalMode_t mode)
{
    calib.mode = mode;
}

void Calib_Reset(void)
{
    Calib_Init();
}

/* ── Limit check ──────────────────────────────────────────────────────── */
uint8_t Calib_IsAllowed(int32_t target_steps)
{
    if (calib.mode == CAL_MODE_MANUAL) return 1u;
    if (!calib.calibrated)             return 1u;   /* can't enforce without both points */

    int32_t lo = calib.min_steps;
    int32_t hi = calib.max_steps;
    if (lo > hi) { int32_t t = lo; lo = hi; hi = t; } /* handle reversed polarity */

    return (target_steps >= lo && target_steps <= hi) ? 1u : 0u;
}

/* ── Coordinate conversion ────────────────────────────────────────────── */
int32_t Calib_EncoderToSteps(int32_t enc_counts)
{
    if (!calib.calibrated) return enc_counts; /* no-op */
    int32_t delta_enc = enc_counts - calib.min_encoder;
    /* steps = delta_enc × (steps_per_count_fp / 65536) */
    return calib.min_steps + (int32_t)(((int64_t)delta_enc * calib.steps_per_count_fp) >> 16);
}

int32_t Calib_StepsToEncoder(int32_t steps)
{
    if (!calib.calibrated || calib.steps_per_count_fp == 0) return steps;
    int32_t delta_steps = steps - calib.min_steps;
    /* counts = delta_steps / (steps_per_count_fp / 65536) */
    return calib.min_encoder + (int32_t)(((int64_t)delta_steps << 16) / calib.steps_per_count_fp);
}

/* ── System flags for SPI response ───────────────────────────────────── */
uint8_t Calib_SysFlags(int32_t current_steps)
{
    uint8_t f = 0u;
    if (calib.calibrated)          f |= SYS_CALIBRATED;
    if (calib.mode == CAL_MODE_BOUNDED) f |= SYS_BOUNDED_MODE;

    if (calib.calibrated) {
        int32_t lo = calib.min_steps;
        int32_t hi = calib.max_steps;
        if (lo > hi) { int32_t t = lo; lo = hi; hi = t; }
        if (current_steps <= lo) f |= SYS_AT_MIN;
        if (current_steps >= hi) f |= SYS_AT_MAX;
    }
    return f;
}
