/**
 * control_loop.c — Closed-loop supervision for stepper + encoder system
 */

#include "control_loop.h"
#include "motor.h"
#include "encoder.h"
#include "calibration.h"
#include "packets.h"
#include "main.h"   /* HAL_GetTick()                                      */
#include <stdlib.h> /* abs()                                              */
#include <string.h>

/* ── Module state ─────────────────────────────────────────────────────── */
ControlLoop_t ctrl = {0};

/* ── Defaults ─────────────────────────────────────────────────────────── */
static const ControlParams_t DEFAULT_PARAMS = {
    .enabled              = 1u,
    .deadband_counts      = 4u,     /* ~0.15° at 600PPR + X4 + 15:1 ratio  */
    .max_error_counts     = 80u,    /* ~3° — beyond this = fault            */
    .max_correction_steps = 200u,
    .max_corrections      = 3u,
    .kp_fp8               = 256u,   /* Kp = 1.0 (256/256)                  */
};

/* ── Helpers ──────────────────────────────────────────────────────────── */

static inline int32_t clamp32(int32_t v, int32_t lo, int32_t hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/*
 * Convert encoder error (counts) → correction (motor steps) using the
 * calibrated ratio and the P gain.
 *   correction = round(error_counts × steps_per_count × Kp)
 */
static int32_t error_counts_to_steps(int32_t error_counts)
{
    if (!calib.calibrated) return 0;
    /* steps_per_count_fp is Q16.16 */
    int64_t steps_fp = (int64_t)error_counts * calib.steps_per_count_fp;
    int32_t steps    = (int32_t)(steps_fp >> 16);

    /* Apply P gain (kp_fp8 / 256) */
    steps = (int32_t)(((int64_t)steps * ctrl.params.kp_fp8) >> 8);
    return steps;
}

/*
 * Issue a correction move.  Re-uses Motor_ExecuteCommand to go through
 * the normal command path (range checks, trapezoidal profile, etc.).
 */
static void issue_correction(int32_t correction_steps)
{
    if (correction_steps == 0) return;

    correction_steps = clamp32(correction_steps,
                                -(int32_t)ctrl.params.max_correction_steps,
                                 (int32_t)ctrl.params.max_correction_steps);

    ctrl.last_correction_steps = correction_steps;
    ctrl.total_corrections++;
    ctrl.correction_count++;

    CommandPacket_t cmd = {
        .start           = CMD_START_BYTE,
        .command         = CMD_MOVE_REL,
        .target_position = correction_steps,
        .target_speed    = CTRL_CORRECTION_SPEED,
        .acceleration    = CTRL_CORRECTION_ACCEL,
        .mode_flags      = FLAG_RELATIVE,
    };
    /* Bypass CRC check — internal call */
    Motor_ExecuteCommand(&cmd);
    ctrl.state = CTRL_CORRECTING;
}

/* ── Stall detection ──────────────────────────────────────────────────── */
static void stall_check(void)
{
    uint32_t now = HAL_GetTick();
    if ((now - ctrl.stall_last_tick_ms) < CTRL_STALL_CHECK_MS) return;
    ctrl.stall_last_tick_ms = now;

    int32_t enc_now   = Encoder_GetPosition();
    int32_t enc_delta = abs(enc_now - ctrl.stall_enc_snapshot);
    ctrl.stall_enc_snapshot = enc_now;

    /*
     * Expected encoder delta over the check period:
     *   expected = (current_speed / steps_per_count) × (period_ms / 1000)
     *
     * Using Q16.16 steps_per_count_fp:
     *   expected_counts = (speed × period_ms × 65536)
     *                     / (steps_per_count_fp × 1000)
     */
    if (!calib.calibrated || calib.steps_per_count_fp == 0) return;

    int64_t num = (int64_t)motor.current_speed * CTRL_STALL_CHECK_MS * 65536LL;
    int64_t den = (int64_t)calib.steps_per_count_fp * 1000LL;
    int32_t expected = (int32_t)(num / den);
    if (expected < 1) return; /* too slow to measure reliably              */

    /* Stall if actual is below CTRL_STALL_MIN_RATIO % of expected */
    if ((enc_delta * 100u) < ((uint32_t)expected * CTRL_STALL_MIN_RATIO)) {
        Motor_Stop(1);  /* immediate stop */
        motor.error_flags |= ERR_STALL;
        ctrl.state = CTRL_FAULT;
    }
}

/* ── Position verification (runs once after move completes) ──────────── */
static void verify_position(void)
{
    if (!calib.calibrated) {
        ctrl.state = CTRL_IDLE;
        return;
    }

    int32_t enc_pos      = Encoder_GetPosition();
    int32_t expected_enc = Calib_StepsToEncoder(motor.current_position);
    int32_t error_counts = expected_enc - enc_pos;
    ctrl.last_error_counts = error_counts;

    int32_t abs_err = abs(error_counts);

    /* Within deadband — done */
    if (abs_err <= ctrl.params.deadband_counts) {
        ctrl.correction_count = 0;
        ctrl.state = CTRL_IDLE;
        return;
    }

    /* Error too large to correct — fault */
    if (abs_err > ctrl.params.max_error_counts) {
        motor.error_flags |= ERR_STALL;
        ctrl.state = CTRL_FAULT;
        return;
    }

    /* Too many retries — fault */
    if (ctrl.correction_count >= ctrl.params.max_corrections) {
        motor.error_flags |= ERR_STALL;
        ctrl.state = CTRL_FAULT;
        return;
    }

    /* Issue correction */
    int32_t corr_steps = error_counts_to_steps(error_counts);
    if (corr_steps == 0) {
        ctrl.state = CTRL_IDLE;
        return;
    }
    issue_correction(corr_steps);
}

/* ── Public API ───────────────────────────────────────────────────────── */

void ControlLoop_Init(void)
{
    memset(&ctrl, 0, sizeof(ctrl));
    ctrl.params = DEFAULT_PARAMS;
    ctrl.state  = CTRL_IDLE;
}

void ControlLoop_SetParams(const ControlParams_t *p)
{
    ctrl.params = *p;
}

void ControlLoop_ClearFault(void)
{
    ctrl.state            = CTRL_IDLE;
    ctrl.correction_count = 0;
    motor.error_flags    &= ~ERR_STALL;
}

/* Called by motor when a move begins */
void ControlLoop_OnMoveStart(void)
{
    if (!ctrl.params.enabled) return;
    ctrl.state               = CTRL_MONITORING;
    ctrl.stall_enc_snapshot  = Encoder_GetPosition();
    ctrl.stall_last_tick_ms  = HAL_GetTick();
}

/* Called by motor when it transitions to IDLE */
void ControlLoop_OnMoveComplete(void)
{
    if (!ctrl.params.enabled) {
        ctrl.state = CTRL_IDLE;
        return;
    }
    /* Only verify position moves; corrections also trigger this */
    ctrl.state = CTRL_VERIFYING;
}

/*
 * Main loop tick — no hard timing requirement.
 * Handles stall polling and state transitions.
 */
void ControlLoop_Tick(void)
{
    if (ctrl.state == CTRL_FAULT) return;

    switch (ctrl.state) {
    case CTRL_MONITORING:
        /* Motor is moving: check for stall periodically */
        if (motor.state != MOTOR_IDLE) {
            stall_check();
        } else {
            /* Motor finished while we were monitoring */
            ctrl.state = CTRL_VERIFYING;
        }
        break;

    case CTRL_VERIFYING:
        /* Motor is idle: verify final position */
        verify_position();
        break;

    case CTRL_CORRECTING:
        /* Wait for correction move to complete */
        if (motor.state == MOTOR_IDLE) {
            ctrl.state = CTRL_VERIFYING; /* re-verify after correction */
        }
        break;

    default:
        break;
    }
}

/* Sys-flags contribution for SPI response */
uint8_t ControlLoop_SysFlags(void)
{
    uint8_t f = 0u;
    if (ctrl.params.enabled)      f |= SYS_CTRL_ENABLED;
    if (ctrl.state == CTRL_FAULT) f |= SYS_CTRL_FAULT;
    if (ctrl.state == CTRL_CORRECTING ||
        ctrl.state == CTRL_VERIFYING)  f |= SYS_CTRL_BUSY;
    return f;
}
