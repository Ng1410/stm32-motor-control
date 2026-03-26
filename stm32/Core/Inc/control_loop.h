/**
 * control_loop.h — Closed-loop position control with stall detection
 *
 * Architecture
 * ────────────
 * Stepper motors are open-loop by nature; this module adds a supervision
 * layer using the output-shaft encoder.  Two independent mechanisms run:
 *
 *  1. STALL DETECTION (during motion)
 *     Every CTRL_STALL_CHECK_MS milliseconds the encoder delta is
 *     compared to the expected delta for the current motor speed.
 *     If the shaft is not moving while the motor is commanded to move,
 *     a stall is declared and the motor is emergency-stopped.
 *
 *  2. POSITION VERIFICATION + CORRECTION (after motion)
 *     When the motor reaches IDLE the encoder-derived position is
 *     compared to the commanded target.  If the error exceeds
 *     params.deadband_counts a correction move is issued (up to
 *     params.max_corrections retries).  A P-controller maps encoder
 *     error → correction steps:
 *
 *       correction_steps = round(error_counts × steps_per_count × Kp)
 *
 *     Kp = 1.0 is the natural choice (correct exactly what the encoder
 *     measured).  Values < 1 give under-correction (conservative),
 *     values > 1 over-correct and may oscillate.
 *
 * Prerequisite: calibration must be done (calib.calibrated == 1).
 * Without the steps_per_count ratio the module stays passive.
 *
 * Call sites
 * ──────────
 *   ControlLoop_Init()          — once at startup
 *   ControlLoop_Tick()          — from main loop (no hard timing req.)
 *   ControlLoop_OnMoveComplete()— called by Motor_StepISR when ISR → IDLE
 */

#pragma once
#include <stdint.h>

/* ── Stall detection ──────────────────────────────────────────────────── */
#define CTRL_STALL_CHECK_MS     50u    /* encoder poll period during motion */
#define CTRL_STALL_MIN_RATIO    25u    /* % of expected delta — below = stall*/

/* ── Correction defaults ──────────────────────────────────────────────── */
#define CTRL_CORRECTION_SPEED   200u   /* steps/s for correction moves      */
#define CTRL_CORRECTION_ACCEL   400u   /* steps/s²                          */

/* ── Tunable parameters (can be updated via CMD_SET_CTRL_PARAMS) ───────── */
typedef struct {
    uint8_t  enabled;              /* 0 = passive monitor, 1 = active loop  */
    uint16_t deadband_counts;      /* encoder counts — ignore smaller errors */
    uint16_t max_error_counts;     /* above this → ERR_STALL, no correction  */
    uint16_t max_correction_steps; /* clamp magnitude of each correction     */
    uint8_t  max_corrections;      /* retries before declaring FAULT         */
    uint16_t kp_fp8;               /* P gain × 256  (256 = Kp 1.0)          */
} ControlParams_t;

/* ── Runtime state ────────────────────────────────────────────────────── */
typedef enum {
    CTRL_IDLE        = 0,
    CTRL_MONITORING,      /* move in progress, watching for stall          */
    CTRL_VERIFYING,       /* move done, checking position error            */
    CTRL_CORRECTING,      /* correction move in progress                   */
    CTRL_FAULT,           /* unrecoverable error — requires CMD_CTRL_CLEAR */
} CtrlState_t;

typedef struct {
    CtrlState_t  state;
    ControlParams_t params;

    /* stall detection bookkeeping */
    int32_t   stall_enc_snapshot;  /* encoder position at last check tick   */
    uint32_t  stall_last_tick_ms;
    int32_t   stall_expected_delta;/* expected enc counts over check period  */

    /* correction bookkeeping */
    uint8_t   correction_count;
    int32_t   last_error_counts;   /* for telemetry                         */
    int32_t   last_correction_steps;
    uint32_t  total_corrections;   /* lifetime counter                      */
} ControlLoop_t;

extern ControlLoop_t ctrl;

/* ── API ──────────────────────────────────────────────────────────────── */
void    ControlLoop_Init(void);
void    ControlLoop_Tick(void);           /* call from main loop             */
void    ControlLoop_OnMoveStart(void);    /* called by motor when move begins*/
void    ControlLoop_OnMoveComplete(void); /* called by motor when IDLE       */
void    ControlLoop_SetParams(const ControlParams_t *p);
void    ControlLoop_ClearFault(void);
uint8_t ControlLoop_SysFlags(void);       /* bits for SPI response           */
