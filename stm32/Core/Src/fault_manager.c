/**
 * fault_manager.c — Fault detection, severity classification, safe state
 */

#include "fault_manager.h"
#include "persistent_state.h"
#include "motor.h"
#include "encoder.h"
#include "calibration.h"
#include "control_loop.h"
#include "uart_comm.h"
#include "packets.h"
#include "main.h"       /* HAL_GPIO_ReadPin, HAL_GetTick                  */
#include <string.h>

FaultMgr_t fm = {0};

/* ── Severity table ───────────────────────────────────────────────────── */
FaultSeverity_t FaultMgr_Severity(uint16_t bits)
{
    if (bits & (FAULT_OVERCURRENT | FAULT_ENCODER_JUMP))
        return SEV_CRITICAL;

    if (bits & (FAULT_MOTOR_STALL | FAULT_ENCODER_STUCK |
                FAULT_COMM_TIMEOUT | FAULT_LIMIT_VIOLATED))
        return SEV_ERROR;

    if (bits & (FAULT_COMM_CRC | FAULT_LOW_VOLTAGE))
        return SEV_WARNING;

    return SEV_NONE;
}

/* ── Enter safe state ─────────────────────────────────────────────────── */
static void enter_error(uint16_t fault)
{
    Motor_Stop(1);                       /* immediate stop                 */
    motor.error_flags |= (uint8_t)(fault & 0xFFu);
    fm.active_faults  |= fault;
    fm.sticky_faults  |= fault;
    fm.fault_count++;
    fm.safe_state      = SAFE_ERROR;
    Persist_RecordFault(fault);
}

static void enter_critical(uint16_t fault)
{
    Motor_Disable();                     /* de-assert ENA                  */
    fm.active_faults |= fault;
    fm.sticky_faults |= fault;
    fm.fault_count++;
    fm.safe_state     = SAFE_CRITICAL;
    Persist_Save(RESET_FAULT);          /* snapshot position + calib      */
    Persist_RecordFault(fault);
    /* Do NOT stop refreshing IWDG — let main loop continue to run so     */
    /* we can still respond to CMD_SAFE_RESET via UART.                   */
}

/* ── Fault detection helpers ──────────────────────────────────────────── */

static void check_comm(void)
{
    uint32_t ms = UartComm_MsSinceLastFrame();

    /* Severe UART silence (10× the motor watchdog period) */
    if (ms > FM_SPI_CRITICAL_MS) {
        if (!(fm.active_faults & FAULT_COMM_TIMEOUT))
            enter_error(FAULT_COMM_TIMEOUT);
    }

    /* Consecutive CRC errors */
    if (fm.crc_error_streak >= FM_MAX_CRC_ERRORS) {
        if (!(fm.active_faults & FAULT_COMM_CRC))
            enter_error(FAULT_COMM_CRC);
    }
}

static void check_encoder(void)
{
    int32_t enc_now   = Encoder_GetPosition();
    int32_t steps_now = motor.current_position;

    int32_t enc_delta   = enc_now   - fm.enc_prev;
    int32_t steps_delta = steps_now - fm.steps_prev;

    fm.enc_prev   = enc_now;
    fm.steps_prev = steps_now;

    /* Encoder jump: sudden discontinuity unrelated to motor motion.
     * Only check when motor is above minimum speed (noise floor).
     */
    if (motor.current_speed >= FM_ENC_JUMP_MIN_SPEED && calib.calibrated) {
        /* Expected encoder delta from motor steps */
        int64_t exp_enc_fp = (int64_t)steps_delta * 65536LL;
        int32_t exp_enc    = (int32_t)(exp_enc_fp / calib.steps_per_count_fp);
        int32_t jump       = enc_delta - exp_enc;

        if (jump < 0) jump = -jump;

        if (jump > (int32_t)FM_ENC_JUMP_COUNTS) {
            motor.error_flags |= ERR_ENCODER_JUMP;
            enter_critical(FAULT_ENCODER_JUMP);  /* hardware problem     */
        }
    }

    /* Encoder stuck / stall — promoted from control_loop */
    if (ctrl.state == CTRL_FAULT &&
        !(fm.active_faults & FAULT_MOTOR_STALL)) {
        enter_error(FAULT_MOTOR_STALL | FAULT_ENCODER_STUCK);
    }
}

static void check_limits(void)
{
    if (!calib.calibrated || calib.mode == CAL_MODE_MANUAL) return;

    int32_t pos = motor.current_position;
    int32_t lo  = calib.min_steps < calib.max_steps
                  ? calib.min_steps : calib.max_steps;
    int32_t hi  = calib.min_steps < calib.max_steps
                  ? calib.max_steps : calib.min_steps;

    /* Margin: 5% of total range */
    int32_t margin = (hi - lo) / 20;

    if ((pos < lo - margin || pos > hi + margin) &&
        !(fm.active_faults & FAULT_LIMIT_VIOLATED)) {
        enter_error(FAULT_LIMIT_VIOLATED);
    }
}

static void check_overcurrent(void)
{
#if FM_OC_ENABLED
    /* TB6600 ALM pin is active LOW */
    if (HAL_GPIO_ReadPin(FM_OC_PORT, FM_OC_PIN) == GPIO_PIN_RESET) {
        motor.error_flags |= ERR_OVERCURRENT;
        enter_critical(FAULT_OVERCURRENT);
    }
#endif
}

/* ── Public API ───────────────────────────────────────────────────────── */

void FaultMgr_Init(void)
{
    memset(&fm, 0, sizeof(fm));
    fm.enc_prev   = Encoder_GetPosition();
    fm.steps_prev = motor.current_position;

    /* Restore last known position from persistent state if valid */
    if (Persist_IsValid() && persist.last_position != 0) {
        /* Suggest re-homing if position is non-zero — user must confirm */
        /* For now: trust persisted position (user can CMD_SYNC to override) */
        motor.current_position = persist.last_position;
        fm.sticky_faults = persist.fault_history;
    }

    /* Detect warm-boot after watchdog reset (RCC reset flags) */
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDG1RST)) {
        Persist_Save(RESET_WATCHDOG);
        fm.sticky_faults |= FAULT_COMM_TIMEOUT;  /* IWDG likely from comm loss */
        __HAL_RCC_CLEAR_RESET_FLAGS();
    }
}

void FaultMgr_OnFrame(uint8_t crc_ok)
{
    if (crc_ok) {
        fm.crc_error_streak = 0u;

        /* First good frame after comm timeout → clear that fault */
        if (fm.active_faults & FAULT_COMM_TIMEOUT) {
            fm.active_faults &= ~FAULT_COMM_TIMEOUT;
            if (fm.safe_state == SAFE_ERROR)
                fm.safe_state = SAFE_NORMAL;
        }
    } else {
        if (fm.crc_error_streak < 0xFFu)
            fm.crc_error_streak++;
    }
}

void FaultMgr_Tick(void)
{
    if (fm.safe_state == SAFE_CRITICAL) {
        /* In critical state: motor is disabled, just keep SPI alive     */
        /* IWDG is still kicked in main loop                             */
        return;
    }

    check_comm();
    check_encoder();
    check_limits();
    check_overcurrent();
}

void FaultMgr_SafeReset(void)
{
    if (fm.safe_state == SAFE_CRITICAL) {
        /* Cannot recover in-place from critical — require hardware reset */
        /* Trigger watchdog reset by stopping IWDG refresh               */
        /* (User must issue CMD_SAFE_RESET twice to confirm)             */
        static uint8_t confirm = 0;
        if (++confirm >= 2u) {
            while (1) {} /* let IWDG fire                                 */
        }
        return;
    }

    /* ERROR recovery: clear active faults and resume normal operation   */
    fm.active_faults      = FAULT_NONE;
    fm.crc_error_streak   = 0u;
    fm.safe_state         = SAFE_NORMAL;
    motor.error_flags     = ERR_NONE;
    ControlLoop_ClearFault();
}

void FaultMgr_ClearHistory(void)
{
    fm.sticky_faults = FAULT_NONE;
    fm.fault_count   = 0u;
    Persist_ClearFaults();
}

uint8_t FaultMgr_SysFlag(void)
{
    return (fm.safe_state != SAFE_NORMAL) ? SYS_SAFE_STATE : 0u;
}
