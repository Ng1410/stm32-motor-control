/**
 * fault_manager.h — Fault detection, classification and safe-state machine
 *
 * Fault detection sources:
 *   ┌──────────────────┬──────────────┬────────────────────────────────┐
 *   │ Fault            │ Source       │ Detection                      │
 *   ├──────────────────┼──────────────┼────────────────────────────────┤
 *   │ SPI_TIMEOUT      │ spi_slave    │ MsSinceLastFrame > 2000        │
 *   │ SPI_CRC          │ spi_slave    │ consecutive CRC errors > max   │
 *   │ ENCODER_STUCK    │ control_loop │ CTRL_FAULT + stall             │
 *   │ ENCODER_JUMP     │ encoder      │ Δenc >> expected from steps    │
 *   │ MOTOR_STALL      │ control_loop │ CTRL_FAULT after correction    │
 *   │ LIMIT_VIOLATED   │ calibration  │ position outside [min, max]    │
 *   │ OVERCURRENT      │ GPIO (ALM)   │ TB6600 alarm pin active (LOW)  │
 *   └──────────────────┴──────────────┴────────────────────────────────┘
 *
 * Severity levels and default actions:
 *   WARNING  → log only, continue operation
 *   ERROR    → motor ESTOP, wait for CMD_SAFE_RESET
 *   CRITICAL → motor DISABLE, persist state, require hardware reset
 *
 * Safe state machine:
 *
 *   NORMAL ──(fault)──→ ERROR ──(CMD_SAFE_RESET)──→ NORMAL
 *     │                                               ↑
 *     └──(critical fault)──→ CRITICAL ──(reset)──────┘
 *
 * TB6600 overcurrent wiring:
 *   TB6600 ALM+ → STM32 PB2 (GPIO_Input, internal pull-up)
 *   TB6600 ALM- → GND
 *   Active LOW when TB6600 detects overcurrent or driver fault.
 *   (Not all TB6600 clones have ALM; leave NC if unavailable.)
 */

#pragma once
#include <stdint.h>

/* ── Fault codes (bitmask) ────────────────────────────────────────────── */
#define FAULT_NONE             0x0000u
#define FAULT_SPI_TIMEOUT      (1u <<  0)
#define FAULT_SPI_CRC          (1u <<  1)
#define FAULT_ENCODER_STUCK    (1u <<  2)
#define FAULT_ENCODER_JUMP     (1u <<  3)
#define FAULT_MOTOR_STALL      (1u <<  4)
#define FAULT_LIMIT_VIOLATED   (1u <<  5)
#define FAULT_OVERCURRENT      (1u <<  6)
#define FAULT_LOW_VOLTAGE      (1u <<  7)   /* reserved / future ADC use   */

/* ── Severity ─────────────────────────────────────────────────────────── */
typedef enum {
    SEV_NONE     = 0,
    SEV_WARNING  = 1,
    SEV_ERROR    = 2,
    SEV_CRITICAL = 3,
} FaultSeverity_t;

/* ── Safe states ──────────────────────────────────────────────────────── */
typedef enum {
    SAFE_NORMAL   = 0,   /* all systems nominal                           */
    SAFE_ERROR,          /* motion stopped, waiting for CMD_SAFE_RESET    */
    SAFE_CRITICAL,       /* motor disabled, persist saved, need HW reset  */
} SafeState_t;

/* ── Overcurrent GPIO ─────────────────────────────────────────────────── */
#define FM_OC_PORT        GPIOB
#define FM_OC_PIN         GPIO_PIN_2    /* TB6600 ALM → PB2 (active LOW)  */
#define FM_OC_ENABLED     0u            /* set to 1 when ALM is wired      */

/* ── Thresholds ───────────────────────────────────────────────────────── */
#define FM_MAX_CRC_ERRORS      5u       /* consecutive CRC errors before fault */
#define FM_SPI_CRITICAL_MS     2000u    /* ms of silence → SPI_TIMEOUT fault   */
#define FM_ENC_JUMP_COUNTS     200u     /* max plausible encoder delta / step   */
#define FM_ENC_JUMP_MIN_SPEED  50u      /* steps/s — only check above this      */

/* ── Module state ─────────────────────────────────────────────────────── */
typedef struct {
    SafeState_t   safe_state;
    uint16_t      active_faults;    /* current fault bitmask               */
    uint16_t      sticky_faults;    /* faults seen this session            */
    uint8_t       crc_error_streak; /* consecutive CRC errors              */
    int32_t       enc_prev;         /* previous encoder for jump detection */
    int32_t       steps_prev;       /* previous motor steps                */
    uint32_t      fault_count;      /* lifetime fault event counter        */
} FaultMgr_t;

extern FaultMgr_t fm;

/* ── API ──────────────────────────────────────────────────────────────── */
void             FaultMgr_Init(void);
void             FaultMgr_Tick(void);          /* call from main loop      */
void             FaultMgr_OnSpiFrame(uint8_t crc_ok);
void             FaultMgr_SafeReset(void);     /* handle CMD_SAFE_RESET    */
void             FaultMgr_ClearHistory(void);  /* handle CMD_CLEAR_FAULTS  */
FaultSeverity_t  FaultMgr_Severity(uint16_t fault_bits);
uint8_t          FaultMgr_SysFlag(void);       /* SYS_SAFE_STATE if needed */
