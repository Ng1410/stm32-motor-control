/**
 * packets.h — SPI packet definitions (shared between STM32 and Jetson)
 *
 * Packet size: 16 bytes in both directions (full-duplex SPI).
 * Byte order:  little-endian (native ARM + x86).
 *
 * Flow:
 *   Jetson asserts NSS → clocks 16 bytes out (command) + reads 16 bytes (response)
 *   STM32 receives command, prepares response for the NEXT transfer
 *   → 1-frame latency on response (acceptable for motor control)
 */

#pragma once
#include <stdint.h>

/* ── Framing ──────────────────────────────────────────────────────────── */
#define SPI_PACKET_SIZE     16u
#define CMD_START_BYTE      0xAAu
#define RSP_START_BYTE      0x55u

/* ── Commands ─────────────────────────────────────────────────────────── */
typedef enum __attribute__((packed)) {
    CMD_NOP          = 0x00,  /* no-op / poll status                     */
    CMD_MOVE_ABS     = 0x01,  /* move to absolute step position          */
    CMD_MOVE_REL     = 0x02,  /* move relative N steps                   */
    CMD_SET_VELOCITY = 0x03,  /* velocity mode: run at target_speed      */
    CMD_STOP         = 0x04,  /* decelerate and stop                     */
    CMD_ESTOP        = 0x05,  /* immediate stop (no decel)               */
    CMD_ENABLE       = 0x06,  /* assert ENA pin                          */
    CMD_DISABLE      = 0x07,  /* de-assert ENA pin                       */
    CMD_SYNC         = 0x08,  /* zero motor steps + encoder counts       */
    /* ── Calibration commands (Task 2) ─────────────────────────────── */
    CMD_SAVE_MIN     = 0x09,  /* store current pos as min (soft) limit   */
    CMD_SAVE_MAX     = 0x0A,  /* store current pos as max (soft) limit   */
    CMD_SET_MODE     = 0x0B,  /* target_position: 0=MANUAL 1=BOUNDED     */
    CMD_GET_CALIB    = 0x0C,  /* response carries min/max in extra fields*/
    /* ── Control loop commands (Task 3) ────────────────────────────── */
    CMD_CTRL_ENABLE  = 0x0D,  /* target_position: 0=disable 1=enable     */
    CMD_CTRL_PARAMS  = 0x0E,  /* set control params — see field reuse ↓  */
                              /*   target_position[15:0] = deadband_counts*/
                              /*   target_position[31:16]= max_err_counts */
                              /*   target_speed           = max_corr_steps*/
                              /*   acceleration           = kp_fp8 (×256) */
                              /*   mode_flags[3:0]        = max_corrections*/
    CMD_CTRL_CLEAR   = 0x0F,  /* clear CTRL_FAULT state                  */
    /* ── Fault / safety commands (Task 6) ──────────────────────────── */
    CMD_GET_FAULTS   = 0x10,  /* response: pos=fault_history extra=count */
    CMD_CLEAR_FAULTS = 0x11,  /* clear persistent fault history          */
    CMD_SAFE_RESET   = 0x12,  /* graceful re-init from safe state        */
} MotorCommand_t;

/* ── Mode flags (CommandPacket_t.mode_flags) ──────────────────────────── */
#define FLAG_RELATIVE       (1u << 0)  /* position is relative             */
#define FLAG_VELOCITY_MODE  (1u << 1)  /* run in velocity mode             */

/* ── Status byte (ResponsePacket_t.status) ───────────────────────────── */
#define STATUS_IDLE         0x00u
#define STATUS_ACCEL        0x01u
#define STATUS_CONST        0x02u
#define STATUS_DECEL        0x03u
#define STATUS_STOPPING     0x04u
#define STATUS_DISABLED     0x10u
#define STATUS_ERROR        0x80u

/* ── Error flags (ResponsePacket_t.error_flags) ──────────────────────── */
#define ERR_NONE            0x00u
#define ERR_CRC             (1u << 0)
#define ERR_WATCHDOG        (1u << 1)
#define ERR_OVERRUN         (1u << 2)
#define ERR_INVALID_CMD     (1u << 3)
#define ERR_STALL           (1u << 4)
#define ERR_LIMIT           (1u << 5)  /* move rejected: outside cal range */

/* ── System flags (ResponsePacket_t.sys_flags) ────────────────────────── */
#define SYS_CALIBRATED      (1u << 0)  /* min + max both saved             */
#define SYS_BOUNDED_MODE    (1u << 1)  /* soft limits active               */
#define SYS_AT_MIN          (1u << 2)  /* at or past min limit             */
#define SYS_AT_MAX          (1u << 3)  /* at or past max limit             */
#define SYS_CTRL_ENABLED    (1u << 4)  /* closed-loop control active       */
#define SYS_CTRL_BUSY       (1u << 5)  /* verifying or correcting          */
#define SYS_CTRL_FAULT      (1u << 6)  /* unrecoverable ctrl error         */
#define SYS_SAFE_STATE      (1u << 7)  /* fault manager: safe/recovery mode*/

/* ── Extended error flags — fault_manager faults in error_flags ───────── */
#define ERR_ENCODER_JUMP    (1u << 6)  /* encoder discontinuity detected   */
#define ERR_OVERCURRENT     (1u << 7)  /* TB6600 alarm pin asserted        */

/* ── Command packet: Jetson → STM32 (16 bytes) ────────────────────────── */
typedef struct __attribute__((packed)) {
    uint8_t  start;            /* 0xAA                                   */
    uint8_t  command;          /* MotorCommand_t                         */
    int32_t  target_position;  /* steps  (abs position or relative)      */
    uint16_t target_speed;     /* steps/s  (0 = keep current)            */
    uint16_t acceleration;     /* steps/s² (0 = keep current)            */
    uint8_t  mode_flags;       /* FLAG_xxx bitmask                       */
    uint8_t  _reserved[4];
    uint8_t  crc;              /* CRC-8 over bytes [0..14]               */
} CommandPacket_t;             /* total = 16 bytes                       */

/*
 * Response packet: STM32 → Jetson (16 bytes)
 *
 * Normal mode  → current_position = motor steps, extra = encoder counts
 * CMD_GET_CALIB→ current_position = min_steps,   extra = max_steps
 *                sys_flags carries SYS_CALIBRATED to distinguish
 */
typedef struct __attribute__((packed)) {
    uint8_t  start;            /* 0x55                                   */
    uint8_t  status;           /* STATUS_xxx                             */
    int32_t  current_position; /* motor steps (or min_steps on GET_CALIB)*/
    uint16_t current_speed;    /* steps/s                                */
    uint8_t  error_flags;      /* ERR_xxx bitmask                        */
    int32_t  extra;            /* encoder counts (or max_steps on GET_CALIB)*/
    uint8_t  sys_flags;        /* SYS_xxx bitmask                        */
    uint8_t  _reserved;
    uint8_t  crc;              /* CRC-8 over bytes [0..14]               */
} ResponsePacket_t;            /* 1+1+4+2+1+4+1+1+1 = 16 bytes          */

/* static assert — catches accidental padding */
_Static_assert(sizeof(CommandPacket_t)  == SPI_PACKET_SIZE, "CommandPacket size mismatch");
_Static_assert(sizeof(ResponsePacket_t) == SPI_PACKET_SIZE, "ResponsePacket size mismatch");

/* ── CRC-8 (poly 0x07, init 0x00) ────────────────────────────────────── */
uint8_t crc8(const uint8_t *data, uint8_t len);
