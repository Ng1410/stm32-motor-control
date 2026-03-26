/**
 * persistent_state.h — Non-volatile state storage
 *
 * Storage backend (choose one in CubeMX / persistent_state.c):
 *
 *   A) Backup SRAM (preferred on STM32F4xx):
 *      - 4 KB at 0x40024000, retained while Vbat present
 *      - Enable: RCC→ Backup SRAM clock, PWR→ Backup SRAM regulator
 *      - CubeMX: System Core → RCC → Backup domain (enable), PWR → BkpReg ON
 *
 *   B) Flash (last sector, fallback — survives power loss without Vbat):
 *      - STM32F411: Sector 7 at 0x08060000, 128 KB
 *      - Uses HAL_FLASH_Program (word-by-word write)
 *      - Limited write cycles (~10k) — only write on fault/shutdown
 *
 * The magic word + CRC-8 guard against reading stale/corrupted data.
 */

#pragma once
#include <stdint.h>
#include "calibration.h"  /* CalibrationData_t                           */

#define PERSIST_MAGIC   0xA55A4321UL
#define PERSIST_VERSION 0x01u

typedef struct __attribute__((packed)) {
    uint32_t  magic;              /* PERSIST_MAGIC                         */
    uint8_t   version;

    /* Last known good motor state */
    int32_t   last_position;     /* motor steps                           */
    int32_t   last_encoder;      /* encoder counts                        */

    /* Calibration snapshot */
    int32_t   cal_min_steps;
    int32_t   cal_max_steps;
    int32_t   cal_min_encoder;
    int32_t   cal_max_encoder;
    int32_t   cal_steps_per_count_fp;  /* Q16.16                          */
    uint8_t   cal_valid;

    /* Fault history */
    uint16_t  fault_history;     /* bitmask — faults seen since last clear*/
    uint8_t   fault_count;       /* total fault events                    */
    uint8_t   reset_reason;      /* 0=clean 1=watchdog 2=fault 3=power    */

    uint8_t   crc;               /* CRC-8 over bytes [0 .. sizeof-2]      */
} PersistentState_t;

/* ── Reset reason codes ───────────────────────────────────────────────── */
#define RESET_CLEAN     0x00u    /* normal CMD_DISABLE shutdown            */
#define RESET_WATCHDOG  0x01u    /* IWDG or WWDG fired                     */
#define RESET_FAULT     0x02u    /* fault_manager triggered reset          */
#define RESET_POWER     0x03u    /* power loss / brown-out                 */

extern PersistentState_t persist;

/* ── API ──────────────────────────────────────────────────────────────── */
void    Persist_Init(void);            /* load + validate on boot           */
void    Persist_Save(uint8_t reason);  /* write to SRAM/flash               */
void    Persist_ClearFaults(void);
void    Persist_RecordFault(uint16_t fault_bits);
uint8_t Persist_IsValid(void);         /* 1 = valid data loaded             */
