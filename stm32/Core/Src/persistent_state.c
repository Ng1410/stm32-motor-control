/**
 * persistent_state.c — Backup SRAM persistence (falls back to zero-init)
 *
 * To enable Backup SRAM on STM32F4xx add to SystemClock_Config() or
 * user_init() BEFORE calling Persist_Init():
 *
 *   __HAL_RCC_PWR_CLK_ENABLE();
 *   HAL_PWR_EnableBkupAccess();
 *   __HAL_RCC_BKPSRAM_CLK_ENABLE();
 *   HAL_PWREx_EnableBkupReg();   // keeps SRAM powered from Vbat
 *
 * Without those calls the struct lives in normal SRAM and is lost on reset.
 * The CRC + magic guard makes this safe in both configurations.
 */

#include "persistent_state.h"
#include "packets.h"        /* crc8()                                     */
#include "calibration.h"
#include "motor.h"
#include "encoder.h"
#include <string.h>

/* ── Backup SRAM mapping ──────────────────────────────────────────────── */
#ifdef USE_BACKUP_SRAM
  #define BSRAM_BASE  ((uint8_t *) 0x40024000UL)
  static PersistentState_t * const _store =
      (PersistentState_t *)BSRAM_BASE;
#else
  /* Regular SRAM fallback (compile with -DUSE_BACKUP_SRAM to use BSRAM) */
  static PersistentState_t _sram_store;
  static PersistentState_t * const _store = &_sram_store;
#endif

/* Exported copy (used by rest of firmware) */
PersistentState_t persist;

/* ── Helpers ──────────────────────────────────────────────────────────── */
static uint8_t _calc_crc(const PersistentState_t *s)
{
    return crc8((const uint8_t *)s, sizeof(PersistentState_t) - 1u);
}

static uint8_t _validate(const PersistentState_t *s)
{
    return (s->magic   == PERSIST_MAGIC    &&
            s->version == PERSIST_VERSION  &&
            s->crc     == _calc_crc(s)) ? 1u : 0u;
}

/* ── Public API ───────────────────────────────────────────────────────── */

void Persist_Init(void)
{
    if (_validate(_store)) {
        persist = *_store;   /* load valid data                           */
    } else {
        /* First boot or corrupt data — start clean                      */
        memset(&persist, 0, sizeof(persist));
        persist.magic   = PERSIST_MAGIC;
        persist.version = PERSIST_VERSION;
    }
}

void Persist_Save(uint8_t reason)
{
    persist.magic     = PERSIST_MAGIC;
    persist.version   = PERSIST_VERSION;
    persist.reset_reason = reason;

    /* Snapshot current position */
    persist.last_position = motor.current_position;
    persist.last_encoder  = Encoder_GetPosition();

    /* Snapshot calibration */
    persist.cal_valid              = calib.calibrated;
    persist.cal_min_steps          = calib.min_steps;
    persist.cal_max_steps          = calib.max_steps;
    persist.cal_min_encoder        = calib.min_encoder;
    persist.cal_max_encoder        = calib.max_encoder;
    persist.cal_steps_per_count_fp = calib.steps_per_count_fp;

    persist.crc = _calc_crc(&persist);
    *_store = persist;   /* write to BSRAM (or SRAM fallback)            */
}

void Persist_RecordFault(uint16_t fault_bits)
{
    persist.fault_history |= fault_bits;
    persist.fault_count++;
    persist.crc = _calc_crc(&persist);
    *_store = persist;
}

void Persist_ClearFaults(void)
{
    persist.fault_history = 0u;
    persist.fault_count   = 0u;
    persist.crc = _calc_crc(&persist);
    *_store = persist;
}

uint8_t Persist_IsValid(void)
{
    return _validate(_store);
}
