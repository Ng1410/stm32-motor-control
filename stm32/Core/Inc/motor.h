/**
 * motor.h — Timer-based stepper motor control with trapezoidal profile
 *
 * Hardware assumptions (STM32F411 Blackpill):
 *   TIM2 CH1  → PA0  STEP  (PWM, 5 µs pulse)
 *   PB0       → DIR
 *   PB1       → ENA  (active-LOW for TB6600)
 *
 * TIM2 config (set in CubeMX):
 *   - Clock: APB1 × 2 = 84 MHz (STM32F411 @ 96 MHz with /2 APB1)
 *   - Prescaler: 83  → 1 MHz timer clock (1 µs / tick)
 *   - ARR: set at runtime to control speed
 *   - CCR1: 5  → 5 µs STEP pulse width
 *   - Mode: PWM mode 1
 *   - Update interrupt: enabled  (fires once per step)
 */

#pragma once
#include <stdint.h>
#include "packets.h"

/* ── GPIO helpers ────────────────────────────────────────────────────────
 * Matches original TB6600 wiring: DIR=PB1, ENA=PB2.
 * STEP is now TIM2_CH1 on PA0 (was GPIO PB0 in old simple code).
 * Move the STEP wire from PB0 → PA0 if upgrading from old firmware. */
#define MOTOR_DIR_PORT   GPIOB
#define MOTOR_DIR_PIN    GPIO_PIN_1   /* PB1 — TB6600 DIR                 */
#define MOTOR_ENA_PORT   GPIOB
#define MOTOR_ENA_PIN    GPIO_PIN_2   /* PB2 — TB6600 ENA (active LOW)    */

/* ── Speed limits ─────────────────────────────────────────────────────── */
#define MOTOR_MIN_SPEED   20u     /* steps/s  — minimum ramp start speed  */
#define MOTOR_MAX_SPEED   4000u   /* steps/s  — TB6600 / NEMA17 limit     */
#define TIMER_CLOCK_HZ    1000000u /* 1 MHz after prescaler                */

/* ── State machine ────────────────────────────────────────────────────── */
typedef enum {
    MOTOR_IDLE      = 0,
    MOTOR_ACCEL,
    MOTOR_CONST,
    MOTOR_DECEL,
    MOTOR_STOPPING,
    MOTOR_DISABLED,
    MOTOR_ERROR,
} MotorState_t;

typedef struct {
    MotorState_t state;

    /* position / speed */
    volatile int32_t  current_position;  /* absolute steps                */
    int32_t           target_position;
    volatile uint32_t current_speed;     /* steps/s                       */
    uint32_t          target_speed;
    uint32_t          acceleration;      /* steps/s²                      */
    int8_t            direction;         /* +1 CW / -1 CCW                */

    /* trapezoidal profile counters */
    uint32_t total_steps;
    uint32_t accel_steps;
    uint32_t const_steps;
    uint32_t decel_steps;
    volatile uint32_t step_count;

    /* speed ramp — fixed-point 16.16 */
    uint32_t speed_fp;       /* current speed × 65536                    */
    uint32_t accel_fp;       /* acceleration × 65536 per step            */

    uint8_t  error_flags;
} MotorCtrl_t;

extern MotorCtrl_t motor;

/* ── API ──────────────────────────────────────────────────────────────── */
void Motor_Init(void);
void Motor_Enable(void);
void Motor_Disable(void);
void Motor_ExecuteCommand(const CommandPacket_t *cmd);
void Motor_Stop(uint8_t immediate);   /* 0 = decel, 1 = immediate         */
void Motor_FillResponse(ResponsePacket_t *rsp);
void Motor_FillCalibResponse(ResponsePacket_t *rsp);  /* for CMD_GET_CALIB */
void Motor_FillFaultResponse(ResponsePacket_t *rsp);  /* for CMD_GET_FAULTS */

/* Called from TIM2 update interrupt — keep short */
void Motor_StepISR(void);
