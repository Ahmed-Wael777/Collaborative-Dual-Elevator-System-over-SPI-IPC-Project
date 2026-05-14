/**
 * master_app.h
 *
 * Application layer for the MASTER MCU (Board A, Elevator A).
 * Owns the hallway call buttons, runs the dispatcher algorithm,
 * and communicates with the Slave via SPI.
 *
 *  Created on: 2026-05-13
 */

#ifndef MASTER_APP_H
#define MASTER_APP_H

#include "Std_Types.h"
#include "elevator_fsm.h"
#include "ipc_packet.h"

/* ═══════════════════════ Elevator IDs ═══════════════════════════ */

typedef enum {
    ELEV_A = 0,   /* Master's own elevator */
    ELEV_B = 1    /* Slave elevator (remote, via SPI) */
} ElevatorId_t;

/* ═══════════════════════ Hall Call ═══════════════════════════════ */

typedef struct {
    uint8 floor;       /* 1–4                          */
    uint8 direction;   /* DIR_UP or DIR_DOWN            */
    uint8 queue_bit;   /* Bit position in RequestQueue  */
} HallCall_t;

/* ═══════════════════════ Dispatch Result ═════════════════════════ */

typedef struct {
    ElevatorId_t assigned_to;
    sint32       score_A;
    sint32       score_B;
} DispatchResult_t;

/* ═══════════════════════ Master Volatile Flags ═══════════════════ */
/*
 * Master-specific ISR flags (hallway buttons).
 * These are in ADDITION to the generic IsrFlags_t in elevator_fsm.h.
 */

typedef struct {
    volatile uint8 hall_U1;   /* PB4 – Floor 1 UP   */
    volatile uint8 hall_D2;   /* PB5 – Floor 2 DOWN  */
    volatile uint8 hall_U2;   /* PB6 – Floor 2 UP    */
    volatile uint8 hall_D3;   /* PB7 – Floor 3 DOWN  */
    volatile uint8 hall_U3;   /* PB8 – Floor 3 UP    */
    volatile uint8 hall_D4;   /* PB9 – Floor 4 DOWN  */
} MasterHallFlags_t;


/* ═══════════════════════ SPI Communication ═══════════════════════ */

#define SPI_TICK_MS           20U    /* 50 Hz sync */
#define TELEMETRY_TICK_MS     100U   /* 10 Hz display */
#define SPI_COMM_TIMEOUT_MS   100U   /* 5 missed 20ms cycles = fault */

/* ═══════════════════════ Public API ═════════════════════════════ */

/**
 * @brief  Master application initialisation.
 *         Sets up EXTI callbacks, timers, SPI, UART, PWM.
 */
void Master_App_Init(void);

/**
 * @brief  Master application main loop (call in while(1)).
 *         Processes ISR flags, runs FSM, dispatches hall calls,
 *         exchanges SPI packets, and outputs UART telemetry.
 */
void Master_App_Run(void);

/**
 * @brief  Priority-based hall call dispatcher.
 *
 * Priority order (highest first):
 *   1. COMM FAULT    – Master takes all calls
 *   2. IMMEDIATE     – Elevator at that floor and IDLE
 *   3. PERFECT MATCH – Moving toward floor in same direction
 *   4. PASSED MATCH  – Same direction but already passed
 *   5. OPPOSITE DIR  – Moving away (defer)
 *   6. IDLE NEAREST  – Nearest idle elevator by distance
 *
 * @param  call  The hall call to assign.
 * @param  A     Pointer to Master elevator (A) state.
 * @param  B     Pointer to Slave elevator (B) state (from last SPI pkt).
 * @return Assignment result with scores.
 */
DispatchResult_t Dispatch_Assign(HallCall_t call,
                                  const ElevatorState_t *A,
                                  const ElevatorState_t *B);

#endif /* MASTER_APP_H */
