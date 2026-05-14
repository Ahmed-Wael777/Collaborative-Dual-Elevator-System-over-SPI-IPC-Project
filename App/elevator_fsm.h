/**
 * elevator_fsm.h
 *
 * Finite State Machine for a single elevator.
 * Used identically on BOTH Master (Elevator A) and Slave (Elevator B).
 *
 *  Created on: 2026-05-13
 */

#ifndef ELEVATOR_FSM_H
#define ELEVATOR_FSM_H

#include "Std_Types.h"
#include "ipc_packet.h"

/* ═══════════════════════════ FSM States ═══════════════════════════ */

typedef enum {
    FSM_IDLE          = 0,
    FSM_MOVING_UP     = 1,
    FSM_MOVING_DOWN   = 2,
    FSM_DOORS_OPEN    = 3,
    FSM_EMERGENCY     = 4
} FsmState_t;

/* ═══════════════════════════ Direction ════════════════════════════ */

typedef enum {
    DIR_NONE = 0,
    DIR_UP   = 1,
    DIR_DOWN = 2
} Direction_t;

/* ═══════════════════════════ Elevator State ══════════════════════ */

#define NUM_FLOORS      4U
#define MIN_FLOOR       1U
#define MAX_FLOOR       4U

/* 16-bit pending request queue (same layout as IPC bytes 4–5) */
typedef uint16 RequestQueue_t;

typedef struct {
    FsmState_t      state;             /* Current FSM state                  */
    uint8           current_floor;     /* 1–4 (0 = unknown at init)          */
    Direction_t     direction;         /* Travel direction                   */
    RequestQueue_t  pending_queue;     /* Bit-field of pending requests      */
    uint8           flags;             /* Same encoding as IPC flags byte    */
    uint8           target_floor;      /* Next floor to stop at (0 = none)   */
    uint8           pwm_duty_current;  /* Current PWM duty (for ramping)     */
    uint8           pwm_duty_target;   /* Desired PWM duty                   */
} ElevatorState_t;

/* ═══════════════════════════ Volatile ISR Flags ══════════════════ */
/*
 * These flags are SET inside ISR callbacks and CONSUMED (cleared)
 * by the main-loop FSM.  Every single one must be declared volatile.
 */

typedef struct {
    /* --- Cabin button presses (PA0–PA3 EXTI) --- */
    volatile uint8 cabin_request[NUM_FLOORS];   /* [0]=F1 .. [3]=F4      */

    /* --- Floor sensors (PC1–PC4 EXTI) --- */
    volatile uint8 floor_arrived[NUM_FLOORS];   /* [0]=S1 .. [3]=S4      */

    /* --- Emergency stop (PC0 EXTI, highest priority) --- */
    volatile uint8 emergency_stop;

    /* --- Timer-driven timing flags --- */
    volatile uint8 door_timer_expired;          /* Door open period done */
    volatile uint8 spi_sync_tick;               /* ~50 ms SPI exchange   */
    volatile uint8 uart_telemetry_tick;         /* 500 ms telemetry      */
    volatile uint8 pwm_ramp_tick;               /* PWM ramp step         */

    /* --- SPI data-ready flags --- */
    volatile uint8 spi_rx_ready;                /* New SPI packet arrived */
    volatile uint8 spi_tx_needed;               /* Build new TX packet   */

    /* --- Emergency release flag (resume from EMERGENCY) --- */
    volatile uint8 emergency_release;

} IsrFlags_t;

/* ═══════════════════════════ Public API ═══════════════════════════ */

/**
 * @brief  Initialise FSM to IDLE at floor 1 (or 0=unknown).
 */
void Fsm_Init(ElevatorState_t *elev, IsrFlags_t *flags);

/**
 * @brief  Run one iteration of the FSM.  Call this in the main loop.
 *         All decisions are based on the volatile ISR flags and the
 *         current elevator state.
 *
 * @param  elev   Pointer to the elevator state struct.
 * @param  flags  Pointer to the volatile ISR flags struct.
 */
void Fsm_Run(ElevatorState_t *elev, IsrFlags_t *flags);

/**
 * @brief  Add a request (cabin or hallway) to the pending queue.
 *         Automatically recalculates target floor.
 */
void Fsm_AddRequest(ElevatorState_t *elev, uint8 bit_position);

/**
 * @brief  Clear a request bit after servicing a floor.
 */
void Fsm_ClearRequest(ElevatorState_t *elev, uint8 bit_position);

/**
 * @brief  Check if a specific floor has a pending request (cabin OR hall).
 * @param  floor  1-based floor number.
 * @return TRUE if any request matches that floor.
 */
boolean Fsm_IsFloorRequested(const ElevatorState_t *elev, uint8 floor);

/**
 * @brief  Find the next target floor based on current direction and queue.
 *         Implements SCAN (elevator) algorithm.
 * @return Floor number 1–4, or 0 if queue is empty.
 */
uint8 Fsm_FindNextTarget(const ElevatorState_t *elev);

/**
 * @brief  Set motor PWM target duty for the current FSM state.
 */
void Fsm_SetMotorTarget(ElevatorState_t *elev, uint8 duty_percent);

/**
 * @brief  Perform one PWM ramp step (call from ramp timer ISR flag handler).
 *         Increments or decrements pwm_duty_current toward pwm_duty_target.
 */
void Fsm_PwmRampStep(ElevatorState_t *elev);

typedef void (*DoorTimerStartFn)(uint16 duration_ms);
void Fsm_SetDoorTimerStarter(DoorTimerStartFn fn);

/**
 * @brief  Fill an IPC packet from the elevator state.
 */
void Fsm_PackIpc(const ElevatorState_t *elev, IpcPacket_t *pkt);

/* ═══════════════════════════ Motor Duty Levels ═══════════════════ */

#define MOTOR_DUTY_STOP     0U
#define MOTOR_DUTY_SLOW     20U
#define MOTOR_DUTY_FULL     100U
#define PWM_RAMP_STEP       5U    /* percent per ramp tick */

#endif /* ELEVATOR_FSM_H */
