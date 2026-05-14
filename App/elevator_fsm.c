/**
 * elevator_fsm.c
 *
 * Finite State Machine implementation for a single elevator.
 * Runs identically on Master (Elevator A) and Slave (Elevator B).
 *
 * DESIGN:
 *   - ISR callbacks ONLY set volatile flags.
 *   - This FSM runs in the main loop, reads/clears those flags, and
 *     drives transitions.  Zero busy-waits.
 *   - Motor speed changes are requested by setting pwm_duty_target;
 *     a periodic ramp timer ISR flag triggers Fsm_PwmRampStep().
 *
 * [FIX] Removed the internal pwm_ramp_tick check from Fsm_Run().
 *       Previously Fsm_Run() consumed flags->pwm_ramp_tick internally AND
 *       both Master_App_Run() / Slave_App_Run() also checked it before
 *       calling Fsm_Run(). This caused:
 *         - Master: Fsm_PwmRampStep() ran TWICE per tick (once in
 *           Master_App_Run() before Fsm_Run(), and once inside Fsm_Run()).
 *         - Slave: Dead code — by the time Fsm_Run() checked, the flag
 *           was already cleared by Slave_App_Run().
 *       Fix: the app layer owns the pwm_ramp_tick flag; Fsm_Run() no
 *       longer touches it.  Call Fsm_PwmRampStep() explicitly from
 *       the app-layer run function, then call Fsm_Run().
 *
 *  Created on: 2026-05-13
 */

#include "elevator_fsm.h"
#include "Pwm.h"
#include "Timer.h"

/* ─────────────── Timer / PWM hardware mapping ────────────────────── */
#define MOTOR_TIMER    TIMER3
#define MOTOR_CHANNEL  PWM_CHANNEL_1

/* ── Critical Section Helpers ── */
#define Enter_Critical()  __asm volatile ("cpsid i" ::: "memory")
#define Exit_Critical()   __asm volatile ("cpsie i" ::: "memory")

/* Door timer starter function — registered by the app layer */
static DoorTimerStartFn g_doorStarter = (DoorTimerStartFn)0;

void Fsm_SetDoorTimerStarter(DoorTimerStartFn fn)
{
    g_doorStarter = fn;
}

/* ═══════════════════════════ Helpers ═════════════════════════════ */

static uint16 Floor_RequestMask(uint8 floor)
{
    uint16 mask = 0U;
    if (floor >= MIN_FLOOR && floor <= MAX_FLOOR) {
        mask |= (1U << (floor - 1U));
        switch (floor) {
            case 1: mask |= (1U << IPC_Q_HALL_U1); break;
            case 2: mask |= (1U << IPC_Q_HALL_D2) | (1U << IPC_Q_HALL_U2); break;
            case 3: mask |= (1U << IPC_Q_HALL_D3) | (1U << IPC_Q_HALL_U3); break;
            case 4: mask |= (1U << IPC_Q_HALL_D4); break;
            default: break;
        }
    }
    return mask;
}

/* ═══════════════════════════ Init ════════════════════════════════ */

void Fsm_Init(ElevatorState_t *elev, IsrFlags_t *flags)
{
    uint8 i;

    elev->state            = FSM_IDLE;
    elev->current_floor    = 1U;
    elev->direction        = DIR_NONE;
    elev->pending_queue    = 0U;
    elev->flags            = 0U;
    elev->target_floor     = 0U;
    elev->pwm_duty_current = 0U;
    elev->pwm_duty_target  = 0U;

    for (i = 0U; i < NUM_FLOORS; i++) {
        flags->cabin_request[i] = 0U;
        flags->floor_arrived[i] = 0U;
    }
    flags->emergency_stop      = 0U;
    flags->door_timer_expired  = 0U;
    flags->spi_sync_tick       = 0U;
    flags->uart_telemetry_tick = 0U;
    flags->pwm_ramp_tick       = 0U;
    flags->spi_rx_ready        = 0U;
    flags->spi_tx_needed       = 0U;
    flags->emergency_release   = 0U;
}

/* ═══════════════════════════ Request Management ═════════════════ */

void Fsm_AddRequest(ElevatorState_t *elev, uint8 bit_position)
{
    Enter_Critical();
    elev->pending_queue |= (1U << bit_position);
    Exit_Critical();
}

void Fsm_ClearRequest(ElevatorState_t *elev, uint8 bit_position)
{
    Enter_Critical();
    elev->pending_queue &= ~(1U << bit_position);
    Exit_Critical();
}

boolean Fsm_IsFloorRequested(const ElevatorState_t *elev, uint8 floor)
{
    uint16 mask = Floor_RequestMask(floor);
    return ((elev->pending_queue & mask) != 0U) ? TRUE : FALSE;
}

static void ClearFloorRequests(ElevatorState_t *elev, uint8 floor)
{
    uint16 mask = Floor_RequestMask(floor);
    Enter_Critical();
    elev->pending_queue &= ~mask;
    Exit_Critical();
}

/* ═══════════════════════════ SCAN Target Finder ═════════════════ */

uint8 Fsm_FindNextTarget(const ElevatorState_t *elev)
{
    uint8 f;

    if (elev->pending_queue == 0U) {
        return 0U;
    }

    if (elev->direction == DIR_UP || elev->direction == DIR_NONE) {
        for (f = elev->current_floor; f <= MAX_FLOOR; f++) {
            if (Fsm_IsFloorRequested(elev, f)) return f;
        }
        for (f = MAX_FLOOR; f >= MIN_FLOOR; f--) {
            if (Fsm_IsFloorRequested(elev, f)) return f;
        }
    } else {
        for (f = elev->current_floor; f >= MIN_FLOOR; f--) {
            if (Fsm_IsFloorRequested(elev, f)) return f;
        }
        for (f = MIN_FLOOR; f <= MAX_FLOOR; f++) {
            if (Fsm_IsFloorRequested(elev, f)) return f;
        }
    }

    return 0U;
}

/* ═══════════════════════════ Motor Helpers ═══════════════════════ */

void Fsm_SetMotorTarget(ElevatorState_t *elev, uint8 duty_percent)
{
    elev->pwm_duty_target = duty_percent;
}

void Fsm_PwmRampStep(ElevatorState_t *elev)
{
    if (elev->pwm_duty_current < elev->pwm_duty_target) {
        elev->pwm_duty_current += PWM_RAMP_STEP;
        if (elev->pwm_duty_current > elev->pwm_duty_target) {
            elev->pwm_duty_current = elev->pwm_duty_target;
        }
    } else if (elev->pwm_duty_current > elev->pwm_duty_target) {
        if (elev->pwm_duty_current >= PWM_RAMP_STEP) {
            elev->pwm_duty_current -= PWM_RAMP_STEP;
        } else {
            elev->pwm_duty_current = 0U;
        }
        if (elev->pwm_duty_current < elev->pwm_duty_target) {
            elev->pwm_duty_current = elev->pwm_duty_target;
        }
    }
    Pwm_SetDutyPercent(MOTOR_TIMER, MOTOR_CHANNEL, elev->pwm_duty_current);
}

/* ═══════════════════════════ IPC Packer ══════════════════════════ */

void Fsm_PackIpc(const ElevatorState_t *elev, IpcPacket_t *pkt)
{
    Ipc_Pack(pkt,
             elev->current_floor,
             (uint8)elev->state,
             (uint8)elev->direction,
             elev->pending_queue,
             elev->flags);
}

/* ═══════════════════════════ FSM Core ════════════════════════════ */

/*
 * [FIX] pwm_ramp_tick is NO LONGER consumed inside Fsm_Run().
 *
 * Ownership of pwm_ramp_tick belongs to the app layer:
 *   Master_App_Run()  →  check tick → Fsm_PwmRampStep() → Fsm_Run()
 *   Slave_App_Run()   →  check tick → Fsm_PwmRampStep() → Fsm_Run()
 *
 * This guarantees exactly ONE ramp step per tick on both boards,
 * with no risk of the flag being consumed twice or missed.
 */
void Fsm_Run(ElevatorState_t *elev, IsrFlags_t *flags)
{
    uint8 i;

    /* ═══════════ HIGHEST PRIORITY: Emergency Stop ═══════════════ */
    if (flags->emergency_stop) {
        flags->emergency_stop = 0U;
        elev->state     = FSM_EMERGENCY;
        elev->flags    |= IPC_FLAG_EMERGENCY;
        Fsm_SetMotorTarget(elev, MOTOR_DUTY_STOP);
        elev->pwm_duty_current = MOTOR_DUTY_STOP;
        Pwm_SetDutyPercent(MOTOR_TIMER, MOTOR_CHANNEL, MOTOR_DUTY_STOP);
        return;
    }

    /* ═══════════ Collect cabin button presses ═══════════════════ */
    for (i = 0U; i < NUM_FLOORS; i++) {
        if (flags->cabin_request[i]) {
            flags->cabin_request[i] = 0U;
            Fsm_AddRequest(elev, IPC_Q_CABIN_F1 + i);
        }
    }

    /* NOTE: pwm_ramp_tick is handled by the app layer before calling
     *       Fsm_Run() — it is intentionally NOT checked here. */

    /* ═══════════ State machine ══════════════════════════════════ */
    switch (elev->state) {

    /* ──────────────────── IDLE ──────────────────────────────────── */
    case FSM_IDLE:
        elev->direction = DIR_NONE;
        Fsm_SetMotorTarget(elev, MOTOR_DUTY_STOP);

        elev->target_floor = Fsm_FindNextTarget(elev);
        if (elev->target_floor != 0U) {
            if (elev->target_floor == elev->current_floor) {
                ClearFloorRequests(elev, elev->current_floor);
                elev->state = FSM_DOORS_OPEN;
                Fsm_SetMotorTarget(elev, MOTOR_DUTY_STOP);
                flags->door_timer_expired = 0U;
                if (g_doorStarter) g_doorStarter(500U);
            } else if (elev->target_floor > elev->current_floor) {
                elev->direction = DIR_UP;
                elev->state = FSM_MOVING_UP;
                Fsm_SetMotorTarget(elev, MOTOR_DUTY_FULL);
            } else {
                elev->direction = DIR_DOWN;
                elev->state = FSM_MOVING_DOWN;
                Fsm_SetMotorTarget(elev, MOTOR_DUTY_FULL);
            }
        }
        break;

    /* ──────────────────── MOVING_UP ────────────────────────────── */
    case FSM_MOVING_UP:
        for (i = 0U; i < NUM_FLOORS; i++) {
            if (flags->floor_arrived[i]) {
                flags->floor_arrived[i] = 0U;
                elev->current_floor = i + 1U;

                if (Fsm_IsFloorRequested(elev, elev->current_floor)) {
                    ClearFloorRequests(elev, elev->current_floor);
                    Fsm_SetMotorTarget(elev, MOTOR_DUTY_SLOW);
                    elev->state = FSM_DOORS_OPEN;
                    flags->door_timer_expired = 0U;
                    if (g_doorStarter) g_doorStarter(500U);
                    break;
                } else {
                    elev->target_floor = Fsm_FindNextTarget(elev);
                    if (elev->target_floor == 0U) {
                        elev->state = FSM_IDLE;
                        Fsm_SetMotorTarget(elev, MOTOR_DUTY_STOP);
                        break;
                    }
                }
            }
        }
        break;

    /* ──────────────────── MOVING_DOWN ─────────────────────────── */
    case FSM_MOVING_DOWN:
        for (i = 0U; i < NUM_FLOORS; i++) {
            if (flags->floor_arrived[i]) {
                flags->floor_arrived[i] = 0U;
                elev->current_floor = i + 1U;

                if (Fsm_IsFloorRequested(elev, elev->current_floor)) {
                    ClearFloorRequests(elev, elev->current_floor);
                    Fsm_SetMotorTarget(elev, MOTOR_DUTY_SLOW);
                    elev->state = FSM_DOORS_OPEN;
                    flags->door_timer_expired = 0U;
                    if (g_doorStarter) g_doorStarter(500U);
                    break;
                } else {
                    elev->target_floor = Fsm_FindNextTarget(elev);
                    if (elev->target_floor == 0U) {
                        elev->state = FSM_IDLE;
                        Fsm_SetMotorTarget(elev, MOTOR_DUTY_STOP);
                        break;
                    }
                }
            }
        }
        break;

    /* ──────────────────── DOORS_OPEN ─────────────────────────── */
    case FSM_DOORS_OPEN:
        Fsm_SetMotorTarget(elev, MOTOR_DUTY_STOP);

        if (flags->door_timer_expired) {
            flags->door_timer_expired = 0U;

            elev->target_floor = Fsm_FindNextTarget(elev);
            if (elev->target_floor == 0U) {
                elev->state     = FSM_IDLE;
                elev->direction = DIR_NONE;
            } else if (elev->target_floor > elev->current_floor) {
                elev->direction = DIR_UP;
                elev->state     = FSM_MOVING_UP;
                Fsm_SetMotorTarget(elev, MOTOR_DUTY_FULL);
            } else if (elev->target_floor < elev->current_floor) {
                elev->direction = DIR_DOWN;
                elev->state     = FSM_MOVING_DOWN;
                Fsm_SetMotorTarget(elev, MOTOR_DUTY_FULL);
            } else {
                ClearFloorRequests(elev, elev->current_floor);
                flags->door_timer_expired = 0U;
                if (g_doorStarter) g_doorStarter(2500U);
            }
        }
        break;

    /* ──────────────────── EMERGENCY_STOP ──────────────────────── */
    case FSM_EMERGENCY:
        elev->pwm_duty_target  = MOTOR_DUTY_STOP;
        elev->pwm_duty_current = MOTOR_DUTY_STOP;
        Pwm_SetDutyPercent(MOTOR_TIMER, MOTOR_CHANNEL, MOTOR_DUTY_STOP);

        if (flags->emergency_release) {
            flags->emergency_release = 0U;
            elev->flags &= ~IPC_FLAG_EMERGENCY;
            elev->state  = FSM_IDLE;
        }
        break;

    default:
        elev->state = FSM_IDLE;
        break;
    }
}