/**
 * master_app.c
 *
 * Application layer for MASTER MCU (Board A, Elevator A).
 *
 * CHANGES FROM PREVIOUS VERSION:
 *  [FIX-1] REMOVED all busy-wait delays inside Spi_ExchangePacket().
 *          CS settling and inter-byte software delay loops are gone.
 *          Spi1_TransmitReceiveByte() waits only on TXE/RXNE hardware flags.
 *
 *  [FIX-2] IPC_FLAG_COMM_FAULT forwarded in SPI TX packet when g_commFault set.
 *
 *  [FIX-3] g_slaveHallAssign cleared only after validated exchange.
 *
 *  [FIX-4] g_elevB_shadow_valid flag retained and used in telemetry.
 *
 *  [FIX-5] DOUBLE RAMP-STEP BUG FIXED.
 *          Master_App_Run() now owns pwm_ramp_tick exclusively.
 *          It checks the flag, calls Fsm_PwmRampStep(), clears the flag,
 *          then calls Fsm_Run() — which no longer checks pwm_ramp_tick
 *          internally (see elevator_fsm.c).  This guarantees exactly one
 *          ramp step per tick on the master.
 *
 * Created on: 2026-05-13
 */

#include "master_app.h"
#include "elevator_fsm.h"
#include "ipc_packet.h"
#include "Gpio.h"
#include "Exti.h"
#include "Spi.h"
#include "stm32f401xe.h"
#include "Usart.h"
#include "Pwm.h"
#include "Timer.h"
#include "Nvic.h"
#include "Rcc.h"

/* ═══════════════ Critical Section (CMSIS intrinsics) ═════════════ */
static inline void Enter_Critical(void) { __asm volatile ("cpsid i" ::: "memory"); }
static inline void Exit_Critical(void)  { __asm volatile ("cpsie i" ::: "memory"); }

/* ═══════════════ Module-Level State ══════════════════════════════ */
static ElevatorState_t   g_elevA;
static IsrFlags_t        g_flagsA;
static MasterHallFlags_t g_hallFlags;

/*
 * Boot grace period: ignore SPI miss-counts for the first N ticks
 * so Proteus simulation startup jitter does not immediately set
 * g_commFault. Each tick is 50 ms → 40 ticks = 2 seconds.
 */
static volatile uint8 g_bootGrace = 40U;

/* Slave shadow state — rebuilt from the last valid SPI packet */
static volatile ElevatorState_t g_elevB_shadow;
static volatile uint8           g_elevB_shadow_valid;

/* Communication fault state */
static volatile uint8  g_commFault;
static volatile uint8  g_spiMissCount;

/* SPI TX/RX buffers - must be volatile for ISR access */
static volatile IpcPacket_t g_spiTxPkt;
static volatile IpcPacket_t g_spiRxPkt;
static volatile uint8      g_spiBusy;

/* Door timer ticks (driven by TIM2 50ms SPI tick) */
static volatile uint16 g_doorTicks = 0U;

/* UART telemetry buffer */
static char g_uartBuf[256];

/* Pending hallway assignments queued for Slave B */
static volatile uint16 g_slaveHallAssign;

/* ═══════════════ Tiny UART helpers (no sprintf) ══════════════════ */

static void UA_Str(const char *s)
{
    Usart1_TransmitString(s);
}

static void UA_I32(sint32 v)
{
    char buf[12];
    uint8 neg = 0U;
    uint8 i   = 10U;
    buf[11] = '\0';
    if (v < 0) { neg = 1U; v = -v; }
    if (v == 0) { buf[i--] = '0'; }
    else { while (v > 0) { buf[i--] = '0' + (v % 10); v /= 10; } }
    if (neg) buf[i--] = '-';
    Usart1_TransmitString(&buf[i + 1U]);
}

/* ═══════════════ EXTI Callbacks ══════════════════════════════════ */

static void Cb_CabinF1(void) { g_flagsA.cabin_request[0] = 1U; }
static void Cb_CabinF2(void) { g_flagsA.cabin_request[1] = 1U; }
static void Cb_CabinF3(void) { g_flagsA.cabin_request[2] = 1U; }
static void Cb_CabinF4(void) { g_flagsA.cabin_request[3] = 1U; }

static void Cb_Emergency(void)
{
    if (g_elevA.state == FSM_EMERGENCY) {
        g_flagsA.emergency_release = 1U;
    } else {
        g_flagsA.emergency_stop = 1U;
    }
}

static void Cb_HallU1(void) { g_hallFlags.hall_U1 = 1U; }
static void Cb_HallD2(void) { g_hallFlags.hall_D2 = 1U; }
static void Cb_HallU2(void) { g_hallFlags.hall_U2 = 1U; }
static void Cb_HallD3(void) { g_hallFlags.hall_D3 = 1U; }
static void Cb_HallU3(void) { g_hallFlags.hall_U3 = 1U; }
static void Cb_HallD4(void) { g_hallFlags.hall_D4 = 1U; }

static void Cb_FloorS1(void) { g_flagsA.floor_arrived[0] = 1U; }
static void Cb_FloorS2(void) { g_flagsA.floor_arrived[1] = 1U; }
static void Cb_FloorS3(void) { g_flagsA.floor_arrived[2] = 1U; }
static void Cb_FloorS4(void) { g_flagsA.floor_arrived[3] = 1U; }



static void Cb_SpiTick(void)
{
    g_flagsA.spi_sync_tick = 1U;
    Timer_DelayMsAsync(TIMER2, 50U, Cb_SpiTick);
}

static void Cb_UartTick(void)
{
    g_flagsA.uart_telemetry_tick = 1U;
    Timer_DelayMsAsync(TIMER5, 500U, Cb_UartTick);
}

static void Cb_PwmRamp(void)
{
    g_flagsA.pwm_ramp_tick = 1U;
    Timer_DelayMsAsync(TIMER4, 4U, Cb_PwmRamp);
}

/* Master-only door timer: uses the 50ms SPI tick instead of TIMER4 to avoid conflict */
static void StartDoorTimer(uint16 duration_ms)
{
    Enter_Critical();
    /* duration_ms / 50ms = number of ticks */
    g_doorTicks = (duration_ms / 50U);
    if (g_doorTicks == 0U && duration_ms > 0U) g_doorTicks = 1U;
    Exit_Critical();
}

/* ═══════════════ Dispatch Algorithm ═════════════════════════════ */

#define SCORE_COMM_FAULT       1000
#define SCORE_IMMEDIATE         900
#define SCORE_PERFECT_MATCH     800
#define SCORE_PASSED_MATCH      400
#define SCORE_IDLE_NEAREST      200
#define SCORE_OPPOSITE            0
#define SCORE_EMERGENCY       -1000

static sint32 ScoreElevator(const ElevatorState_t *e, HallCall_t call)
{
    sint32 dist;
    sint32 absDist;

    if (e->state == FSM_EMERGENCY) {
        return SCORE_EMERGENCY;
    }

    if (e->current_floor == 0U) {
        return SCORE_OPPOSITE - 10;
    }

    dist    = (sint32)call.floor - (sint32)e->current_floor;
    absDist = (dist < 0) ? -dist : dist;

    if (absDist == 0 &&
        (e->state == FSM_IDLE || e->state == FSM_DOORS_OPEN)) {
        return SCORE_IMMEDIATE;
    }

    if (e->state == FSM_MOVING_UP && call.direction == DIR_UP && dist >= 0) {
        return SCORE_PERFECT_MATCH - absDist;
    }
    if (e->state == FSM_MOVING_DOWN && call.direction == DIR_DOWN && dist <= 0) {
        return SCORE_PERFECT_MATCH - absDist;
    }

    if (e->state == FSM_MOVING_UP && call.direction == DIR_UP && dist < 0) {
        return SCORE_PASSED_MATCH - absDist;
    }
    if (e->state == FSM_MOVING_DOWN && call.direction == DIR_DOWN && dist > 0) {
        return SCORE_PASSED_MATCH - absDist;
    }

    if (e->state == FSM_IDLE || e->state == FSM_DOORS_OPEN) {
        if (absDist == 0) return SCORE_IMMEDIATE;
        return SCORE_IDLE_NEAREST - absDist;
    }

    return SCORE_OPPOSITE - absDist;
}

DispatchResult_t Dispatch_Assign(HallCall_t call,
                                  const ElevatorState_t *A,
                                  const ElevatorState_t *B)
{
    DispatchResult_t res;

    if (g_commFault) {
        res.assigned_to = ELEV_A;
        res.score_A     = SCORE_COMM_FAULT;
        res.score_B     = SCORE_EMERGENCY;
        UA_Str("[DISP] COMM_FAULT: A takes call F");
        UA_I32(call.floor);
        UA_Str("\r\n");
        return res;
    }

    res.score_A = ScoreElevator(A, call);
    res.score_B = ScoreElevator(B, call);

    UA_Str("[DISP] F=");    UA_I32(call.floor);
    UA_Str(" Dir=");        UA_I32(call.direction);
    UA_Str(" flA=");        UA_I32(A->current_floor);
    UA_Str(" flB=");        UA_I32(B->current_floor);
    UA_Str(" sA=");         UA_I32(res.score_A);
    UA_Str(" sB=");         UA_I32(res.score_B);

    if (res.score_A > res.score_B) {
        res.assigned_to = ELEV_A;
        UA_Str(" -> A\r\n");
    } else {
        res.assigned_to = ELEV_B;
        UA_Str(" -> B\r\n");
    }

    return res;
}

/* ═══════════════ SPI Exchange (Master drives clock) ═════════════ */

#define HALL_BITS_MASK  ( (1U << IPC_Q_HALL_U1) | (1U << IPC_Q_HALL_D2) \
                        | (1U << IPC_Q_HALL_U2) | (1U << IPC_Q_HALL_D3) \
                        | (1U << IPC_Q_HALL_U3) | (1U << IPC_Q_HALL_D4) )

#define SPI_MISS_THRESHOLD   8U

/*
 * Spi_StartExchangeCycle — called when spi_sync_tick fires.
 * Non-blocking: builds the packet and triggers the interrupt-driven shift.
 */
static void Spi_StartExchangeCycle(void)
{
    IpcPacket_t localTx;

    if (g_spiBusy) return; /* Previous exchange still in progress */

    /* ── Build TX packet ── */
    Fsm_PackIpc(&g_elevA, &localTx);

    {
        uint16 txQueue = g_slaveHallAssign & HALL_BITS_MASK;
        localTx.queue_lo = (uint8)(txQueue & 0xFFU);
        localTx.queue_hi = (uint8)((txQueue >> 8U) & 0xFFU);
        if (g_slaveHallAssign != 0U) {
            localTx.flags |= IPC_FLAG_DISPATCH_CMD;
        }
    }

    if (g_commFault) {
        localTx.flags |= IPC_FLAG_COMM_FAULT;
    }

    Ipc_BuildChecksum(&localTx);

    Enter_Critical();
    g_spiTxPkt = localTx;
    g_spiBusy  = 1U;
    Exit_Critical();

    /* ── Trigger interrupt-driven exchange ── */
    Spi1_StartExchange((uint8 *)&g_spiTxPkt, (uint8 *)&g_spiRxPkt);
}

/*
 * Spi_ProcessExchangeResult — called when Spi1_GetExchangeResult() returns true.
 * Validates the RX packet and updates shadow state.
 */
static void Spi_ProcessExchangeResult(void)
{
    IpcPacket_t localRx;
    static uint8 failPrintCount = 0U;

    g_spiBusy = 0U;

    Enter_Critical();
    localRx = g_spiRxPkt;
    Exit_Critical();

    /* ── Validate and update shadow state ── */
    if (Ipc_Validate(&localRx)) {
        g_spiMissCount = 0U;
        g_commFault    = 0U;

        /* Only clear hall assignment after validated exchange */
        g_slaveHallAssign = 0U;

        g_elevB_shadow.current_floor = localRx.floor;
        g_elevB_shadow.state         = (FsmState_t)localRx.state;
        g_elevB_shadow.direction     = (Direction_t)localRx.direction;
        g_elevB_shadow.pending_queue = Ipc_GetQueue(&localRx);
        g_elevB_shadow.flags         = localRx.flags;
        g_elevB_shadow_valid         = 1U;
    } else {
        if (g_bootGrace > 0U) {
            g_bootGrace--;
        } else {
            g_spiMissCount++;
            if (g_spiMissCount >= SPI_MISS_THRESHOLD) {
                g_commFault          = 1U;
                g_elevB_shadow_valid = 0U;
            }
        }

        failPrintCount++;
        if (failPrintCount >= 4U) {
            failPrintCount = 0U;
            UA_Str("[M] SPI_FAIL cnt=");
            UA_I32(g_spiMissCount);
            UA_Str("\r\n");
        }
    }
}

/* ═══════════════ Hall Call Processing ════════════════════════════ */

static void ProcessHallCalls(void)
{
    HallCall_t       call;
    DispatchResult_t res;
    uint8 i;

    struct {
        volatile uint8 *flag;
        uint8 floor;
        uint8 dir;
        uint8 bit;
    } calls[6] = {
        { &g_hallFlags.hall_U1, 1U, DIR_UP,   IPC_Q_HALL_U1 },
        { &g_hallFlags.hall_D2, 2U, DIR_DOWN, IPC_Q_HALL_D2 },
        { &g_hallFlags.hall_U2, 2U, DIR_UP,   IPC_Q_HALL_U2 },
        { &g_hallFlags.hall_D3, 3U, DIR_DOWN, IPC_Q_HALL_D3 },
        { &g_hallFlags.hall_U3, 3U, DIR_UP,   IPC_Q_HALL_U3 },
        { &g_hallFlags.hall_D4, 4U, DIR_DOWN, IPC_Q_HALL_D4 },
    };

    for (i = 0U; i < 6U; i++) {
        if (*(calls[i].flag)) {
            *(calls[i].flag) = 0U;

            call.floor     = calls[i].floor;
            call.direction = calls[i].dir;
            call.queue_bit = calls[i].bit;

            res = Dispatch_Assign(call,
                                  &g_elevA,
                                  (const ElevatorState_t *)&g_elevB_shadow);

            if (res.assigned_to == ELEV_A) {
                Fsm_AddRequest(&g_elevA, call.queue_bit);
            } else {
                Enter_Critical();
                g_slaveHallAssign |= (1U << call.queue_bit);
                Exit_Critical();
            }
        }
    }
}

/* ═══════════════ UART Telemetry ═════════════════════════════════ */

static const char *StateName(FsmState_t s)
{
    switch (s) {
        case FSM_IDLE:        return "IDLE";
        case FSM_MOVING_UP:   return "UP  ";
        case FSM_MOVING_DOWN: return "DOWN";
        case FSM_DOORS_OPEN:  return "DOOR";
        case FSM_EMERGENCY:   return "EMRG";
        default:              return "?   ";
    }
}

static const char *DirName(Direction_t d)
{
    switch (d) {
        case DIR_UP:   return "UP";
        case DIR_DOWN: return "DN";
        default:       return "--";
    }
}

static void U8ToStr(uint8 val, char *buf)
{
    uint8 h = val / 100U;
    uint8 t = (val / 10U) % 10U;
    uint8 o = val % 10U;
    uint8 i = 0U;
    if (h)      buf[i++] = '0' + h;
    if (h || t) buf[i++] = '0' + t;
    buf[i++] = '0' + o;
    buf[i]   = '\0';
}

static void AppendStr(char *dst, uint32 *pos, const char *src)
{
    while (*src) { dst[(*pos)++] = *src++; }
}

static void AppendU8(char *dst, uint32 *pos, uint8 val)
{
    char tmp[4];
    U8ToStr(val, tmp);
    AppendStr(dst, pos, tmp);
}

static void SendTelemetry(void)
{
    uint32 p = 0U;

    AppendStr(g_uartBuf, &p, "[M] St=");
    AppendStr(g_uartBuf, &p, StateName(g_elevA.state));
    AppendStr(g_uartBuf, &p, " F=");
    AppendU8 (g_uartBuf, &p, g_elevA.current_floor);
    AppendStr(g_uartBuf, &p, " Dir=");
    AppendStr(g_uartBuf, &p, DirName(g_elevA.direction));
    AppendStr(g_uartBuf, &p, " | [S] St=");
    AppendStr(g_uartBuf, &p, StateName(g_elevB_shadow.state));
    AppendStr(g_uartBuf, &p, " F=");
    AppendU8 (g_uartBuf, &p, g_elevB_shadow.current_floor);
    AppendStr(g_uartBuf, &p, " Dir=");
    AppendStr(g_uartBuf, &p, DirName(g_elevB_shadow.direction));

    if (!g_elevB_shadow_valid) {
        AppendStr(g_uartBuf, &p, " [STALE]");
    }
    if (g_commFault) {
        AppendStr(g_uartBuf, &p, " [COMM_FAULT]");
    }

    AppendStr(g_uartBuf, &p, "\r\n");
    g_uartBuf[p] = '\0';
    Usart1_TransmitString(g_uartBuf);
}

/* ═══════════════ Init ═══════════════════════════════════════════ */

void Master_App_Init(void)
{
    /* ── Clocks ── */
    Rcc_Init();
    Rcc_Enable(RCC_GPIOA);
    Rcc_Enable(RCC_GPIOB);
    Rcc_Enable(RCC_GPIOC);
    Rcc_Enable(RCC_GPIOE);
    Rcc_Enable(RCC_SPI1);
    Rcc_Enable(RCC_USART1);
    Rcc_Enable(RCC_TIM2);
    Rcc_Enable(RCC_TIM3);
    Rcc_Enable(RCC_TIM4);
    Rcc_Enable(RCC_TIM5);
    Rcc_Enable(RCC_SYSCFG);

    /* ── Early UART ── */
    Usart1_Init();
    UA_Str("[M] BOOT: clocks OK\r\n");

    /* ── FSM init ── */
    Fsm_Init(&g_elevA, &g_flagsA);
    Fsm_SetDoorTimerStarter(StartDoorTimer);

    g_commFault          = 0U;
    g_spiMissCount       = 0U;
    g_spiBusy            = 0U;
    g_slaveHallAssign    = 0U;
    g_elevB_shadow_valid = 0U;

    g_elevB_shadow.state         = FSM_IDLE;
    g_elevB_shadow.current_floor = 1U;
    g_elevB_shadow.direction     = DIR_NONE;
    g_elevB_shadow.pending_queue = 0U;
    g_elevB_shadow.flags         = 0U;

    g_hallFlags.hall_U1 = 0U;
    g_hallFlags.hall_D2 = 0U;
    g_hallFlags.hall_U2 = 0U;
    g_hallFlags.hall_D3 = 0U;
    g_hallFlags.hall_U3 = 0U;
    g_hallFlags.hall_D4 = 0U;

    /* ── GPIO ── */
    Gpio_Init(GPIO_A, 0U, GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_A, 1U, GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_A, 2U, GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_A, 3U, GPIO_INPUT, GPIO_PULL_UP);

    Gpio_Init(GPIO_B, 4U, GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_B, 5U, GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_B, 6U, GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_B, 7U, GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_B, 8U, GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_B, 9U, GPIO_INPUT, GPIO_PULL_UP);

    Gpio_Init(GPIO_E, 10U, GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_E, 11U, GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_E, 12U, GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_E, 13U, GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_E, 14U, GPIO_INPUT, GPIO_PULL_UP);

    Gpio_Init(GPIO_A, 4U, GPIO_OUTPUT, GPIO_PUSH_PULL);
    Gpio_WritePin(GPIO_A, 4U, HIGH);

    Gpio_Init(GPIO_A, 5U, GPIO_AF, GPIO_PUSH_PULL);
    Gpio_Init(GPIO_A, 6U, GPIO_AF, GPIO_PUSH_PULL);
    Gpio_Init(GPIO_A, 7U, GPIO_AF, GPIO_PUSH_PULL);
    Gpio_SetAF(GPIO_A, 5U, GPIO_AF5);
    Gpio_SetAF(GPIO_A, 6U, GPIO_AF5);
    Gpio_SetAF(GPIO_A, 7U, GPIO_AF5);

    Gpio_Init(GPIO_C, 6U, GPIO_AF, GPIO_PUSH_PULL);
    Gpio_SetAF(GPIO_C, 6U, GPIO_AF2);

    /* ── Peripherals ── */
    Spi1_Init(SPI_MASTER, SPI_IDLE_LOW, SPI_SAMPLE_FIRST_TRANSITION);

    Pwm_Init(TIMER3, PWM_CHANNEL_1, 15U, 999U);
    Pwm_SetDutyPercent(TIMER3, PWM_CHANNEL_1, 0U);
    Pwm_Start(TIMER3, PWM_CHANNEL_1);

    /* ── NVIC priorities ── */
    NVIC_SetPriority(40U, 1U);
    NVIC_SetPriority(35U, 1U);  /* SPI1 Global Interrupt */
    NVIC_SetPriority(28U, 2U);
    NVIC_SetPriority(30U, 2U);
    NVIC_SetPriority(50U, 2U);
    NVIC_SetPriority(6U,  3U);
    NVIC_SetPriority(7U,  3U);
    NVIC_SetPriority(8U,  3U);
    NVIC_SetPriority(9U,  3U);
    NVIC_SetPriority(23U, 3U);

    Nvic_EnableIrq(35U);

    /* ── EXTI ── */
    Exti_Init(EXTI_LINE_0, EXTI_PORT_A, EXTI_EDGE_FALLING, Cb_CabinF1);
    Exti_Init(EXTI_LINE_1, EXTI_PORT_A, EXTI_EDGE_FALLING, Cb_CabinF2);
    Exti_Init(EXTI_LINE_2, EXTI_PORT_A, EXTI_EDGE_FALLING, Cb_CabinF3);
    Exti_Init(EXTI_LINE_3, EXTI_PORT_A, EXTI_EDGE_FALLING, Cb_CabinF4);
    Exti_Enable(EXTI_LINE_0);
    Exti_Enable(EXTI_LINE_1);
    Exti_Enable(EXTI_LINE_2);
    Exti_Enable(EXTI_LINE_3);

    Exti_Init(EXTI_LINE_4,  EXTI_PORT_B, EXTI_EDGE_FALLING, Cb_HallU1);
    Exti_Init(EXTI_LINE_5,  EXTI_PORT_B, EXTI_EDGE_FALLING, Cb_HallD2);
    Exti_Init(EXTI_LINE_6,  EXTI_PORT_B, EXTI_EDGE_FALLING, Cb_HallU2);
    Exti_Init(EXTI_LINE_7,  EXTI_PORT_B, EXTI_EDGE_FALLING, Cb_HallD3);
    Exti_Init(EXTI_LINE_8,  EXTI_PORT_B, EXTI_EDGE_FALLING, Cb_HallU3);
    Exti_Init(EXTI_LINE_9,  EXTI_PORT_B, EXTI_EDGE_FALLING, Cb_HallD4);
    Exti_Enable(EXTI_LINE_4);
    Exti_Enable(EXTI_LINE_5);
    Exti_Enable(EXTI_LINE_6);
    Exti_Enable(EXTI_LINE_7);
    Exti_Enable(EXTI_LINE_8);
    Exti_Enable(EXTI_LINE_9);

    Exti_Init(EXTI_LINE_10, EXTI_PORT_E, EXTI_EDGE_FALLING, Cb_Emergency);
    Exti_Init(EXTI_LINE_11, EXTI_PORT_E, EXTI_EDGE_FALLING, Cb_FloorS1);
    Exti_Init(EXTI_LINE_12, EXTI_PORT_E, EXTI_EDGE_FALLING, Cb_FloorS2);
    Exti_Init(EXTI_LINE_13, EXTI_PORT_E, EXTI_EDGE_FALLING, Cb_FloorS3);
    Exti_Init(EXTI_LINE_14, EXTI_PORT_E, EXTI_EDGE_FALLING, Cb_FloorS4);
    Exti_Enable(EXTI_LINE_10);
    Exti_Enable(EXTI_LINE_11);
    Exti_Enable(EXTI_LINE_12);
    Exti_Enable(EXTI_LINE_13);
    Exti_Enable(EXTI_LINE_14);

    /* ── Periodic timers (all non-blocking async) ── */
    Timer_DelayMsAsync(TIMER2, 50U,  Cb_SpiTick);   /* SPI exchange every 50 ms  */
    Timer_DelayMsAsync(TIMER4, 4U,   Cb_PwmRamp);   /* PWM ramp step every 4 ms  */
    Timer_DelayMsAsync(TIMER5, 500U, Cb_UartTick);  /* Telemetry every 500 ms    */

    UA_Str("[M] BOOT: init DONE\r\n");
}

/* ═══════════════ Main Loop ══════════════════════════════════════ */

void Master_App_Run(void)
{
    /* ── UART telemetry (500 ms, timer-driven) ── */
    if (g_flagsA.uart_telemetry_tick) {
        g_flagsA.uart_telemetry_tick = 0U;
        SendTelemetry();
    }

    /*
     * [FIX-5] pwm_ramp_tick consumed HERE, BEFORE Fsm_Run().
     * Fsm_Run() no longer checks this flag internally, so exactly one
     * Fsm_PwmRampStep() call is guaranteed per tick on the master.
     */
    if (g_flagsA.pwm_ramp_tick) {
        g_flagsA.pwm_ramp_tick = 0U;
        Fsm_PwmRampStep(&g_elevA);
    }

    /* ── Process hallway calls → dispatcher ── */
    ProcessHallCalls();

    /* ── Run elevator A FSM ── */
    Fsm_Run(&g_elevA, &g_flagsA);

    /* ── SPI sync tick (50 ms, timer-driven) ── */
    if (g_flagsA.spi_sync_tick) {
        g_flagsA.spi_sync_tick = 0U;
        Spi_StartExchangeCycle();

        /* Process door timer ticks (Master-only solution for TIM4 conflict) */
        if (g_doorTicks > 0U) {
            g_doorTicks--;
            if (g_doorTicks == 0U) {
                g_flagsA.door_timer_expired = 1U;
            }
        }
    }

    /* ── Check SPI completion ── */
    if (g_spiBusy && Spi1_GetExchangeResult()) {
        Spi_ProcessExchangeResult();
    }
}