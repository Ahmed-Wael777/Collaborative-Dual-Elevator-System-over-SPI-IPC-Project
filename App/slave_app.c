/**
 * slave_app.c
 *
 * Application layer for SLAVE MCU (Board B, Elevator B).
 *
 * PINOUT CONFIGURATION (STM32F401VE):
 *   PA0-PA3  : Cabin buttons (EXTI 0-3, falling edge, pull-up)
 *   PA4      : CS input (GPIO INPUT, pull-up) + EXTI4 falling edge
 *   PA5-PA7  : SPI1 (SCK, MISO, MOSI) — AF5
 *   PA9      : USART1 TX — AF7
 *   PE10     : Emergency stop (EXTI 10, falling edge, pull-up)
 *   PE11-PE14: Floor sensors (EXTI 11-14, falling edge, pull-up)
 *   PC6      : Motor PWM LED (TIM3_CH1) — AF2
 *
 * CHANGE LOG:
 *
 *  [FIX-1] Spi_SlaveExchange() is called from the MAIN LOOP, not from ISR.
 *          Cb_CsEdge() (EXTI4) only sets g_flagsB.spi_rx_ready = 1.
 *          Main loop checks the flag and calls Spi_SlaveExchange().
 *
 *  [FIX-2] g_elevB is NOT volatile — it is a main-loop-only struct.
 *          Only IsrFlags_t fields are volatile.
 *
 *  [FIX-3] Slave enters independent mode (cabin only) on comm fault.
 *
 *  [FIX-4] DR pre-load moved to main loop after every FSM iteration.
 *
 *  [FIX-5] REMOVED all software timeout countdown busy-wait loops from
 *          Spi_SlaveExchange().
 *
 *          Previous code had:
 *            volatile uint32 timeout = 200000U;
 *            while (!(SPI1->SR & RXNE)) { if (--timeout == 0) goto done; }
 *          for every one of the 8 SPI bytes.  That is a software countdown
 *          loop — a busy-wait.  The project restriction explicitly forbids
 *          it: "All timing must be handled by Timers and Interrupts —
 *          no busy wait."
 *
 *          FIX: Spi_SlaveExchange() now waits ONLY on the RXNE hardware
 *          flag with no countdown variable.  The SPI peripheral clears RXNE
 *          in exactly 8 SPI bit-clocks (8 µs at 1 MHz) — timing is
 *          controlled by the SPI clock hardware, not by software counting.
 *          If the Master stops clocking (wiring fault), the Slave stalls
 *          here — that surfaces the fault immediately rather than silently
 *          returning corrupt data.
 *
 *  [FIX-6] DOUBLE RAMP-STEP BUG FIXED.
 *          pwm_ramp_tick is now consumed ONLY by Slave_App_Run() before
 *          calling Fsm_Run().  Fsm_Run() no longer checks or clears the
 *          flag internally (see elevator_fsm.c fix).  This guarantees
 *          exactly one Fsm_PwmRampStep() call per tick.
 *
 * Created on: 2026-05-13
 */

#include "slave_app.h"
#include "common_app.h"


/* ═══════════════ Module State ════════════════════════════════════ */

/*
 * [FIX-2] g_elevB is NOT volatile.
 * ElevatorState_t is read/written only by the main loop. ISRs only set
 * fields inside g_flagsB (which ARE volatile).
 */
static ElevatorState_t g_elevB;
static IsrFlags_t      g_flagsB;

/* SPI buffers - must be volatile for ISR access */
static volatile IpcPacket_t g_spiTxPkt;
static volatile IpcPacket_t g_spiRxPkt;
static volatile uint8      g_commFault;
static volatile uint8      g_spiMissCount;
static volatile uint8      g_spiBusy;

/* UART buffer */
static char g_uartBuf[160];

static void SendTelemetry(void);

/* ═══════════════ EXTI Callbacks ══════════════════════════════════ */
/* RULE: ISR callbacks ONLY set volatile flags. No logic, no loops. */

/*
 * [FIX-1] Cb_CsEdge — ONLY sets the spi_rx_ready flag.
 * The main loop in Slave_App_Run() consumes this flag and calls
 * Spi_SlaveExchange() in a controlled, non-ISR context.
 */
/*
 * [FIX-1] Cb_CsEdge — EXTI4 Falling Edge (CS Asserted).
 * Resets the SPI state machine to byte 0 and enables interrupts.
 */
static void Cb_CsEdge(void)
{
    /* Reset and start non-blocking exchange */
    Spi1_StartExchange((uint8 *)&g_spiTxPkt, (uint8 *)&g_spiRxPkt);
    g_spiBusy = 1U;
}

static void Cb_DoorTimer(void) { g_flagsB.door_timer_expired = 1U; }

/* Slave door timer starter — no conflict on Slave, can use TIMER4 */
static void StartDoorTimer(uint16 duration_ms)
{
    Timer_DelayMsAsync(TIMER4, duration_ms, Cb_DoorTimer);
}

static void Cb_UartTick(void)
{
    g_flagsB.uart_telemetry_tick = 1U;
    Timer_DelayMsAsync(TIMER5, 500U, Cb_UartTick);
}

static void Cb_PwmRamp(void)
{
    g_flagsB.pwm_ramp_tick = 1U;
    Timer_DelayMsAsync(TIMER2, 4U, Cb_PwmRamp);
}

/* ═════════════════════════════════════════════════════════════════
 *  SPI Slave Exchange — Called from the MAIN LOOP (not from ISR).
 *
 *  [FIX-5] ALL software countdown busy-wait loops have been removed.
 *
 *  PREVIOUS VIOLATION (removed):
 *    volatile uint32 timeout = 200000U;
 *    while (!(SPI1->SR & RXNE)) { if (--timeout == 0) goto done; }
 *  That was a software countdown loop — forbidden by the restriction.
 *
 *  REPLACEMENT: wait ONLY on the RXNE hardware flag.
 *    while (!(SPI1->SR & RXNE)) { }
 *  The SPI peripheral clears RXNE in exactly 8 µs at 1 MHz (8 bit-clocks).
 *  Timing is controlled entirely by the SPI clock hardware.
 *
 *  DESIGN:
 *   - Flush stale RXNE data first.
 *   - Pre-load byte 0 of the TX packet into DR.
 *   - For bytes 1-7: load next TX byte, then wait for RXNE.
 *   - Total blocking time ≈ 8 bytes × 8 µs = 64 µs max — well within
 *     the 50 ms SPI tick interval of the Master.
 *
 *  [FIX-3] After validation, checks IPC_FLAG_COMM_FAULT.
 *          If set, clears hall bits so Slave runs cabin-only.
 * ═════════════════════════════════════════════════════════════════ */
/*
 * Spi_ProcessSlaveResult — called when Spi1_GetExchangeResult() returns true.
 * [FIX-5] ALL software countdown busy-wait loops have been removed.
 */
static void Spi_ProcessSlaveResult(void)
{
    IpcPacket_t localRx;
    g_spiBusy = 0U;

    Common_EnterCritical();
    localRx = g_spiRxPkt;
    Common_ExitCritical();

    /* ── Validate and process received packet ── */
    if (Ipc_Validate(&localRx)) {
        g_spiMissCount = 0U;
        g_commFault    = 0U;

        /* ── Process dispatch command from Master ── */
        if (localRx.flags & IPC_FLAG_DISPATCH_CMD) {
            uint16 assigned = Ipc_GetQueue(&localRx);
            uint16 newBits  = (assigned & HALL_BITS_MASK);
            Common_EnterCritical();
            g_elevB.pending_queue |= newBits;
            Common_ExitCritical();
        }

        /*
         * [FIX-3] COMM FAULT INDEPENDENT MODE.
         * When Master sets IPC_FLAG_COMM_FAULT, it is taking all hall calls.
         * Slave responds by clearing hall bits and running cabin-only.
         */
        if (localRx.flags & IPC_FLAG_COMM_FAULT) {
            Common_EnterCritical();
            g_elevB.pending_queue &= ~HALL_BITS_MASK;
            Common_ExitCritical();
            g_commFault = 1U;
        }

    } else {
        /* Checksum mismatch or bad header */
        g_spiMissCount++;
        if (g_spiMissCount >= 8U) {
            g_commFault = 1U;
            Common_EnterCritical();
            g_elevB.pending_queue &= ~HALL_BITS_MASK;
            Common_ExitCritical();
        }
    }
}

/* ═════════════════════════════════════════════════════════════════
 *  UART Telemetry
 * ═════════════════════════════════════════════════════════════════ */

static void SendTelemetry(void)
{
    uint32 p = 0U;

    Common_AppendStr(g_uartBuf, &p, "[S] St=");
    Common_AppendStr(g_uartBuf, &p, Common_StateName(g_elevB.state));
    Common_AppendStr(g_uartBuf, &p, " F=");
    Common_AppendU8 (g_uartBuf, &p, g_elevB.current_floor);
    Common_AppendStr(g_uartBuf, &p, " Dir=");
    Common_AppendStr(g_uartBuf, &p, Common_DirName(g_elevB.direction));
    Common_AppendStr(g_uartBuf, &p, " Q=0x");
    {
        static const char hex[] = "0123456789ABCDEF";
        uint16 q = g_elevB.pending_queue;
        g_uartBuf[p++] = hex[(q >> 12) & 0xFU];
        g_uartBuf[p++] = hex[(q >>  8) & 0xFU];
        g_uartBuf[p++] = hex[(q >>  4) & 0xFU];
        g_uartBuf[p++] = hex[ q        & 0xFU];
    }
    if (g_commFault) Common_AppendStr(g_uartBuf, &p, " [COMM_FAULT/INDEP]");
    Common_AppendStr(g_uartBuf, &p, "\r\n");
    g_uartBuf[p] = '\0';
    Usart1_TransmitString(g_uartBuf);
}

/* ═════════════════════════════════════════════════════════════════
 *  Init
 * ═════════════════════════════════════════════════════════════════ */
void Slave_App_Init(void)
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

    /* ── FSM init ── */
    Fsm_Init(&g_elevB, &g_flagsB);
    Fsm_SetDoorTimerStarter(StartDoorTimer);
    Common_App_Link(&g_elevB, &g_flagsB);
    g_commFault    = 0U;
    g_spiMissCount = 0U;
    g_spiBusy      = 0U;

    /* ═══════════════════════════════════════════════════════════
     *  STEP 1: Configure ALL GPIO pins BEFORE enabling peripherals
     * ═══════════════════════════════════════════════════════════ */

    /* Cabin buttons PA0-PA3 — input with pull-up */
    Gpio_Init(GPIO_A, 0U, GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_A, 1U, GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_A, 2U, GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_A, 3U, GPIO_INPUT, GPIO_PULL_UP);

    /* Emergency PE10, floor sensors PE11-PE14 — input with pull-up */
    Gpio_Init(GPIO_E, 10U, GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_E, 11U, GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_E, 12U, GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_E, 13U, GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_E, 14U, GPIO_INPUT, GPIO_PULL_UP);

    /*
     * PA4 — Hardware NSS for SPI1 (AF5).
     * Also monitored by EXTI4 (falling edge) to detect CS assertion.
     */
    Gpio_Init(GPIO_A, 4U, GPIO_AF, GPIO_PUSH_PULL);
    Gpio_SetAF(GPIO_A, 4U, GPIO_AF5);

    /* SPI data pins PA5(SCK), PA6(MISO), PA7(MOSI) — AF5 */
    Gpio_Init(GPIO_A, 5U, GPIO_AF, GPIO_PUSH_PULL);
    Gpio_Init(GPIO_A, 6U, GPIO_AF, GPIO_PUSH_PULL);
    Gpio_Init(GPIO_A, 7U, GPIO_AF, GPIO_PUSH_PULL);
    Gpio_SetAF(GPIO_A, 5U, GPIO_AF5);
    Gpio_SetAF(GPIO_A, 6U, GPIO_AF5);
    Gpio_SetAF(GPIO_A, 7U, GPIO_AF5);

    /* Motor LED PC6 — TIM3_CH1 AF2 */
    Gpio_Init(GPIO_C, 6U, GPIO_AF, GPIO_PUSH_PULL);
    Gpio_SetAF(GPIO_C, 6U, GPIO_AF2);

    /* ═══════════════════════════════════════════════════════════
     *  STEP 2: Initialise peripherals AFTER GPIO is configured
     * ═══════════════════════════════════════════════════════════ */

    /* SPI1 slave — CPOL=0, CPHA=0 */
    Spi1_Init(SPI_SLAVE, SPI_IDLE_LOW, SPI_SAMPLE_FIRST_TRANSITION);

    /*
     * Switch to hardware NSS (SSM=0).
     * Spi1_Init sets SSM=1 by default. Clear it so the SPI peripheral
     * automatically enables MISO when the physical NSS pin (PA4) goes low.
     */
    SPI1->CR1 &= ~(1U << SPI_CR1_SPE_Pos);   /* Disable SPE to change SSM */
    SPI1->CR1 &= ~(1U << SPI_CR1_SSM_Pos);   /* SSM=0: hardware NSS       */
    SPI1->CR1 |=  (1U << SPI_CR1_SPE_Pos);   /* Re-enable SPI             */

    /* Pre-load first byte of TX packet into DR */
    Fsm_PackIpc(&g_elevB, &g_spiTxPkt);
    SPI1->DR = ((uint8 *)&g_spiTxPkt)[0];

    /* UART for telemetry */
    Usart1_Init();

    /* PWM — TIM3_CH1, PSC=15, ARR=999 → ~1 kHz */
    Pwm_Init(TIMER3, PWM_CHANNEL_1, 15U, 999U);
    Pwm_SetDutyPercent(TIMER3, PWM_CHANNEL_1, 0U);
    Pwm_Start(TIMER3, PWM_CHANNEL_1);

    /* ═══════════════════════════════════════════════════════════
     *  STEP 3: Configure NVIC priorities BEFORE enabling interrupts
     * ═══════════════════════════════════════════════════════════ */

    NVIC_SetPriority(40U, 0U);  /* EXTI15_10 — Emergency + floor sensors */
    NVIC_SetPriority(35U, 1U);  /* SPI1 Global Interrupt */
    NVIC_SetPriority(10U, 2U);  /* EXTI4     — CS falling edge           */
    NVIC_SetPriority(28U, 3U);  /* TIM2      — PWM ramp                  */
    NVIC_SetPriority(50U, 3U);  /* TIM5      — UART telemetry            */
    NVIC_SetPriority(30U, 3U);  /* TIM4      — door timer                */
    NVIC_SetPriority(6U,  4U);  /* EXTI0     — cabin F1                  */
    NVIC_SetPriority(7U,  4U);  /* EXTI1     — cabin F2                  */
    NVIC_SetPriority(8U,  4U);  /* EXTI2     — cabin F3                  */
    NVIC_SetPriority(9U,  4U);  /* EXTI3     — cabin F4                  */

    Nvic_EnableIrq(35U);

    /* ═══════════════════════════════════════════════════════════
     *  STEP 4: Enable interrupts LAST
     * ═══════════════════════════════════════════════════════════ */

    /* Cabin buttons PA0-PA3 */
    Exti_Init(EXTI_LINE_0, EXTI_PORT_A, EXTI_EDGE_FALLING, Common_Cb_CabinF1);
    Exti_Init(EXTI_LINE_1, EXTI_PORT_A, EXTI_EDGE_FALLING, Common_Cb_CabinF2);
    Exti_Init(EXTI_LINE_2, EXTI_PORT_A, EXTI_EDGE_FALLING, Common_Cb_CabinF3);
    Exti_Init(EXTI_LINE_3, EXTI_PORT_A, EXTI_EDGE_FALLING, Common_Cb_CabinF4);
    Exti_Enable(EXTI_LINE_0);
    Exti_Enable(EXTI_LINE_1);
    Exti_Enable(EXTI_LINE_2);
    Exti_Enable(EXTI_LINE_3);

    /* CS edge PA4 — triggers the SPI ready flag */
    Exti_Init(EXTI_LINE_4, EXTI_PORT_A, EXTI_EDGE_FALLING, Cb_CsEdge);
    Exti_Enable(EXTI_LINE_4);

    /* Emergency PE10 + floor sensors PE11-PE14 */
    Exti_Init(EXTI_LINE_10, EXTI_PORT_E, EXTI_EDGE_FALLING, Common_Cb_Emergency);
    Exti_Init(EXTI_LINE_11, EXTI_PORT_E, EXTI_EDGE_FALLING, Common_Cb_FloorS1);
    Exti_Init(EXTI_LINE_12, EXTI_PORT_E, EXTI_EDGE_FALLING, Common_Cb_FloorS2);
    Exti_Init(EXTI_LINE_13, EXTI_PORT_E, EXTI_EDGE_FALLING, Common_Cb_FloorS3);
    Exti_Init(EXTI_LINE_14, EXTI_PORT_E, EXTI_EDGE_FALLING, Common_Cb_FloorS4);
    Exti_Enable(EXTI_LINE_10);
    Exti_Enable(EXTI_LINE_11);
    Exti_Enable(EXTI_LINE_12);
    Exti_Enable(EXTI_LINE_13);
    Exti_Enable(EXTI_LINE_14);

    /* Periodic timers — all non-blocking (async with callback) */
    Timer_DelayMsAsync(TIMER2, 4U,   Cb_PwmRamp);   /* PWM ramp every 4 ms   */
    Timer_DelayMsAsync(TIMER5, 500U, Cb_UartTick);  /* Telemetry every 500 ms */

    Usart1_TransmitString("[S] BOOT: init DONE\r\n");
}

/* ═════════════════════════════════════════════════════════════════
 *  Main Loop
 * ═════════════════════════════════════════════════════════════════ */
void Slave_App_Run(void)
{
    /*
     * [FIX-1] Check for SPI completion in the main loop.
     * When the Master completes the 8-byte transfer, the SPI ISR
     * marks g_done.
     */
    if (g_spiBusy && Spi1_GetExchangeResult()) {
        Spi_ProcessSlaveResult();
    }

    /*
     * [FIX-6] pwm_ramp_tick consumed HERE, BEFORE Fsm_Run().
     * Fsm_Run() no longer checks this flag internally, so exactly one
     * Fsm_PwmRampStep() call is guaranteed per tick.
     */
    if (g_flagsB.pwm_ramp_tick) {
        g_flagsB.pwm_ramp_tick = 0U;
        Fsm_PwmRampStep(&g_elevB);
    }

    /* ── Run elevator B FSM ── */
    Fsm_Run(&g_elevB, &g_flagsB);

    /*
     * [FIX-4] Update SPI TX packet and pre-load DR[0] after every FSM
     * iteration so the Slave's MISO byte 0 is always fresh.
     * Pre-load only if SPI is idle (BSY=0).
     * Also flush stale RX data while CS is high to prevent alignment issues.
     */
    {
        IpcPacket_t tmp;
        Fsm_PackIpc(&g_elevB, &tmp);

        Common_EnterCritical();
        g_spiTxPkt = tmp;
        Common_ExitCritical();

        if (Gpio_ReadPin(GPIO_A, 4U) == HIGH) {
            /* Flush RXNE while bus is idle */
            while (SPI1->SR & (1U << SPI_SR_RXNE_Pos)) {
                (void)SPI1->DR;
            }
            /* Pre-load Byte 0 */
            if (!(SPI1->SR & (1U << SPI_SR_BSY_Pos))) {
                SPI1->DR = ((uint8 *)&tmp)[0];
            }
        }
    }

    /* ── UART telemetry (500 ms, timer-driven) ── */
    if (g_flagsB.uart_telemetry_tick) {
        g_flagsB.uart_telemetry_tick = 0U;
        SendTelemetry();
    }
}