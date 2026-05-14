/**
 * common_app.h
 *
 * Common application logic and helpers shared by both Master and Slave MCUs.
 *
 *  Created on: 2026-05-14
 */

#ifndef COMMON_APP_H
#define COMMON_APP_H

#include "Std_Types.h"
#include "elevator_fsm.h"
#include "ipc_packet.h"

/* Peripheral headers required by both apps */
#include "Gpio.h"
#include "Exti.h"
#include "Spi.h"
#include "stm32f401xe.h"
#include "Usart.h"
#include "Pwm.h"
#include "Timer.h"
#include "Nvic.h"
#include "Rcc.h"

/* ═══════════════ Common Hall call bit mask ═══════════════════════ */
#define HALL_BITS_MASK  ( (1U << IPC_Q_HALL_U1) | (1U << IPC_Q_HALL_D2) \
                        | (1U << IPC_Q_HALL_U2) | (1U << IPC_Q_HALL_D3) \
                        | (1U << IPC_Q_HALL_U3) | (1U << IPC_Q_HALL_D4) )

/* ═══════════════ Critical Section helpers ═════════════════════════ */
void Common_EnterCritical(void);
void Common_ExitCritical(void);

/* ═══════════════ Telemetry helpers ════════════════════════════════ */
const char *Common_StateName(FsmState_t s);
const char *Common_DirName(Direction_t d);
void Common_U8ToStr(uint8 val, char *buf);
void Common_AppendStr(char *dst, uint32 *pos, const char *src);
void Common_AppendU8(char *dst, uint32 *pos, uint8 val);

/* ═══════════════ Common ISR Callbacks ════════════════════════════ */
/* These are shared by both Master and Slave for cabin and floor sensors */
void Common_Cb_CabinF1(void);
void Common_Cb_CabinF2(void);
void Common_Cb_CabinF3(void);
void Common_Cb_CabinF4(void);
void Common_Cb_Emergency(void);
void Common_Cb_FloorS1(void);
void Common_Cb_FloorS2(void);
void Common_Cb_FloorS3(void);
void Common_Cb_FloorS4(void);

/* ═══════════════ Linkage ══════════════════════════════════════════ */
/**
 * @brief  Links the common ISR callbacks to the local application state.
 *         Must be called during application init.
 */
void Common_App_Link(ElevatorState_t *elev, IsrFlags_t *flags);

#endif /* COMMON_APP_H */
