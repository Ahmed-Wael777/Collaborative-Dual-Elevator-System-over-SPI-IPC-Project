/**
 * slave_app.h
 *
 * Application layer for the SLAVE MCU (Board B, Elevator B).
 * Receives hallway call assignments exclusively via SPI from Master.
 *
 *  Created on: 2026-05-13
 */

#ifndef SLAVE_APP_H
#define SLAVE_APP_H

#include "Std_Types.h"
#include "elevator_fsm.h"
#include "ipc_packet.h"

#define TELEMETRY_TICK_MS     100U   /* 10 Hz display */

/**
 * @brief  Slave application initialisation.
 */
void Slave_App_Init(void);

/**
 * @brief  Slave application main loop (call in while(1)).
 */
void Slave_App_Run(void);

#endif /* SLAVE_APP_H */
