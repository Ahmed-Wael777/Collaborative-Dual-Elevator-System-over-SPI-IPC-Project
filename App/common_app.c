/**
 * common_app.c
 *
 * Implementation of shared application logic and helpers.
 *
 *  Created on: 2026-05-14
 */

#include "common_app.h"
#include <stddef.h>

/* Static pointers to local application state */
static ElevatorState_t *g_pElev = NULL;
static IsrFlags_t      *g_pFlags = NULL;

void Common_App_Link(ElevatorState_t *elev, IsrFlags_t *flags)
{
    g_pElev  = elev;
    g_pFlags = flags;
}

void Common_EnterCritical(void) { __asm volatile ("cpsid i" ::: "memory"); }
void Common_ExitCritical(void)  { __asm volatile ("cpsie i" ::: "memory"); }

const char *Common_StateName(FsmState_t s)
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

const char *Common_DirName(Direction_t d)
{
    switch (d) {
        case DIR_UP:   return "UP";
        case DIR_DOWN: return "DN";
        default:       return "--";
    }
}

void Common_U8ToStr(uint8 val, char *buf)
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

void Common_AppendStr(char *dst, uint32 *pos, const char *src)
{
    while (*src) { dst[(*pos)++] = *src++; }
}

void Common_AppendU8(char *dst, uint32 *pos, uint8 val)
{
    char tmp[4];
    Common_U8ToStr(val, tmp);
    Common_AppendStr(dst, pos, tmp);
}

/* ═══════════════ Common ISR Callbacks ════════════════════════════ */

void Common_Cb_CabinF1(void) { if (g_pFlags) g_pFlags->cabin_request[0] = 1U; }
void Common_Cb_CabinF2(void) { if (g_pFlags) g_pFlags->cabin_request[1] = 1U; }
void Common_Cb_CabinF3(void) { if (g_pFlags) g_pFlags->cabin_request[2] = 1U; }
void Common_Cb_CabinF4(void) { if (g_pFlags) g_pFlags->cabin_request[3] = 1U; }

void Common_Cb_Emergency(void)
{
    if (g_pElev && g_pFlags) {
        if (g_pElev->state == FSM_EMERGENCY) {
            g_pFlags->emergency_release = 1U;
        } else {
            g_pFlags->emergency_stop = 1U;
        }
    }
}

void Common_Cb_FloorS1(void) { if (g_pFlags) g_pFlags->floor_arrived[0] = 1U; }
void Common_Cb_FloorS2(void) { if (g_pFlags) g_pFlags->floor_arrived[1] = 1U; }
void Common_Cb_FloorS3(void) { if (g_pFlags) g_pFlags->floor_arrived[2] = 1U; }
void Common_Cb_FloorS4(void) { if (g_pFlags) g_pFlags->floor_arrived[3] = 1U; }
