/**
 * ipc_packet.h
 *
 * Shared SPI IPC frame definition for the Dual-Elevator System.
 * Used by BOTH Master (Board A) and Slave (Board B).
 *
 * ┌──────────┬──────────┬──────────┬──────────┬──────────┬──────────┬──────────┬──────────┐
 * │  Byte 0  │  Byte 1  │  Byte 2  │  Byte 3  │  Byte 4  │  Byte 5  │  Byte 6  │  Byte 7  │
 * │  HEADER  │  FLOOR   │  STATE   │   DIR    │ QUEUE_LO │ QUEUE_HI │  FLAGS   │ CHECKSUM │
 * │  0xA5    │ cur_flr  │ fsm_st   │ dir_code │  bits    │  bits    │ bit-fld  │ XOR 0–6  │
 * └──────────┴──────────┴──────────┴──────────┴──────────┴──────────┴──────────┴──────────┘
 *
 *  Created on: 2026-05-13
 */

#ifndef IPC_PACKET_H
#define IPC_PACKET_H

#include "Std_Types.h"

/* ───────────────────────── Frame constants ───────────────────────── */

#define IPC_HEADER_MAGIC   0xA5U
#define IPC_FRAME_LEN      8U

/* ───────────────────────── Byte 1: Current Floor ─────────────────── */
/* Values: 1, 2, 3, 4  (floor number; 0 = unknown / init)            */

/* ───────────────────────── Byte 2: FSM State ─────────────────────── */
#define IPC_STATE_IDLE          0x00U
#define IPC_STATE_MOVING_UP     0x01U
#define IPC_STATE_MOVING_DOWN   0x02U
#define IPC_STATE_DOORS_OPEN    0x03U
#define IPC_STATE_EMERGENCY     0x04U

/* ───────────────────────── Byte 3: Direction ─────────────────────── */
#define IPC_DIR_NONE            0x00U
#define IPC_DIR_UP              0x01U
#define IPC_DIR_DOWN            0x02U

/* ───────────────────────── Bytes 4–5: Pending Request Queue ──────── */
/*
 * 16-bit field spread across QUEUE_LO (byte 4) and QUEUE_HI (byte 5).
 *
 * QUEUE_LO (byte 4):
 *   bit 0 = cabin request Floor 1
 *   bit 1 = cabin request Floor 2
 *   bit 2 = cabin request Floor 3
 *   bit 3 = cabin request Floor 4
 *   bit 4 = hallway UP   call Floor 1  (assigned by Master)
 *   bit 5 = hallway DOWN call Floor 2  (assigned by Master)
 *   bit 6 = hallway UP   call Floor 2  (assigned by Master)
 *   bit 7 = hallway DOWN call Floor 3  (assigned by Master)
 *
 * QUEUE_HI (byte 5):
 *   bit 0 = hallway UP   call Floor 3  (assigned by Master)
 *   bit 1 = hallway DOWN call Floor 4  (assigned by Master)
 *   bit 2–7 = reserved (0)
 */

/* Cabin request bit positions within the 16-bit queue */
#define IPC_Q_CABIN_F1      0U   /* bit 0 */
#define IPC_Q_CABIN_F2      1U   /* bit 1 */
#define IPC_Q_CABIN_F3      2U   /* bit 2 */
#define IPC_Q_CABIN_F4      3U   /* bit 3 */

/* Hallway call bit positions within the 16-bit queue */
#define IPC_Q_HALL_U1       4U   /* bit 4  – Floor 1 UP   */
#define IPC_Q_HALL_D2       5U   /* bit 5  – Floor 2 DOWN */
#define IPC_Q_HALL_U2       6U   /* bit 6  – Floor 2 UP   */
#define IPC_Q_HALL_D3       7U   /* bit 7  – Floor 3 DOWN */
#define IPC_Q_HALL_U3       8U   /* bit 8  – Floor 3 UP   */
#define IPC_Q_HALL_D4       9U   /* bit 9  – Floor 4 DOWN */

/* ───────────────────────── Byte 6: Flags ─────────────────────────── */
/*
 *   bit 0 = emergency_active
 *   bit 1 = comm_fault  (set by Master when Slave times out)
 *   bit 2 = doors_blocked
 *   bit 3 = dispatcher_cmd_valid  (Master→Slave: "new assignment in queue")
 *   bit 4–7 = reserved
 */
#define IPC_FLAG_EMERGENCY       (1U << 0)
#define IPC_FLAG_COMM_FAULT      (1U << 1)
#define IPC_FLAG_DOORS_BLOCKED   (1U << 2)
#define IPC_FLAG_DISPATCH_CMD    (1U << 3)

/* ───────────────────────── Packet Structure ──────────────────────── */

typedef struct {
    uint8 header;       /* Byte 0: must be IPC_HEADER_MAGIC (0xA5)   */
    uint8 floor;        /* Byte 1: current floor (1–4, 0=unknown)    */
    uint8 state;        /* Byte 2: FSM state code                    */
    uint8 direction;    /* Byte 3: direction code                    */
    uint8 queue_lo;     /* Byte 4: queue bits [7:0]                  */
    uint8 queue_hi;     /* Byte 5: queue bits [15:8]                 */
    uint8 flags;        /* Byte 6: status flags bit-field            */
    uint8 checksum;     /* Byte 7: XOR of bytes 0–6                  */
} IpcPacket_t;

/* ───────────────────────── Helper Functions ──────────────────────── */

/**
 * @brief  Compute XOR checksum over the first 7 bytes of a raw buffer.
 * @param  buf  pointer to 8-byte frame (only bytes 0–6 are used)
 * @return XOR of buf[0]..buf[6]
 */
static inline uint8 Ipc_ComputeChecksum(const uint8 *buf)
{
    uint8 cs = 0U;
    uint8 i;
    for (i = 0U; i < (IPC_FRAME_LEN - 1U); i++) {
        cs ^= buf[i];
    }
    return cs;
}

/**
 * @brief  Build the checksum field inside a packet struct.
 *         Call this AFTER filling bytes 0–6.
 */
static inline void Ipc_BuildChecksum(IpcPacket_t *pkt)
{
    pkt->checksum = Ipc_ComputeChecksum((const uint8 *)pkt);
}

/**
 * @brief  Validate a received frame.
 * @return TRUE if header == 0xA5 AND computed checksum matches byte 7.
 */
static inline boolean Ipc_Validate(const IpcPacket_t *pkt)
{
    if (pkt->header != IPC_HEADER_MAGIC) {
        return FALSE;
    }
    uint8 computed = Ipc_ComputeChecksum((const uint8 *)pkt);
    return (computed == pkt->checksum) ? TRUE : FALSE;
}

/**
 * @brief  Pack current elevator state into an IPC packet.
 */
static inline void Ipc_Pack(IpcPacket_t *pkt,
                             uint8 floor, uint8 state, uint8 dir,
                             uint16 queue, uint8 flags)
{
    pkt->header    = IPC_HEADER_MAGIC;
    pkt->floor     = floor;
    pkt->state     = state;
    pkt->direction = dir;
    pkt->queue_lo  = (uint8)(queue & 0xFFU);
    pkt->queue_hi  = (uint8)((queue >> 8) & 0xFFU);
    pkt->flags     = flags;
    Ipc_BuildChecksum(pkt);
}

/**
 * @brief  Extract the 16-bit queue from a packet.
 */
static inline uint16 Ipc_GetQueue(const IpcPacket_t *pkt)
{
    return (uint16)pkt->queue_lo | ((uint16)pkt->queue_hi << 8);
}

#endif /* IPC_PACKET_H */
