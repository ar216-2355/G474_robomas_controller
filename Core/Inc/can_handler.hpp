#pragma once
#include "main.h" // HAL / FDCAN handles
#include "fdcan.h"
#include "ring_buffer.hpp"
#include "rbm_protocol.h"

#define CAN_BUS_COUNT 3

// CAN1 / CAN2: RoboMaster ESCs (feedback 0x201-0x208, commands 0x200 / 0x1FF) plus any other device.
// CAN3: any device. Every bus can send and receive other frames.

// received frame for the host (bus = 1..3)
struct CanFrame {
    uint32_t id;
    uint8_t  bus;
    uint8_t  flags;   // RBM_CANF_EXT | RBM_CANF_RTR
    uint8_t  dlc;
    uint8_t  data[8];
    uint32_t ts_ms;
};

// frames received on any bus except RoboMaster feedback (filled by the RX interrupt)
extern RingBuffer<CanFrame, 128> can_rx_buffer;

void CAN_Init();
// ESC current command frame (0x200 / 0x1FF) on CAN1 / CAN2, from the 1 kHz control interrupt
void CAN_SendMotorFrame(uint8_t bus, uint32_t id, const uint8_t *data);

// queue a frame for transmission (main loop context). false: rejected (reserved ID) or queue full
bool CAN_Send(uint8_t bus, uint32_t id, uint8_t flags, const uint8_t *data, uint8_t dlc);
void CAN_ServiceTx();                    // moves queued frames into the TX FIFOs (call every loop)
bool CAN_IsReservedId(uint8_t bus, uint32_t id, uint8_t flags);

// E-stop broadcast on CAN1-3 (standard ID, DLC 1): 0x000 (data 00) while stopped, 0x001 while released
// with data 00 = READY / 01 = DRIVE (the start switch: RoboMaster motors and iwashi boards move only in DRIVE).
// Sent every CAN_ESTOP_PERIOD_MS and immediately when the state changes. Host requests for these IDs are refused.
#define CAN_ID_ESTOP          0x000u
#define CAN_ID_ESTOP_RELEASE  0x001u
#define CAN_ESTOP_PERIOD_MS   100u
#define CAN_ESTOP_DRIVE       0x01u   // 0x001 data bit0
void CAN_SetEStop(bool stopped, bool drive, uint32_t now);   // main loop, every iteration

// ---- ID table for the panel (RX and TX of all buses). Updated from the RX interrupt and the main loop ----
struct CanSlot {
    uint32_t id;
    uint8_t  bus;         // 1..3
    uint8_t  flags;       // RBM_CANF_EXT | RBM_CANF_RTR | RBM_CANF_TX
    uint8_t  dlc;
    uint8_t  data[8];
    uint32_t count, ts_ms;
    uint8_t  dirty;       // changed since it was last sent to the panel
    uint32_t sent_ms;
};
extern CanSlot can_tab[CAN_MAX_IDS];
extern volatile uint8_t can_n_ids;

void CAN_Clear(uint8_t bus_mask);        // bit0 CAN1 .. bit2 CAN3, 0 = all
void CAN_PollBus(uint32_t now);          // every 10 ms
const CanBusStat *CAN_GetBusStat();      // [0] CAN1 [1] CAN2 [2] CAN3

// is this a RoboMaster feedback frame consumed by the motor objects? (bus 1/2, std data 0x201-0x208)
static inline bool CAN_IsMotorFeedback(uint8_t bus, uint32_t id, uint8_t flags) {
    return (bus == 1 || bus == 2) && !(flags & (RBM_CANF_EXT | RBM_CANF_RTR)) && id >= 0x201 && id <= 0x208;
}
