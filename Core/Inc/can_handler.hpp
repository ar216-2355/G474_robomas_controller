#pragma once
#include "main.h" // HALドライバやFDCANハンドルのために必要
#include "fdcan.h"
#include "ring_buffer.hpp"
#include "usb_packet.hpp"

// リングバッファに保存するデータ型
struct CanFrame {
    uint32_t id;
    uint8_t  dlc;
    uint8_t  data[8];
};

// 外部からアクセスできるリングバッファの実体
extern RingBuffer<CanFrame, 64> can3_rx_buffer;

// 関数宣言
void CAN_Init();
void Send_All_Motor_Commands(); // 定期的に呼ぶ
void CAN_Transmit_Safe(FDCAN_HandleTypeDef *hfdcan, uint32_t id, uint8_t* data, uint8_t len);

// ---- CAN3 ID テーブル (操作パネル用)。割り込みで更新される ----
struct Can3Slot {
    uint32_t id;          // CAN ID | CAN3_ID_EXT | CAN3_ID_RTR
    uint8_t  dlc;
    uint8_t  data[8];
    uint32_t count, ts_ms;
    uint8_t  dirty;       // 未送信の更新あり
    uint32_t sent_ms;     // 最後にパネルへ送った時刻
};
extern Can3Slot can3_tab[CAN3_MAX_IDS];
extern volatile uint8_t can3_n_ids;
extern volatile uint32_t can3_lost;
extern volatile uint32_t can_rx_count[3]; // CAN1, CAN2, CAN3

void CAN3_Clear();
void CAN_PollBus(uint32_t now);          // 10 ms ごと
const CanBusStat *CAN_GetBusStat();      // [0] CAN1 [1] CAN2 [2] CAN3
