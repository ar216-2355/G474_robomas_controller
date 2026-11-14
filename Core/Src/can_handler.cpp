#include "can_handler.hpp"
#include "robomas.hpp"
#include "my_LED.hpp"
#include <cstring>

// グローバル変数の実体定義
RingBuffer<CanFrame, 64> can3_rx_buffer;

// 外部参照
extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;
extern FDCAN_HandleTypeDef hfdcan3;
extern RoboMaster motors[16];

// ---------------------------------------------------------
// 内部関数: 数値(0-8)を FDCAN_DLC_BYTES_x に変換
// ---------------------------------------------------------
static uint32_t Get_FDCAN_DLC(uint8_t len) {
    switch (len) {
        case 0: return FDCAN_DLC_BYTES_0;
        case 1: return FDCAN_DLC_BYTES_1;
        case 2: return FDCAN_DLC_BYTES_2;
        case 3: return FDCAN_DLC_BYTES_3;
        case 4: return FDCAN_DLC_BYTES_4;
        case 5: return FDCAN_DLC_BYTES_5;
        case 6: return FDCAN_DLC_BYTES_6;
        case 7: return FDCAN_DLC_BYTES_7;
        case 8: return FDCAN_DLC_BYTES_8;
        default: return FDCAN_DLC_BYTES_8; // エラー時は8byte扱い
    }
}

// ---------------------------------------------------------
// 公開関数: 汎用CAN送信 (PCからの要求などで使用)
// ---------------------------------------------------------
void CAN_Transmit_Safe(FDCAN_HandleTypeDef *hfdcan, uint32_t id, uint8_t* data, uint8_t len) {
    FDCAN_TxHeaderTypeDef TxHeader;

    // A. IDタイプの設定 (11bit範囲内なら標準、それ以上なら拡張とみなす簡易ロジック)
    if (id <= 0x7FF) {
        TxHeader.Identifier = id;
        TxHeader.IdType = FDCAN_STANDARD_ID;
    } else {
        TxHeader.Identifier = id;
        TxHeader.IdType = FDCAN_EXTENDED_ID;
    }

    // B. フレーム設定
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = Get_FDCAN_DLC(len); // DLC変換
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_OFF;
    TxHeader.FDFormat = FDCAN_CLASSIC_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    // C. 送信 (FIFO空き確認などはHAL内部で行われるが、溢れるとドロップする)
    HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, data);
}

// ---------------------------------------------------------
// 内部関数: モーター制御用高速送信 (固定設定で軽量化)
// ---------------------------------------------------------
static void CAN_Tx_Internal_Motor(FDCAN_HandleTypeDef *hfdcan, uint32_t id, uint8_t* data) {
    FDCAN_TxHeaderTypeDef TxHeader;
    TxHeader.Identifier = id;
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_8; // モーターは常に8byte
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_OFF;
    TxHeader.FDFormat = FDCAN_CLASSIC_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, data);
}

// 初期化設定
static void CAN_Config_Instance(FDCAN_HandleTypeDef *hfdcan) {
    FDCAN_FilterTypeDef sFilterConfig;
    sFilterConfig.IdType = FDCAN_STANDARD_ID;
    sFilterConfig.FilterIndex = 0;
    sFilterConfig.FilterType = FDCAN_FILTER_MASK;
    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    sFilterConfig.FilterID1 = 0x000;
    sFilterConfig.FilterID2 = 0x000; // 全受信

    HAL_FDCAN_ConfigFilter(hfdcan, &sFilterConfig);
    // 拡張 ID / リモートフレームもすべて FIFO0 へ (CAN3 で自作機器を使うため)
    HAL_FDCAN_ConfigGlobalFilter(hfdcan, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0,
                                 FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);
    HAL_FDCAN_Start(hfdcan);
    HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST, 0);
}

void CAN_Init() {
    CAN_Config_Instance(&hfdcan1);
    CAN_Config_Instance(&hfdcan2);
    CAN_Config_Instance(&hfdcan3);
}

// ---------------------------------------------------------
// 公開関数: モーター指令の一括送信 (Timer割り込みから呼ぶ)
// ---------------------------------------------------------
void Send_All_Motor_Commands() {
    uint8_t tx_data[8];

    // --- FDCAN1: Motors 0-3 (ID 1-4) -> Send to 0x200 ---
    for (int i=0; i<4; i++) {
        int16_t cmd = motors[i].calculate();
        tx_data[i*2]   = (cmd >> 8) & 0xFF;
        tx_data[i*2+1] = cmd & 0xFF;
    }
    CAN_Tx_Internal_Motor(&hfdcan1, 0x200, tx_data);

    // --- FDCAN1: Motors 4-7 (ID 5-8) -> Send to 0x1FF ---
    for (int i=0; i<4; i++) {
        int16_t cmd = motors[4+i].calculate();
        tx_data[i*2]   = (cmd >> 8) & 0xFF;
        tx_data[i*2+1] = cmd & 0xFF;
    }
    CAN_Tx_Internal_Motor(&hfdcan1, 0x1FF, tx_data);

    // --- FDCAN2: Motors 8-11 (ID 1-4) -> Send to 0x200 ---
    for (int i=0; i<4; i++) {
        int16_t cmd = motors[8+i].calculate();
        tx_data[i*2]   = (cmd >> 8) & 0xFF;
        tx_data[i*2+1] = cmd & 0xFF;
    }
    CAN_Tx_Internal_Motor(&hfdcan2, 0x200, tx_data);

    // --- FDCAN2: Motors 12-15 (ID 5-8) -> Send to 0x1FF ---
    for (int i=0; i<4; i++) {
        int16_t cmd = motors[12+i].calculate();
        tx_data[i*2]   = (cmd >> 8) & 0xFF;
        tx_data[i*2+1] = cmd & 0xFF;
    }
    CAN_Tx_Internal_Motor(&hfdcan2, 0x1FF, tx_data);
}


// ---------------------------------------------------------
// 受信 (FDCAN1/2/3 共通の割り込みコールバック)
//   G474 の Rx FIFO は 3 段しかないので、割り込みごとに FIFO を空になるまで読む。
// ---------------------------------------------------------
volatile uint32_t can_rx_count[3];
Can3Slot can3_tab[CAN3_MAX_IDS];
volatile uint8_t can3_n_ids;
volatile uint32_t can3_lost;

static void can3_table_put(uint32_t id, uint8_t dlc, const uint8_t *d, uint32_t now) {
    int i;
    for (i = 0; i < can3_n_ids; i++) if (can3_tab[i].id == id) break;
    if (i == can3_n_ids) {
        if (can3_n_ids >= CAN3_MAX_IDS) { can3_lost++; return; }
        memset(&can3_tab[i], 0, sizeof(can3_tab[i]));
        can3_tab[i].id = id;
        can3_n_ids = (uint8_t)(i + 1);
    }
    Can3Slot &s = can3_tab[i];
    s.dlc = dlc;
    memcpy(s.data, d, 8);
    s.count++;
    s.ts_ms = now;
    s.dirty = 1;
}

void CAN3_Clear() {
    HAL_NVIC_DisableIRQ(FDCAN3_IT0_IRQn);
    can3_n_ids = 0;
    can3_lost = 0;
    can_rx_count[2] = 0;
    memset(can3_tab, 0, sizeof(can3_tab));
    HAL_NVIC_EnableIRQ(FDCAN3_IT0_IRQn);
}

extern "C" void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs) {
    if (hfdcan->Instance == FDCAN3 && (RxFifo0ITs & FDCAN_IT_RX_FIFO0_MESSAGE_LOST)) can3_lost++;

    FDCAN_RxHeaderTypeDef RxHeader;
    uint8_t RxData[8];
    uint32_t now = HAL_GetTick();

    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0) {
        memset(RxData, 0, sizeof(RxData));
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, RxData) != HAL_OK) break;
        bool std_data = (RxHeader.IdType == FDCAN_STANDARD_ID) && (RxHeader.RxFrameType == FDCAN_DATA_FRAME);
        uint8_t dlc = (uint8_t)(RxHeader.DataLength > 8 ? 8 : RxHeader.DataLength); // G4: DLC は 0..8 のまま

        // FDCAN1: Motors 1-8 / FDCAN2: Motors 9-16
        if (hfdcan->Instance == FDCAN1 || hfdcan->Instance == FDCAN2) {
            int base = (hfdcan->Instance == FDCAN1) ? 0 : 8;
            can_rx_count[base ? 1 : 0]++;
            if (std_data && dlc == 8 && RxHeader.Identifier >= 0x201 && RxHeader.Identifier <= 0x208) {
                motors[(RxHeader.Identifier - 0x201) + base].updateFeedback(RxData);
            }
        }
        // FDCAN3: 汎用 (PC へは従来どおり 0xCACA で転送、操作パネルへは ID テーブル)
        else if (hfdcan->Instance == FDCAN3) {
            can_rx_count[2]++;
            CanFrame frame;
            frame.id = RxHeader.Identifier;
            frame.dlc = dlc;
            memcpy(frame.data, RxData, 8);
            can3_rx_buffer.push(frame);

            uint32_t tid = RxHeader.Identifier;
            if (RxHeader.IdType == FDCAN_EXTENDED_ID) tid |= CAN3_ID_EXT;
            if (RxHeader.RxFrameType == FDCAN_REMOTE_FRAME) tid |= CAN3_ID_RTR;
            can3_table_put(tid, dlc, RxData, now);
        }
    }

    if (hfdcan->Instance == FDCAN1) CAN1_LED();
    else if (hfdcan->Instance == FDCAN2) CAN2_LED();
    else if (hfdcan->Instance == FDCAN3) CAN3_LED();
}

// ---------------------------------------------------------
// バス状態 (10 ms ごとに呼ぶ)。バスオフからは自動復帰させる
// ---------------------------------------------------------
static CanBusStat bus_stat[3];
static uint8_t bus_lec[3];
static uint32_t bus_lec_ms[3];

void CAN_PollBus(uint32_t now) {
    FDCAN_HandleTypeDef *h[3] = { &hfdcan1, &hfdcan2, &hfdcan3 };
    for (int i = 0; i < 3; i++) {
        uint32_t psr = h[i]->Instance->PSR;          // 読むと LEC は 7 に戻る
        uint32_t ecr = h[i]->Instance->ECR;
        uint32_t lec = psr & FDCAN_PSR_LEC;
        if (lec != 0 && lec != 7) { bus_lec[i] = (uint8_t)lec; bus_lec_ms[i] = now; }
        if (bus_lec[i] && now - bus_lec_ms[i] > 1000) bus_lec[i] = 0;
        bus_stat[i].tec = (uint8_t)(ecr & FDCAN_ECR_TEC);
        bus_stat[i].rec = (uint8_t)((ecr & FDCAN_ECR_REC) >> FDCAN_ECR_REC_Pos);
        bus_stat[i].flags = (uint8_t)(((psr & FDCAN_PSR_EW) ? BUSF_EW : 0) |
                                      ((psr & FDCAN_PSR_EP) ? BUSF_EP : 0) |
                                      ((psr & FDCAN_PSR_BO) ? BUSF_BO : 0) | (bus_lec[i] << 4));
        bus_stat[i].rx_count = can_rx_count[i];
        if ((psr & FDCAN_PSR_BO) && (h[i]->Instance->CCCR & FDCAN_CCCR_INIT))
            h[i]->Instance->CCCR &= ~FDCAN_CCCR_INIT;  // バスオフ復帰シーケンス開始
    }
}

const CanBusStat *CAN_GetBusStat() { return bus_stat; }
