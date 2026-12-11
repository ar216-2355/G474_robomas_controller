#include "can_handler.hpp"
#include "joint.hpp"
#include "my_LED.hpp"
#include <cstring>

// CAN1 / CAN2: RoboMaster ESCs + any other device, CAN3: any device.
//  - RX: RoboMaster feedback (CAN1/2 0x201-0x208) -> motors[]. Everything else -> can_rx_buffer (host).
//        Every frame (incl. RoboMaster) -> ID table for the panel.
//  - TX: ESC commands every control period (CAN1/2), host requests through a per-bus queue.

RingBuffer<CanFrame, 128> can_rx_buffer;

extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;
extern FDCAN_HandleTypeDef hfdcan3;

static FDCAN_HandleTypeDef *const can_h[CAN_BUS_COUNT] = { &hfdcan1, &hfdcan2, &hfdcan3 };

static volatile uint32_t rx_count[CAN_BUS_COUNT], tx_count[CAN_BUS_COUNT];
static volatile uint32_t rx_lost[CAN_BUS_COUNT], tx_drop[CAN_BUS_COUNT];

static uint32_t Get_FDCAN_DLC(uint8_t len) {
    static const uint32_t t[9] = { FDCAN_DLC_BYTES_0, FDCAN_DLC_BYTES_1, FDCAN_DLC_BYTES_2,
                                   FDCAN_DLC_BYTES_3, FDCAN_DLC_BYTES_4, FDCAN_DLC_BYTES_5,
                                   FDCAN_DLC_BYTES_6, FDCAN_DLC_BYTES_7, FDCAN_DLC_BYTES_8 };
    return t[len > 8 ? 8 : len];
}

// ---------------------------------------------------------
// ID table (panel). Called from the RX interrupt (all FDCAN IRQs have the same priority, so they
// never nest) and from the main loop with interrupts masked.
// ---------------------------------------------------------
CanSlot can_tab[CAN_MAX_IDS];
volatile uint8_t can_n_ids;
static uint8_t tab_hint[CAN_BUS_COUNT * 2][16];   // last slot seen per (bus, dir, id & 15)

static void table_put(uint8_t bus, uint32_t id, uint8_t flags, const uint8_t *d, uint8_t dlc, uint32_t now) {
    uint8_t *hint = &tab_hint[(bus - 1) * 2 + ((flags & RBM_CANF_TX) ? 1 : 0)][id & 15];
    int i = *hint;
    if (i >= can_n_ids || can_tab[i].id != id || can_tab[i].bus != bus || can_tab[i].flags != flags) {
        for (i = 0; i < can_n_ids; i++)
            if (can_tab[i].id == id && can_tab[i].bus == bus && can_tab[i].flags == flags) break;
        if (i == can_n_ids) {
            if (can_n_ids >= CAN_MAX_IDS) { if (!(flags & RBM_CANF_TX)) rx_lost[bus - 1]++; return; }
            memset(&can_tab[i], 0, sizeof(can_tab[i]));
            can_tab[i].id = id;
            can_tab[i].bus = bus;
            can_tab[i].flags = flags;
            can_n_ids = (uint8_t)(i + 1);
        }
        *hint = (uint8_t)i;
    }
    CanSlot &s = can_tab[i];
    s.dlc = dlc;
    memcpy(s.data, d, 8);
    s.count++;
    s.ts_ms = now;
    s.dirty = 1;
}

void CAN_Clear(uint8_t bus_mask) {
    if (bus_mask == 0) bus_mask = 0x07;
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    int n = 0;
    for (int i = 0; i < can_n_ids; i++) {
        if (bus_mask & (1u << (can_tab[i].bus - 1))) continue;
        can_tab[n] = can_tab[i];
        can_tab[n].dirty = 1;        // slot numbers may have moved: resend
        n++;
    }
    can_n_ids = (uint8_t)n;
    memset(tab_hint, 0, sizeof(tab_hint));
    for (int b = 0; b < CAN_BUS_COUNT; b++) {
        if (!(bus_mask & (1u << b))) continue;
        rx_count[b] = tx_count[b] = rx_lost[b] = tx_drop[b] = 0;
    }
    __set_PRIMASK(pm);
}

// ---------------------------------------------------------
// TX
// ---------------------------------------------------------
static void fill_header(FDCAN_TxHeaderTypeDef &h, uint32_t id, uint8_t flags, uint8_t dlc) {
    h.Identifier = id & ((flags & RBM_CANF_EXT) ? 0x1FFFFFFFu : 0x7FFu);
    h.IdType = (flags & RBM_CANF_EXT) ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;
    h.TxFrameType = (flags & RBM_CANF_RTR) ? FDCAN_REMOTE_FRAME : FDCAN_DATA_FRAME;
    h.DataLength = Get_FDCAN_DLC(dlc);
    h.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    h.BitRateSwitch = FDCAN_BRS_OFF;
    h.FDFormat = FDCAN_CLASSIC_CAN;
    h.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    h.MessageMarker = 0;
}

// ---------------------------------------------------------
// TX FIFO access. Every frame goes through fifo_add (interrupts masked: the control interrupt adds ESC
// commands too), which also notices when the FIFO element of the last E-stop frame gets reused.
// ---------------------------------------------------------
static uint32_t estop_buf[CAN_BUS_COUNT];      // TX buffer mask of the last E-stop frame (0 = none / reused)

static bool fifo_add(int b, uint32_t id, uint8_t flags, const uint8_t *data, uint8_t dlc, bool estop) {
    FDCAN_TxHeaderTypeDef h;
    fill_header(h, id, flags, dlc);
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    bool ok = HAL_FDCAN_AddMessageToTxFifoQ(can_h[b], &h, (uint8_t *)data) == HAL_OK;
    if (ok) {
        uint32_t m = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(can_h[b]);
        if (estop) estop_buf[b] = m;
        else if (m == estop_buf[b]) estop_buf[b] = 0;
        tx_count[b]++;
        table_put((uint8_t)(b + 1), h.Identifier, (uint8_t)((flags & (RBM_CANF_EXT | RBM_CANF_RTR)) | RBM_CANF_TX),
                  data, dlc, HAL_GetTick());
    }
    __set_PRIMASK(pm);
    return ok;
}

// ESC current command (fixed 8 bytes, standard ID). Called from the control interrupt.
void CAN_SendMotorFrame(uint8_t bus, uint32_t id, const uint8_t *data) {
    fifo_add(bus - 1, id, 0, data, 8, false);
}

bool CAN_IsReservedId(uint8_t bus, uint32_t id, uint8_t flags) {
    if (flags & (RBM_CANF_EXT | RBM_CANF_RTR)) return false;
    if (id == CAN_ID_ESTOP || id == CAN_ID_ESTOP_RELEASE) return true;     // all buses: nobody may fake the E-stop
    if (bus != 1 && bus != 2) return false;
    return id == 0x200 || id == 0x1FF || id == 0x2FF || id == 0x1FE || id == 0x2FE;
}

struct TxItem {
    uint32_t id;
    uint8_t  flags, dlc;
    uint8_t  data[8];
};
static RingBuffer<TxItem, 32> tx_q[CAN_BUS_COUNT];

bool CAN_Send(uint8_t bus, uint32_t id, uint8_t flags, const uint8_t *data, uint8_t dlc) {
    if (bus < 1 || bus > CAN_BUS_COUNT) return false;
    if (CAN_IsReservedId(bus, id, flags)) { tx_drop[bus - 1]++; return false; }
    TxItem t;
    t.id = id & ((flags & RBM_CANF_EXT) ? 0x1FFFFFFFu : 0x7FFu);
    t.flags = flags & (RBM_CANF_EXT | RBM_CANF_RTR);
    t.dlc = dlc > 8 ? 8 : dlc;
    memset(t.data, 0, 8);
    if (data) memcpy(t.data, data, t.dlc);
    if (!tx_q[bus - 1].push(t)) { tx_drop[bus - 1]++; return false; }
    return true;
}

// ---- E-stop broadcast: 0x000 (stopped) / 0x001 (released; data 00 READY, 01 DRIVE), DLC 1,
//      every 100 ms and at once on a change
static int8_t   estop_state = -1;          // 1 stopped, 0 READY, 2 DRIVE
static uint32_t estop_ms;
static bool     estop_due[CAN_BUS_COUNT];

void CAN_SetEStop(bool stopped, bool drive, uint32_t now) {
    bool due = false;
    int8_t st = stopped ? 1 : (drive ? 2 : 0);
    if (estop_state != st) {
        estop_state = st;
        estop_ms = now;
        due = true;
    } else if (now - estop_ms >= CAN_ESTOP_PERIOD_MS) {
        estop_ms += CAN_ESTOP_PERIOD_MS;
        if (now - estop_ms >= CAN_ESTOP_PERIOD_MS) estop_ms = now;   // fell behind: no burst
        due = true;
    }
    if (due)
        for (int b = 0; b < CAN_BUS_COUNT; b++) estop_due[b] = true;
}

static void service_estop(int b, uint32_t need) {
    if (!estop_due[b]) return;
    // The previous E-stop frame is still waiting (no ACK: nothing on the bus, or bus errors).
    // Cancel it, so that a device plugged in later never receives an old state.
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    if (estop_buf[b] && HAL_FDCAN_IsTxBufferMessagePending(can_h[b], estop_buf[b])) {
        HAL_FDCAN_AbortTxRequest(can_h[b], estop_buf[b]);
        estop_buf[b] = 0;
    }
    __set_PRIMASK(pm);
    if (HAL_FDCAN_GetTxFifoFreeLevel(can_h[b]) < need) return;          // retry in the next loop
    const uint8_t d[1] = { (uint8_t)(estop_state == 2 ? CAN_ESTOP_DRIVE : 0x00) };
    if (fifo_add(b, estop_state == 1 ? CAN_ID_ESTOP : CAN_ID_ESTOP_RELEASE, 0, d, 1, true)) estop_due[b] = false;
}

void CAN_ServiceTx() {
    for (int b = 0; b < CAN_BUS_COUNT; b++) {
        // CAN1/2: only use an empty TX FIFO so the ESC commands of the next control period always fit
        uint32_t need = (b < 2) ? 3 : 1;
        service_estop(b, need);                    // before the host frames: it must never wait behind them
        TxItem t;
        while (HAL_FDCAN_GetTxFifoFreeLevel(can_h[b]) >= need && tx_q[b].pop(t)) {
            if (!fifo_add(b, t.id, t.flags, t.data, t.dlc, false)) { tx_drop[b]++; break; }
        }
    }
}

// ---------------------------------------------------------
// init
// ---------------------------------------------------------
static void CAN_Config_Instance(FDCAN_HandleTypeDef *hfdcan) {
    FDCAN_FilterTypeDef f;
    f.IdType = FDCAN_STANDARD_ID;
    f.FilterIndex = 0;
    f.FilterType = FDCAN_FILTER_MASK;
    f.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    f.FilterID1 = 0x000;
    f.FilterID2 = 0x000; // accept all
    HAL_FDCAN_ConfigFilter(hfdcan, &f);
    // extended IDs and remote frames too, on every bus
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
// RX (shared callback of FDCAN1/2/3). The G474 RX FIFO has only 3 elements: drain it on every interrupt.
// ---------------------------------------------------------
extern "C" void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs) {
    uint8_t bus = (hfdcan->Instance == FDCAN1) ? 1 : (hfdcan->Instance == FDCAN2) ? 2 : 3;
    if (RxFifo0ITs & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) rx_lost[bus - 1]++;

    FDCAN_RxHeaderTypeDef RxHeader;
    uint8_t RxData[8];
    uint32_t now = HAL_GetTick();

    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0) {
        memset(RxData, 0, sizeof(RxData));
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, RxData) != HAL_OK) break;
        uint8_t dlc = (uint8_t)(RxHeader.DataLength > 8 ? 8 : RxHeader.DataLength); // G4: DLC stays 0..8
        uint8_t flags = (uint8_t)(((RxHeader.IdType == FDCAN_EXTENDED_ID) ? RBM_CANF_EXT : 0) |
                                  ((RxHeader.RxFrameType == FDCAN_REMOTE_FRAME) ? RBM_CANF_RTR : 0));
        uint32_t id = RxHeader.Identifier;
        rx_count[bus - 1]++;

        if (CAN_IsMotorFeedback(bus, id, flags)) {
            if (dlc == 8) Joint_Feedback((int)(id - 0x201) + (bus - 1) * 8, RxData);
        } else {
            CanFrame f;
            f.id = id; f.bus = bus; f.flags = flags; f.dlc = dlc; f.ts_ms = now;
            memcpy(f.data, RxData, 8);
            can_rx_buffer.push(f);   // full = no host is reading (USB not connected / panel): not a bus loss
        }
        table_put(bus, id, flags, RxData, dlc, now);
    }

    if (bus == 1) CAN1_LED();
    else if (bus == 2) CAN2_LED();
    else CAN3_LED();
}

// ---------------------------------------------------------
// bus state (every 10 ms). Recover from bus-off automatically
// ---------------------------------------------------------
static CanBusStat bus_stat[CAN_BUS_COUNT];
static uint8_t bus_lec[CAN_BUS_COUNT];
static uint32_t bus_lec_ms[CAN_BUS_COUNT];

void CAN_PollBus(uint32_t now) {
    for (int i = 0; i < CAN_BUS_COUNT; i++) {
        FDCAN_GlobalTypeDef *c = can_h[i]->Instance;
        uint32_t psr = c->PSR;          // reading resets LEC to 7
        uint32_t ecr = c->ECR;
        uint32_t lec = psr & FDCAN_PSR_LEC;
        if (lec != 0 && lec != 7) { bus_lec[i] = (uint8_t)lec; bus_lec_ms[i] = now; }
        if (bus_lec[i] && now - bus_lec_ms[i] > 1000) bus_lec[i] = 0;
        bus_stat[i].tec = (uint8_t)(ecr & FDCAN_ECR_TEC);
        bus_stat[i].rec = (uint8_t)((ecr & FDCAN_ECR_REC) >> FDCAN_ECR_REC_Pos);
        bus_stat[i].flags = (uint8_t)(((psr & FDCAN_PSR_EW) ? BUSF_EW : 0) |
                                      ((psr & FDCAN_PSR_EP) ? BUSF_EP : 0) |
                                      ((psr & FDCAN_PSR_BO) ? BUSF_BO : 0) | (bus_lec[i] << 4));
        bus_stat[i].rx_count = rx_count[i];
        bus_stat[i].tx_count = tx_count[i];
        bus_stat[i].rx_lost = rx_lost[i];
        bus_stat[i].tx_drop = tx_drop[i];
        if ((psr & FDCAN_PSR_BO) && (c->CCCR & FDCAN_CCCR_INIT))
            c->CCCR &= ~FDCAN_CCCR_INIT;  // start the bus-off recovery sequence
    }
}

const CanBusStat *CAN_GetBusStat() { return bus_stat; }
