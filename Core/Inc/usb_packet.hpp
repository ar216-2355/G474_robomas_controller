#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// 念のため pragma も残す
#pragma pack(push, 1)

// ============================================================================
// 1. コマンドID定義
// ============================================================================
enum CommandID {
    CMD_EMERGENCY_STOP  = 0x00,
    CMD_DRIVE_ALL       = 0x01,
    CMD_SET_PID         = 0x02,
    CMD_SEND_CAN        = 0x03,
    CMD_RESET_EMERGENCY = 0x04,
    CMD_SAVE_SETTINGS   = 0x05,

    // ---- 拡張 (STM32H7S78-DK などの操作パネル用) ----
    // ROS2 (PC) はこれらを送らないので、PC 接続時の送受信内容は従来と同じ。
    CMD_HOST_HELLO      = 0x10, // payload: HostHello。受信すると拡張テレメトリを送り始める
    CMD_CAN3_CLEAR      = 0x11  // CAN3 ID テーブルとカウンタをクリア
};

// ============================================================================
// 2. ペイロード構造体
// ============================================================================

typedef struct __attribute__((packed)) {
    uint8_t mode;
    float   target;
} MotorUnit; // 5 bytes

typedef struct __attribute__((packed)) {
    uint8_t motor_id;
    float   speed_kp;
    float   speed_ki;
    float   speed_kd;
    float   speed_i_limit;
    float   speed_output_limit;
    float   position_kp;
    float   position_ki;
    float   position_kd;
    float   position_i_limit;
    float   position_output_limit;
} PIDConfig; // 41 bytes

typedef struct __attribute__((packed)) {
    uint32_t can_id;
    uint8_t  dlc;
    uint8_t  data[8];
} CantTxRequest; // 13 bytes

typedef struct __attribute__((packed)) {
    uint8_t host_type;  // 1 = STM32H7S78-DK panel
    uint8_t flags;      // reserved (0)
} HostHello;

// ============================================================================
// 3. USB受信パケット (PC -> マイコン)
// ============================================================================
typedef struct __attribute__((packed)) {
    uint16_t header;     // 0xA5A5
    uint8_t  command_id;
    union {
        uint8_t       dummy[80];
        MotorUnit     drive[16];
        PIDConfig     pid;
        CantTxRequest can_tx;
        HostHello     hello;
    } payload;
    uint16_t checksum;
} USBCtrlPacket; // Total: 85 bytes

// ============================================================================
// 4. フィードバックデータ構造 (マイコン -> PC)
// ============================================================================

// ★ここが一番怪しいので念入りに packed
typedef struct __attribute__((packed)) {
    float   angle;
    float   velocity;
    int16_t torque;
    uint8_t temp;
} MotorFeedbackUnit; // 11 bytes

typedef struct __attribute__((packed)) {
    uint16_t header;              // 0x5A5A
    uint8_t  system_state;
    uint16_t pid_configured_mask;
    uint8_t  reserved;
    MotorFeedbackUnit motors[16]; // 11 * 16 = 176 bytes
    uint16_t checksum;
} USBFeedbackPacket; // Total: 184 bytes

typedef struct __attribute__((packed)) {
    uint16_t header; // 0xCACA
    uint32_t can_id;
    uint8_t  dlc;
    uint8_t  data[8];
    uint16_t checksum;
} USBCanForwardPacket;

// ============================================================================
// 5. 拡張テレメトリ (マイコン -> 操作パネル)。CMD_HOST_HELLO を受けた後だけ送信する
//    (PC タイムアウト 500 ms で停止)。checksum は他のパケットと同じく先頭からの uint16 和。
// ============================================================================
#define EXT_STATUS_HEADER  0x5A5B
#define CAN3_ENTRY_HEADER  0x5A5C

// ExtStatusPacket.flags
#define EXTF_RUNNING        0x01  // DRIVE 中
#define EXTF_START_SW       0x02  // スタートスイッチ ON
#define EXTF_EMS            0x04  // EMS 入力 (PA7 High = 非常停止)
#define EXTF_PC_EMERGENCY   0x08  // CMD_EMERGENCY_STOP による停止要求中
#define EXTF_NEED_SW_CYCLE  0x10  // スタートスイッチが ON のまま: 一度 OFF にすると DRIVE できる

// CanBusStat.flags
#define BUSF_EW   0x01            // error warning
#define BUSF_EP   0x02            // error passive
#define BUSF_BO   0x04            // bus off
#define BUSF_LEC(f) (((f) >> 4) & 7)  // 直近 1 s のエラー種別 0 なし 1 stuff 2 form 3 ack 4 bit1 5 bit0 6 crc

typedef struct __attribute__((packed)) {
    uint8_t  tec, rec, flags;
    uint32_t rx_count;           // 受信フレーム数
} CanBusStat; // 7 bytes

typedef struct __attribute__((packed)) {
    uint16_t   header;           // 0x5A5B
    uint8_t    version;          // 1
    uint8_t    system_state;     // SystemState
    uint8_t    flags;            // EXTF_*
    uint16_t   online_mask;      // bit i: モーター i+1 のフィードバックを 100 ms 以内に受信
    uint16_t   m2006_mask;       // bit i: 温度が返ってこない = M2006 (C610) と判定
    uint16_t   pid_configured_mask;
    uint8_t    mode[16];         // 0 電流 1 速度 2 位置 3 無効
    float      setpoint[16];     // 補間後の現在の目標値 (電流 raw / rpm / deg)
    int16_t    output[16];       // ESC へ送っている電流指令 (raw)
    CanBusStat bus[3];           // CAN1, CAN2, CAN3
    uint32_t   can3_lost;        // CAN3 の取りこぼし (FIFO 溢れ / テーブル満杯)
    uint8_t    can3_n_ids;
    uint16_t   checksum;
} ExtStatusPacket;

#define CAN3_ID_EXT  0x80000000u  // Can3Entry.id のフラグ
#define CAN3_ID_RTR  0x40000000u
#define CAN3_MAX_IDS 32

typedef struct __attribute__((packed)) {
    uint16_t header;             // 0x5A5C
    uint8_t  slot;               // 0 .. CAN3_MAX_IDS-1 (CMD_CAN3_CLEAR まで不変)
    uint32_t id;                 // CAN ID | CAN3_ID_EXT | CAN3_ID_RTR
    uint8_t  dlc;
    uint8_t  data[8];
    uint32_t count;              // この ID の受信数
    uint32_t ts_ms;              // 最後に受信した時刻 (マイコンの tick)
    uint16_t checksum;
} Can3EntryPacket;

#pragma pack(pop)

#ifdef __cplusplus
}
#endif
