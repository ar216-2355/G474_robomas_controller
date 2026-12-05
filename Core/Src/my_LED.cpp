#include "my_LED.hpp"
#include "app.hpp"
#include "joint.hpp"
#include "rbm_protocol.h"
#include <cstring>


extern SystemState CurrentSystemState;

// ============================================================
// 16 LEDs on two 74HC595 (SER PC13, RCLK PC14, SRCLK PC15) with 32 brightness levels.
// Binary code modulation: 5 bit planes shown for 1, 2, 4, 8, 16 x LED_UNIT_US (~1 kHz refresh).
// TIM7 interrupt (highest priority): latch the plane shifted in before, then shift in the next one. PC13-15 are limited to ~2 MHz, so every edge is held for ~250 ns.
// ============================================================
#define LED_PLANES   5
#define LED_UNIT_US  32

static uint8_t           led_level[16];                 // 0..255 (requested)
static uint16_t          led_planes[LED_PLANES];        // shown now: bit i = LED i+1 on in this plane
static volatile uint16_t led_next[LED_PLANES];          // written by LED_SetLevels
static volatile bool     led_pending = false;           // led_next is newer: take it at the start of a cycle
static uint8_t           led_cur = 0;                   // plane latched next
static uint16_t          led_shifted = 0xFFFF;          // pattern currently in the shift register
static uint16_t          keep_pattern = 0;

static inline void edge_wait() { for (int k = 0; k < 40; k++) __NOP(); }

static void shift16(uint16_t p) {
    for (int i = 0; i < 16; i++) {
        GPIOC->BSRR = (p & (0x8000u >> i)) ? GPIO_PIN_13 : (uint32_t)GPIO_PIN_13 << 16;
        edge_wait();
        GPIOC->BSRR = GPIO_PIN_15;
        edge_wait();
        GPIOC->BSRR = (uint32_t)GPIO_PIN_15 << 16;
        edge_wait();
    }
    led_shifted = p;
}

static inline void latch() {
    GPIOC->BSRR = GPIO_PIN_14;
    edge_wait();
    GPIOC->BSRR = (uint32_t)GPIO_PIN_14 << 16;
}

// The period that starts with this interrupt was preloaded by the previous one (ARPE): even when the interrupt
// comes late, the timer never runs past a shorter new ARR (that showed one plane for a full 65 ms wrap =
// a bright flash). TIM7 has the highest priority, so the latch time is exact (the ISR takes a few us).
volatile uint32_t dbg_led_late_max;                    // longest delay update event -> latch [us] (debug)

extern "C" void TIM7_DAC_IRQHandler(void) {
    uint32_t late = TIM7->CNT;
    if (late > dbg_led_late_max) dbg_led_late_max = late;
    TIM7->SR = 0;
    latch();                                           // plane led_cur goes on now, for (UNIT << led_cur)
    led_cur = (uint8_t)((led_cur + 1) % LED_PLANES);
    TIM7->ARR = (uint32_t)(LED_UNIT_US << led_cur) - 1u;   // preload: length of the next plane
    // New levels only at the start of a cycle: switching in the middle mixes the planes of two levels
    // (e.g. 15 -> 16 shown as 31 for one cycle) = a visible flash.
    if (led_cur == 0 && led_pending) {
        for (int b = 0; b < LED_PLANES; b++) led_planes[b] = led_next[b];
        led_pending = false;
    }
    uint16_t next = led_planes[led_cur];
    if (next != led_shifted) shift16(next);            // static patterns: nothing to shift
}

void LED_Init() {
    __HAL_RCC_TIM7_CLK_ENABLE();
    TIM7->CR1 = TIM_CR1_ARPE;
    TIM7->PSC = 169;                                   // 170 MHz -> 1 MHz
    TIM7->ARR = LED_UNIT_US - 1;                       // plane 0 first
    TIM7->EGR = TIM_EGR_UG;
    TIM7->SR = 0;
    TIM7->DIER = TIM_DIER_UIE;
    // TIM7 above everything else (it only touches GPIOC and its own data, ~15 us at most);
    // the others stay equal to each other (they rely on not nesting)
    static const IRQn_Type others[] = { TIM6_DAC_IRQn, FDCAN1_IT0_IRQn, FDCAN2_IT0_IRQn, FDCAN3_IT0_IRQn,
                                        USB_LP_IRQn, EXTI0_IRQn, EXTI3_IRQn, EXTI9_5_IRQn, EXTI15_10_IRQn };
    for (IRQn_Type q : others) HAL_NVIC_SetPriority(q, 1, 0);
    HAL_NVIC_SetPriority(TIM7_DAC_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM7_DAC_IRQn);
    led_cur = 0;
    shift16(0);
    latch();
    TIM7->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
}

// brightness 0..255 per LED (index 0 = LED 1). Perceptual: level^2.2 -> 0..31
void LED_SetLevels(const uint8_t *lv) {
    static uint8_t lut[256];
    static bool lut_ok = false;
    if (!lut_ok) {
        for (int i = 0; i < 256; i++) {
            float x = i / 255.0f;
            float y = x * x * (0.6f + 0.4f * x);        // ~ gamma 2.2
            int v = (int)(y * 31.0f + 0.5f);           // very dark values round to off (the panel shows the same)
            lut[i] = (uint8_t)v;
        }
        lut_ok = true;
    }
    uint16_t pl[LED_PLANES] = {0};
    for (int i = 0; i < 16; i++) {
        led_level[i] = lv[i];
        uint8_t v = lut[lv[i]];
        for (int b = 0; b < LED_PLANES; b++)
            if (v & (1u << b)) pl[b] |= (uint16_t)(1u << i);
    }
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    for (int b = 0; b < LED_PLANES; b++) led_next[b] = pl[b];
    led_pending = true;
    __set_PRIMASK(pm);
}

void updateLEDs(uint16_t pattern) {
    uint8_t lv[16];
    for (int i = 0; i < 16; i++) lv[i] = (pattern & (1u << i)) ? 255 : 0;
    LED_SetLevels(lv);
    keep_pattern = pattern;
}

void updateLED(uint8_t num, int8_t state) {
    // numが1〜16の範囲外なら何もしない（安全策）
    if (num >= 17) return;
    if (num == 0) return;

    if (state == 1) {
        keep_pattern |= (1 << (num-1));
    } else if (state == 0) {
        keep_pattern &= ~(1 << (num-1));
    } else if (state == -1) {
        keep_pattern ^= (1 << (num-1));
    }
    updateLEDs(keep_pattern);
}

// ---- play mode: the panel sends the 16 levels (RBM_LED_PLAY); the status display resumes 300 ms after the last one
static uint8_t  play_level[16];
static uint32_t play_ms = 0;

void LED_Play(const uint8_t *lv, uint32_t now) {
    memcpy(play_level, lv, 16);
    play_ms = now ? now : 1;
}

void Green_LED(uint8_t a){
	if(a){
		HAL_GPIO_WritePin(Green_LED_GPIO_Port, Green_LED_Pin, GPIO_PIN_SET);
	}else{
		HAL_GPIO_WritePin(Green_LED_GPIO_Port, Green_LED_Pin, GPIO_PIN_RESET);
	}
}

void CAN1_LED(void){
	HAL_GPIO_TogglePin(CAN1_LED_GPIO_Port, CAN1_LED_Pin);
}

void CAN2_LED(void){
	HAL_GPIO_TogglePin(CAN2_LED_GPIO_Port, CAN2_LED_Pin);
}

void CAN3_LED(void){
	HAL_GPIO_TogglePin(CAN3_LED_GPIO_Port, CAN3_LED_Pin);
}

// ============================================================
// LED制御関数 (10msごとに呼び出し)
// ============================================================
void Update_Mode_LEDs() {
    uint16_t led_pattern = 0;
    uint32_t now = HAL_GetTick();
    bool play = play_ms && now - play_ms < 300;
    if (play) LED_SetLevels(play_level);
    else {

    // 1. 各モーターのステータスLED (シフトレジスタ)
    for (int i = 0; i < 16; i++) {
        int md = Joint_LedMode(i);
        switch (md) {
            case -1: // フィードバックなし: 消灯
                break;
            case RBM_MODE_VELOCITY: // 速度制御: 常時点灯
                led_pattern |= (1 << i);
                break;
            case RBM_MODE_POSITION: // 位置制御 (軌道): 1秒周期点滅
            case RBM_MODE_HOLD:     // 保持: 同じ
                if ((now % 1000) < 500) led_pattern |= (1 << i);
                break;
            case RBM_MODE_CURRENT: // 電流制御: 高速点滅
                if ((now % 200) < 100) led_pattern |= (1 << i);
                break;
            default: // OFF: 心拍点滅 (生存確認)
                if ((now % 2000) < 100) led_pattern |= (1 << i);
                break;
        }
    }
    updateLEDs(led_pattern);
    }

    // 2. システム状態用 緑LED (Green_LED)
    switch (CurrentSystemState) {
        case STATE_EMERGENCY:
            // 非常停止: 完全消灯
            Green_LED(0);
            break;

        case STATE_DRIVE:
            // 駆動中: 常時点灯
            Green_LED(1);
            break;

        case STATE_READY:
        default:
            // 準備中: ゆったりとした心拍点滅 (2秒に1回ピカッ)
            if ((now % 2000) < 100) {
                Green_LED(1);
            } else {
                Green_LED(0);
            }
            break;
    }
}
