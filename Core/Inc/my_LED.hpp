#pragma once

#include "main.h" // HALの定義を読み込む

extern "C" {

void updateLEDs(uint16_t pattern) ;

void updateLED(uint8_t num, int8_t state); // num : LEDの番号、　state : 1 -> ON , 0 -> OFF , -1 -> Toggle

void Green_LED(uint8_t a);

void CAN1_LED(void);
void CAN2_LED(void);
void CAN3_LED(void);

void Update_Mode_LEDs();

void LED_Init();                                   // TIM7 brightness driver (call once)
void LED_SetLevels(const uint8_t *level16);        // 0..255 per LED
void LED_Play(const uint8_t *level16, uint32_t now);   // RBM_LED_PLAY from the panel

}
