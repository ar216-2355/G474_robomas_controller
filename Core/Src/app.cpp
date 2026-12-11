// Application: safety state machine, USB protocol v3 (frames, commands, telemetry), CAN service.
// Joint control runs in the 1 kHz TIM6 interrupt (joint.cpp). Protocol: docs/protocol_v3.md
#include "app.hpp"
#include "can_handler.hpp"
#include "joint.hpp"
#include "main.h"
#include "my_LED.hpp"
#include "rbm_protocol.h"
#include "tim.h"
#include "usbd_cdc_if.h"
#include <cstring>

SystemState CurrentSystemState = STATE_READY;

static bool     is_system_running = false;
static bool     host_emergency = false;       // RBM_EMERGENCY stop
static uint8_t  host_type = 0;                // RBM_HOST_* (0 = none / not announced)
static uint32_t last_host_ms = 0;             // last valid frame

// debug (SWD)
volatile uint32_t dbg_rx_frames, dbg_rx_crc, dbg_rx_len, dbg_nacks, dbg_tx_drop;

// ============================================================
// USB transmit: frames are collected in one buffer and sent as one CDC transfer; two buffers alternate
// so the one being sent is never touched.
// ============================================================
static uint8_t  usb_buf[2][4096];
static uint16_t usb_len[2];
static uint8_t  usb_fill = 0;

static uint16_t tx_room() { return (uint16_t)(sizeof(usb_buf[0]) - usb_len[usb_fill]); }

static bool frame_put(uint8_t type, const void *payload, uint16_t n) {
  if ((uint32_t)n + RBM_OVERHEAD > tx_room()) { dbg_tx_drop++; return false; }
  uint8_t *f = &usb_buf[usb_fill][usb_len[usb_fill]];
  f[0] = RBM_SOF0; f[1] = RBM_SOF1; f[2] = type;
  f[3] = (uint8_t)(n & 0xFF); f[4] = (uint8_t)(n >> 8);
  if (n) memcpy(f + 5, payload, n);
  uint16_t crc = rbm_crc16(0xFFFF, f + 2, 3u + n);
  f[5 + n] = (uint8_t)(crc & 0xFF); f[6 + n] = (uint8_t)(crc >> 8);
  usb_len[usb_fill] = (uint16_t)(usb_len[usb_fill] + n + RBM_OVERHEAD);
  return true;
}

static void usb_flush() {
  if (usb_len[usb_fill] && CDC_Transmit_FS(usb_buf[usb_fill], usb_len[usb_fill]) == USBD_OK) {
    usb_fill ^= 1;
    usb_len[usb_fill] = 0;
  }
}

static void nack(uint8_t type, int reason, uint16_t detail) {
  if (!reason) return;
  rbm_nack_t n = { type, (uint8_t)reason, detail };
  dbg_nacks++;
  frame_put(RBM_NACK, &n, sizeof(n));
}

// ============================================================
// commands
// ============================================================
static void dispatch(uint8_t type, const uint8_t *p, uint16_t len) {
  last_host_ms = HAL_GetTick();
  switch (type) {
  case RBM_HELLO: {
    rbm_hello_t h;
    if (len < sizeof(h)) { nack(type, RBM_NACK_BAD_LENGTH, len); break; }
    memcpy(&h, p, sizeof(h));
    host_type = (h.host == RBM_HOST_PANEL || h.host == RBM_HOST_PC) ? h.host : 0;
    break;
  }
  case RBM_JOINT_CONFIG: {
    rbm_joint_config_t c;
    if (len != sizeof(c)) { nack(type, RBM_NACK_BAD_LENGTH, len); break; }
    memcpy(&c, p, sizeof(c));
    nack(type, Joint_Configure(c), c.joint);
    break;
  }
  case RBM_JOINT_GAINS: {
    rbm_joint_gains_t g;
    if (len != sizeof(g)) { nack(type, RBM_NACK_BAD_LENGTH, len); break; }
    memcpy(&g, p, sizeof(g));
    nack(type, Joint_SetGains(g), g.joint);
    break;
  }
  case RBM_JOINT_STREAM: {
    rbm_stream_hdr_t h;
    if (len < sizeof(h)) { nack(type, RBM_NACK_BAD_LENGTH, len); break; }
    memcpy(&h, p, sizeof(h));
    if (len != sizeof(h) + h.n * sizeof(rbm_stream_item_t)) { nack(type, RBM_NACK_BAD_LENGTH, len); break; }
    for (int i = 0; i < h.n; i++) {
      rbm_stream_item_t it;
      memcpy(&it, p + sizeof(h) + i * sizeof(it), sizeof(it));
      nack(type, Joint_Stream(it.joint, it.mode, it.value, it.vlim * 0.001f), it.joint);
    }
    break;
  }
  case RBM_TRAJ_POINTS: {
    uint16_t detail = 0;
    int r = Traj_Points(p, len, &detail);
    nack(type, r, detail);
    break;
  }
  case RBM_TRAJ_CANCEL: {
    rbm_traj_cancel_t c;
    if (len != sizeof(c)) { nack(type, RBM_NACK_BAD_LENGTH, len); break; }
    memcpy(&c, p, sizeof(c));
    Traj_Cancel(c.traj_id);
    break;
  }
  case RBM_SET_MODE: {
    rbm_mode_hdr_t h;
    if (len < sizeof(h)) { nack(type, RBM_NACK_BAD_LENGTH, len); break; }
    memcpy(&h, p, sizeof(h));
    if (len != sizeof(h) + h.n * sizeof(rbm_mode_item_t)) { nack(type, RBM_NACK_BAD_LENGTH, len); break; }
    for (int i = 0; i < h.n; i++) {
      rbm_mode_item_t it;
      memcpy(&it, p + sizeof(h) + i * sizeof(it), sizeof(it));
      nack(type, Joint_SetMode(it.joint, it.mode), it.joint);
    }
    break;
  }
  case RBM_EMERGENCY: {
    if (len < 1) { nack(type, RBM_NACK_BAD_LENGTH, len); break; }
    host_emergency = p[0] != 0;
    break;
  }
  case RBM_CAN_SEND: {
    rbm_can_send_t c;
    if (len != sizeof(c)) { nack(type, RBM_NACK_BAD_LENGTH, len); break; }
    memcpy(&c, p, sizeof(c));
    if (CAN_IsReservedId(c.bus, c.id, c.flags)) nack(type, RBM_NACK_RESERVED_ID, (uint16_t)c.id);
    CAN_Send(c.bus, c.id, c.flags, c.data, c.dlc);    // counts the rejection / drop in the bus statistics
    break;
  }
  case RBM_LED_PLAY: {
    if (len != 16) { nack(type, RBM_NACK_BAD_LENGTH, len); break; }
    LED_Play(p, HAL_GetTick());
    break;
  }
  case RBM_CAN_CLEAR: {
    CAN_Clear(len ? p[0] : 0);
    break;
  }
  default:
    break;
  }
}

// frame parser over the USB receive ring (usbd_cdc_if.c)
static uint8_t  rx_frame[RBM_MAX_PAYLOAD + RBM_OVERHEAD];
static uint32_t rx_n = 0, rx_need = 0;

static void usb_receive() {
  while (usb_rx_tail != usb_rx_head) {
    uint8_t b = usb_rx_ring[usb_rx_tail % USB_RX_RING_SIZE];
    usb_rx_tail++;
    if (rx_n == 0) { if (b == RBM_SOF0) rx_frame[rx_n++] = b; continue; }
    if (rx_n == 1) {
      if (b == RBM_SOF1) rx_frame[rx_n++] = b;
      else rx_n = (b == RBM_SOF0) ? 1 : 0;
      continue;
    }
    rx_frame[rx_n++] = b;
    if (rx_n == RBM_HEADER_SIZE) {
      uint16_t len = (uint16_t)(rx_frame[3] | (rx_frame[4] << 8));
      if (len > RBM_MAX_PAYLOAD) { dbg_rx_len++; rx_n = 0; continue; }
      rx_need = len + RBM_OVERHEAD;
    }
    if (rx_n >= RBM_HEADER_SIZE && rx_n == rx_need) {
      uint16_t len = (uint16_t)(rx_need - RBM_OVERHEAD);
      uint16_t crc = (uint16_t)(rx_frame[5 + len] | (rx_frame[6 + len] << 8));
      if (rbm_crc16(0xFFFF, rx_frame + 2, 3u + len) == crc) {
        dbg_rx_frames++;
        dispatch(rx_frame[2], rx_frame + 5, len);
      } else {
        dbg_rx_crc++;
      }
      rx_n = 0;
    }
  }
}

// ============================================================
// telemetry
// ============================================================
static void put_state(uint8_t flags) {
  static uint8_t buf[sizeof(rbm_state_hdr_t) + RBM_JOINTS * sizeof(rbm_joint_state_t)];
  rbm_state_hdr_t h;
  memset(&h, 0, sizeof(h));
  h.tick_ms = HAL_GetTick();
  h.sys_state = (uint8_t)CurrentSystemState;
  h.flags = flags;
  h.online_mask = Joint_OnlineMask();
  h.m2006_mask = Joint_M2006Mask();
  h.configured_mask = Joint_ConfiguredMask();
  h.version = RBM_VERSION;
  rbm_joint_state_t js[RBM_JOINTS];
  h.n = (uint8_t)Joint_FillState(js);
  memcpy(buf, &h, sizeof(h));
  memcpy(buf + sizeof(h), js, h.n * sizeof(rbm_joint_state_t));
  frame_put(RBM_STATE, buf, (uint16_t)(sizeof(h) + h.n * sizeof(rbm_joint_state_t)));
}

static void put_traj_status() {
  rbm_traj_status_t st[RBM_TRAJ_SLOTS];
  Traj_FillStatus(st);
  frame_put(RBM_TRAJ_STATUS, st, sizeof(st));
}

static void put_bus_status() {
  rbm_bus_status_t b;
  memcpy(b.bus, CAN_GetBusStat(), sizeof(b.bus));
  b.can_n_ids = can_n_ids;
  frame_put(RBM_BUS_STATUS, &b, sizeof(b));
}

// changed ID table entries, at most 50 Hz per entry
static void put_can_entries(uint32_t now) {
  static uint8_t rr = 0;
  int n = can_n_ids;
  for (int k = 0; k < n; k++) {
    int i = (rr + k) % n;
    CanSlot &s = can_tab[i];
    if (!s.dirty || now - s.sent_ms < 20) continue;
    if (tx_room() < sizeof(rbm_can_entry_t) + RBM_OVERHEAD) { rr = (uint8_t)i; return; }
    rbm_can_entry_t e;
    __disable_irq();
    e.slot = (uint8_t)i; e.bus = s.bus; e.flags = s.flags; e.dlc = s.dlc; e.id = s.id;
    memcpy(e.data, s.data, 8);
    e.count = s.count; e.ts_ms = s.ts_ms;
    s.dirty = 0;
    __enable_irq();
    frame_put(RBM_CAN_ENTRY, &e, sizeof(e));
    s.sent_ms = now;
  }
  if (n) rr = (uint8_t)((rr + 1) % n);
}

// received frames go to every host (PC: ~/can_rx, panel: devices such as the iwashi motor boards)
static void put_can_frames(uint8_t host) {
  CanFrame f;
  if (host != RBM_HOST_PC && host != RBM_HOST_PANEL) { while (can_rx_buffer.pop(f)) { } return; }
  while (tx_room() >= sizeof(rbm_can_frame_t) + RBM_OVERHEAD && can_rx_buffer.pop(f)) {
    rbm_can_frame_t c;
    c.bus = f.bus; c.flags = f.flags; c.dlc = f.dlc; c.reserved = 0; c.id = f.id;
    memcpy(c.data, f.data, 8);
    c.ts_ms = f.ts_ms;
    frame_put(RBM_CAN_FRAME, &c, sizeof(c));
  }
}

// ============================================================
// 1 kHz control interrupt
// ============================================================
extern "C" void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
  if (htim->Instance == TIM6) Joint_ControlTick();
}

// ============================================================
void App_Init() {
  CAN_Init();
  Joint_Init();
  LED_Init();
  Green_LED(0);
  // TIM6: 170 MHz / 170 = 1 MHz, / 1000 = 1 kHz
  __HAL_TIM_SET_AUTORELOAD(&htim6, 999);
  HAL_TIM_Base_Start_IT(&htim6);
}

void App_Loop() {
  static uint32_t last_state_ms = 0, last_bus_ms = 0, last_poll_ms = 0, last_led_ms = 0;
  static bool prev_sw_start = false, first_loop = true;
  uint32_t now = HAL_GetTick();

  // ------------------------------------------------------------
  // 1. inputs and safety (dead-man start switch)
  // ------------------------------------------------------------
  bool sw_start = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10) == GPIO_PIN_RESET);  // low = ON
  if (first_loop) { prev_sw_start = sw_start; first_loop = false; }      // ON at power-up: ignore until OFF
  bool ems = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_7) == GPIO_PIN_SET);       // high = emergency
  bool host_lost = last_host_ms == 0 || now - last_host_ms > RBM_HOST_TIMEOUT_MS;
  bool safety_ok = !ems && !host_emergency && !host_lost;

  if (safety_ok && sw_start) {
    if (!is_system_running && !prev_sw_start) is_system_running = true;   // rising edge: READY -> DRIVE
  } else {
    is_system_running = false;
  }
  prev_sw_start = sw_start;
  Joint_SetDrive(is_system_running);
  if (ems) Joint_ForgetPositions();        // E-stop button: the position after its release is 0 again
  if (host_lost) host_type = 0;

  // other devices on CAN1-3 stop together with the motors: physical E-stop, STOP from the host, host lost;
  // and they learn READY / DRIVE (iwashi boards drive only in DRIVE, like the motors)
  CAN_SetEStop(!safety_ok, is_system_running, now);

  if (!safety_ok) CurrentSystemState = STATE_EMERGENCY;
  else if (is_system_running) CurrentSystemState = STATE_DRIVE;
  else CurrentSystemState = STATE_READY;

  // ------------------------------------------------------------
  // 2. USB receive / CAN
  // ------------------------------------------------------------
  usb_receive();
  CAN_ServiceTx();
  if (now - last_poll_ms >= 10) { CAN_PollBus(now); last_poll_ms = now; }

  // ------------------------------------------------------------
  // 3. telemetry
  // ------------------------------------------------------------
  if (now - last_state_ms >= 10) {
    uint8_t flags = (uint8_t)((is_system_running ? RBM_SF_RUNNING : 0) | (sw_start ? RBM_SF_START_SW : 0) |
                              (ems ? RBM_SF_EMS : 0) | (host_emergency ? RBM_SF_HOST_EMERGENCY : 0) |
                              ((sw_start && !is_system_running) ? RBM_SF_NEED_SW_CYCLE : 0));
    put_state(flags);
    put_traj_status();
    last_state_ms = now;
  }
  if (host_type == RBM_HOST_PANEL) {
    if (now - last_bus_ms >= 50) { put_bus_status(); last_bus_ms = now; }
    put_can_entries(now);
  }
  put_can_frames(host_type);
  usb_flush();

  if (now - last_led_ms >= 10) { Update_Mode_LEDs(); last_led_ms = now; }
}
