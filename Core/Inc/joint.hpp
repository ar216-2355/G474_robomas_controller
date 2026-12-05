#pragma once
/*
 * Joint control (protocol v3): 16 independent joints (CAN1 ESC 1-8 -> joint 0-7, CAN2 ESC 1-8 -> joint 8-15).
 *
 *   position (trajectory, cubic Hermite) --> P + velocity feed-forward --+
 *   velocity (stream, slew limited) ----------------------------------- +--> speed PI --+
 *   current  (stream) ----------------------------------------------------------------- +--> limits --> ESC
 *
 * Joint_ControlTick() runs at 1 kHz from TIM6 and sends the ESC commands. All interrupts that touch
 * the joints (TIM6, FDCAN, USB) share the same priority, so they never interrupt each other; the
 * command functions below are called from the main loop and mask interrupts while they change state.
 * They return 0 or an RBM_NACK_* reason.
 */
#include <stdint.h>
#include "rbm_protocol.h"

void Joint_Init();
void Joint_Feedback(int j, const uint8_t *can_data);    // FDCAN RX interrupt
void Joint_ControlTick();                                // TIM6, 1 kHz

void Joint_SetDrive(bool drive);                         // false: every joint OFF, trajectories aborted
void Joint_ForgetPositions();                            // E-stop: positions restart at 0 from the next reading

int  Joint_Configure(const rbm_joint_config_t &c);
int  Joint_SetGains(const rbm_joint_gains_t &g);
int  Joint_Stream(uint8_t j, uint8_t mode, float value, float vlim = 0); // vlim: POSITION speed limit [rad/s]
int  Joint_SetMode(uint8_t j, uint8_t mode);             // RBM_MODE_OFF / RBM_MODE_HOLD
int  Traj_Points(const uint8_t *payload, uint16_t len, uint16_t *detail);
int  Traj_Cancel(uint16_t traj_id);

// telemetry
uint16_t Joint_OnlineMask();
uint16_t Joint_M2006Mask();
uint16_t Joint_ConfiguredMask();
int      Joint_FillState(rbm_joint_state_t *out);        // online or configured joints, returns count
void     Traj_FillStatus(rbm_traj_status_t *out);        // RBM_TRAJ_SLOTS entries
int      Joint_LedMode(int j);                           // -1 offline, else RBM_MODE_*
uint32_t Joint_TickCount();                              // control ticks since boot (debug)
