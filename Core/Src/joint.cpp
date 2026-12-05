// Joint control and trajectories (protocol v3). See joint.hpp and docs/protocol_v3.md.
#include "joint.hpp"
#include "can_handler.hpp"
#include "main.h"
#include <cmath>
#include <cstring>

static const float  DT          = 0.001f;                    // control period [s]
static const double TWO_PI      = 6.283185307179586;
static const float  M3508_ROTOR_RPM_MAX = 10000.0f;          // no-load (rotor)
static const float  M2006_ROTOR_RPM_MAX = 20000.0f;

// ============================================================================
// joints
// ============================================================================
struct Joint {
    // configuration
    bool     enabled;
    uint8_t  motor_cfg;          // RBM_MOTOR_*
    uint8_t  temp_max;
    float    gear;               // rotor turns per joint turn (> 0, 1 = rotor)
    float    dir;                // +1 / -1
    double   offset;             // rad (ZERO_HERE changes it)
    double   offset_cfg;         // rad, the configured offset (restored when the positions are forgotten)
    bool     limits;
    float    pmin, pmax;
    float    vmax_cfg, amax, imax_cfg, ferr;
    uint16_t timeout_ms;
    rbm_joint_gains_t g;
    bool     gains_set;          // gains received from the host (otherwise the type defaults are used)
    int8_t   def_type;           // type of the loaded default gains (0 M3508, 1 M2006) ...
    float    def_gear;           // ... and the gear they were converted to

    // ESC feedback (FDCAN interrupt)
    uint32_t fb_tick;
    bool     first;
    uint16_t last_raw;
    int64_t  counts;             // accumulated rotor encoder counts (8192 / rotor turn)
    int16_t  rpm_raw, cur_raw;
    uint8_t  temp;
    bool     m2006_det;
    uint16_t zero_temp;

    // state
    double   pos;                // rad
    float    vel, cur;           // rad/s, A
    uint8_t  mode, fault;
    int8_t   traj;               // trajectory slot it follows (or will follow), -1 none
    double   ref_p;              // position reference [rad]
    float    ref_v;              // velocity of the position reference [rad/s]
    float    v_cmd;              // speed loop input [rad/s]
    float    v_slew;             // velocity mode: slew limited command
    float    stream_val;         // current [A] / velocity [rad/s] / position target [rad]
    float    stream_vlim;        // position target: speed limit [rad/s], 0 = vmax
    uint32_t stream_tick;
    float    pos_i, vel_i;       // integral terms (rad/s, A)
    float    vel_prev, dv_f;
    float    out_a;              // current command [A]
    int16_t  out_raw;
};

static Joint J[RBM_JOINTS];
static volatile bool drive_on = false;
static volatile uint32_t ticks = 0;

static inline bool is_m2006(const Joint &j) {
    return j.motor_cfg == RBM_MOTOR_M2006 || (j.motor_cfg == RBM_MOTOR_AUTO && j.m2006_det);
}
static inline float gear(const Joint &j) { return j.gear; }
static inline float raw_per_amp(const Joint &j) { return is_m2006(j) ? 1000.0f : 16384.0f / 20.0f; }
static inline float esc_amp_max(const Joint &j) { return is_m2006(j) ? 10.0f : 20.0f; }
static inline float vmax(const Joint &j) {
    if (j.vmax_cfg > 0.0f) return j.vmax_cfg;
    float rpm = is_m2006(j) ? M2006_ROTOR_RPM_MAX : M3508_ROTOR_RPM_MAX;
    return rpm * (float)(TWO_PI / 60.0) / gear(j);
}
static inline float imax(const Joint &j) {
    float e = esc_amp_max(j);
    return (j.imax_cfg > 0.0f && j.imax_cfg < e) ? j.imax_cfg : e;
}
static inline bool online(const Joint &j, uint32_t now) { return j.fb_tick != 0 && now - j.fb_tick < 100; }
static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

// built-in gains for the rotor (gear 1, SI), converted to the configured gear: joint velocities are the rotor's
// / gear, so the speed loop gains are x gear and the position integral limit / gear (pos_kp / ki / kd are
// unit free). Used until the host sends its own gains.
static void default_gains(Joint &j, int idx) {
    j.def_type = is_m2006(j) ? 1 : 0;
    j.def_gear = gear(j);
    rbm_joint_gains_t &g = j.g;
    memset(&g, 0, sizeof(g));
    g.joint = (uint8_t)idx;
    g.vel_ff = 1.0f;
    if (is_m2006(j)) {
        g.pos_kp = 46.68f;   g.pos_ki = 9.54f;      g.pos_kd = 0.141f;    g.pos_i_max = 16.668f;
        g.vel_kp = 0.08031f; g.vel_ki = 0.012028f;  g.vel_kd = 4.25e-5f;  g.vel_i_max = 1.26f;
    } else {
        g.pos_kp = 22.38f;   g.pos_ki = 4.764f;     g.pos_kd = 0.00612f;  g.pos_i_max = 8.2958f;
        g.vel_kp = 0.090714f; g.vel_ki = 0.0078633f; g.vel_kd = 1.5883e-4f; g.vel_i_max = 1.645f;
    }
    float k = gear(j);
    g.pos_i_max /= k;
    g.vel_kp *= k; g.vel_ki *= k; g.vel_kd *= k;
}

// default acceleration for the rotor [rad/s^2], / gear for the joint
static inline float default_acc(const Joint &j) { return (is_m2006(j) ? 10800.0f : 5761.0f) / gear(j); }

void Joint_Init() {
    memset(J, 0, sizeof(J));
    for (int i = 0; i < RBM_JOINTS; i++) {
        J[i].dir = 1.0f;
        J[i].gear = 1.0f;
        J[i].first = true;
        J[i].traj = -1;
        J[i].mode = RBM_MODE_OFF;
        J[i].timeout_ms = 100;
        default_gains(J[i], i);
    }
}

// ---------------------------------------------------------------------------
// ESC feedback: angle (0..8191), speed (rotor rpm), torque current (raw), temperature
// ---------------------------------------------------------------------------
void Joint_Feedback(int idx, const uint8_t *d) {
    if (idx < 0 || idx >= RBM_JOINTS) return;
    Joint &j = J[idx];
    uint16_t raw = (uint16_t)((d[0] << 8) | d[1]);
    j.rpm_raw = (int16_t)((d[2] << 8) | d[3]);
    j.cur_raw = (int16_t)((d[4] << 8) | d[5]);
    j.temp = d[6];
    if (j.temp != 0) { j.m2006_det = false; j.zero_temp = 0; }
    else if (j.zero_temp < 50 && ++j.zero_temp >= 50) j.m2006_det = true;   // C610 reports no temperature
    if (j.first) {                                       // the first reading is position 0 (until a zero / homing)
        j.counts = 0;
        j.first = false;
    } else {
        int diff = (int)raw - (int)j.last_raw;
        if (diff > 4096) diff -= 8192;
        else if (diff < -4096) diff += 8192;
        j.counts += diff;
    }
    j.last_raw = raw;
    j.fb_tick = HAL_GetTick();
    if (j.fb_tick == 0) j.fb_tick = 1;
}

// ============================================================================
// trajectories
// ============================================================================
struct Traj {
    uint16_t id;
    uint8_t  state;
    uint8_t  nj;
    uint8_t  joints[RBM_JOINTS];
    uint16_t active;              // bit k: joints[k] still follows
    bool     last_rx;
    uint32_t delay;               // ticks left before the start
    uint32_t t_us;                // time since the start
    uint32_t end_us;              // time of the last queued point
    // segment start
    uint32_t prev_t;
    double   prev_p[RBM_JOINTS];
    float    prev_v[RBM_JOINTS];
    // queue (single producer: main loop, single consumer: control tick)
    uint32_t q_t[RBM_TRAJ_QUEUE];
    double   q_p[RBM_TRAJ_QUEUE][RBM_JOINTS];
    float    q_v[RBM_TRAJ_QUEUE][RBM_JOINTS];
    volatile uint32_t head, tail;
};
static Traj T[RBM_TRAJ_SLOTS];

static inline bool traj_live(const Traj &t) { return t.state == RBM_TRAJ_WAITING || t.state == RBM_TRAJ_RUNNING; }
static inline uint32_t q_count(const Traj &t) { return t.head - t.tail; }

static void enter_mode(Joint &j, uint8_t mode);

// joint k of slot s leaves the trajectory (the slot ends when nobody follows it any more)
static void traj_release(int s, int k, uint8_t end_state) {
    Traj &t = T[s];
    if (!(t.active & (1u << k))) return;
    t.active &= (uint16_t)~(1u << k);
    Joint &j = J[t.joints[k]];
    j.traj = -1;
    if (j.mode == RBM_MODE_POSITION) enter_mode(j, RBM_MODE_HOLD);   // no reference any more: stop there
    if (!t.active && traj_live(t)) t.state = end_state;
}

static void traj_release_joint(int idx, uint8_t end_state) {
    int s = J[idx].traj;
    if (s < 0) return;
    for (int k = 0; k < T[s].nj; k++)
        if (T[s].joints[k] == idx) { traj_release(s, k, end_state); return; }
    J[idx].traj = -1;
}

// end slot s: its joints hold (or switch off) and the state is reported to the host
static void traj_end(int s, uint8_t state, uint8_t joint_mode) {
    Traj &t = T[s];
    for (int k = 0; k < t.nj; k++) {
        if (!(t.active & (1u << k))) continue;
        Joint &j = J[t.joints[k]];
        j.traj = -1;
        if (j.mode == RBM_MODE_POSITION || joint_mode == RBM_MODE_OFF) enter_mode(j, joint_mode);
    }
    t.active = 0;
    t.state = state;
}

static void traj_start(int s) {
    Traj &t = T[s];
    t.state = RBM_TRAJ_RUNNING;
    t.t_us = 0;
    t.prev_t = 0;
    for (int k = 0; k < t.nj; k++) {
        Joint &j = J[t.joints[k]];
        if (!(t.active & (1u << k))) continue;
        bool from_ref = j.mode == RBM_MODE_POSITION || j.mode == RBM_MODE_HOLD;
        t.prev_p[k] = from_ref ? j.ref_p : j.pos;
        t.prev_v[k] = from_ref ? j.ref_v : (j.mode == RBM_MODE_VELOCITY ? j.v_slew : j.vel);
        enter_mode(j, RBM_MODE_POSITION);
        j.ref_p = t.prev_p[k];
        j.ref_v = t.prev_v[k];
    }
}

// cubic Hermite between (t0, p0, v0) and (t1, p1, v1)
static inline void hermite(double p0, float v0, double p1, float v1, float h, float s, double &p, float &v) {
    float s2 = s * s, s3 = s2 * s;
    float h00 = 2 * s3 - 3 * s2 + 1, h10 = s3 - 2 * s2 + s, h01 = -2 * s3 + 3 * s2, h11 = s3 - s2;
    p = h00 * p0 + h01 * p1 + (double)(h * (h10 * v0 + h11 * v1));
    float d00 = 6 * s2 - 6 * s, d10 = 3 * s2 - 4 * s + 1, d11 = 3 * s2 - 2 * s;
    v = (float)((double)d00 * (p0 - p1)) / h + d10 * v0 + d11 * v1;
}

static void traj_tick() {
    for (int s = 0; s < RBM_TRAJ_SLOTS; s++) {
        Traj &t = T[s];
        if (t.state == RBM_TRAJ_WAITING) {
            if (t.delay) { t.delay--; continue; }
            traj_start(s);
        }
        if (t.state != RBM_TRAJ_RUNNING) continue;
        t.t_us += 1000;
        while (q_count(t) && t.t_us >= t.q_t[t.tail % RBM_TRAJ_QUEUE]) {          // next segment
            uint32_t i = t.tail % RBM_TRAJ_QUEUE;
            t.prev_t = t.q_t[i];
            for (int k = 0; k < t.nj; k++) { t.prev_p[k] = t.q_p[i][k]; t.prev_v[k] = t.q_v[i][k]; }
            __DMB();
            t.tail++;
        }
        if (!q_count(t)) {
            // no point ahead: the last point reached (DONE) or the host was too slow (UNDERFLOW)
            for (int k = 0; k < t.nj; k++) {
                if (!(t.active & (1u << k))) continue;
                Joint &j = J[t.joints[k]];
                j.ref_p = t.prev_p[k];
                j.ref_v = t.prev_v[k];
            }
            traj_end(s, t.last_rx ? RBM_TRAJ_DONE : RBM_TRAJ_UNDERFLOW, RBM_MODE_HOLD);
            continue;
        }
        uint32_t i = t.tail % RBM_TRAJ_QUEUE;
        float h = (float)(t.q_t[i] - t.prev_t) * 1e-6f;
        float sx = h > 0 ? (float)(t.t_us - t.prev_t) * 1e-6f / h : 1.0f;
        for (int k = 0; k < t.nj; k++) {
            if (!(t.active & (1u << k))) continue;
            Joint &j = J[t.joints[k]];
            hermite(t.prev_p[k], t.prev_v[k], t.q_p[i][k], t.q_v[i][k], h > 0 ? h : 1e-3f, sx, j.ref_p, j.ref_v);
        }
    }
}

// ============================================================================
// mode changes (bumpless)
// ============================================================================
static void enter_mode(Joint &j, uint8_t mode) {
    uint8_t old = j.mode;
    if (mode == old && mode != RBM_MODE_HOLD) return;
    bool old_pos = old == RBM_MODE_POSITION || old == RBM_MODE_HOLD;
    switch (mode) {
    case RBM_MODE_OFF:
        j.pos_i = j.vel_i = 0;
        j.out_a = 0;
        break;
    case RBM_MODE_CURRENT:
        j.pos_i = 0;
        break;
    case RBM_MODE_VELOCITY:
        j.v_slew = old_pos ? j.ref_v : j.vel;            // continue from the present speed
        j.pos_i = 0;
        if (old == RBM_MODE_OFF) j.vel_i = 0;
        else if (old == RBM_MODE_CURRENT) j.vel_i = clampf(j.out_a, -j.g.vel_i_max, j.g.vel_i_max);
        break;
    case RBM_MODE_HOLD:
        if (old == RBM_MODE_HOLD) return;
        /* fallthrough */
    case RBM_MODE_POSITION:
        if (!old_pos) {
            j.ref_p = j.pos;
            j.ref_v = old == RBM_MODE_VELOCITY ? j.v_slew : j.vel;
            j.pos_i = 0;
            if (old == RBM_MODE_OFF) j.vel_i = 0;
            else if (old == RBM_MODE_CURRENT) j.vel_i = clampf(j.out_a, -j.g.vel_i_max, j.g.vel_i_max);
        }
        break;
    }
    j.mode = mode;
}

static void fault(int idx, uint8_t f) {
    Joint &j = J[idx];
    j.fault = f;
    int s = j.traj;
    if (s >= 0) {
        traj_release_joint(idx, RBM_TRAJ_ABORTED);
        if (traj_live(T[s])) traj_end(s, RBM_TRAJ_ABORTED, RBM_MODE_HOLD);   // keep the others together
        else T[s].state = RBM_TRAJ_ABORTED;
    }
    enter_mode(j, RBM_MODE_OFF);
}

// ============================================================================
// control (1 kHz)
// ============================================================================
static void control_joint(int idx, uint32_t now) {
    Joint &j = J[idx];
    float gr = gear(j);
    j.pos = (double)j.dir * (double)j.counts * (TWO_PI / 8192.0) / gr + j.offset;
    j.vel = j.dir * (float)j.rpm_raw * (float)(TWO_PI / 60.0) / gr;
    j.cur = j.dir * (float)j.cur_raw / raw_per_amp(j);

    if (!j.gains_set && (j.def_type != (is_m2006(j) ? 1 : 0) || j.def_gear != gear(j)))
        default_gains(j, idx);                           // AUTO type recognised / gear changed
    if (!j.enabled) { j.out_a = 0; j.out_raw = 0; return; }
    if (j.mode != RBM_MODE_OFF) {
        if (!online(j, now)) fault(idx, RBM_FAULT_OFFLINE);
        else if (j.temp_max && j.temp >= j.temp_max) fault(idx, RBM_FAULT_OVERTEMP);
    }
    if (!drive_on && j.mode != RBM_MODE_OFF) enter_mode(j, RBM_MODE_OFF);

    float vm = vmax(j), im = imax(j), am = j.amax > 0 ? j.amax : default_acc(j);
    float i_cmd = 0;
    bool speed_loop = false;

    switch (j.mode) {
    case RBM_MODE_CURRENT:
        if (now - j.stream_tick > j.timeout_ms) { enter_mode(j, RBM_MODE_OFF); break; }
        i_cmd = clampf(j.stream_val, -im, im);
        if (j.limits && ((j.pos >= j.pmax && i_cmd > 0) || (j.pos <= j.pmin && i_cmd < 0))) i_cmd = 0;
        break;

    case RBM_MODE_VELOCITY: {
        if (now - j.stream_tick > j.timeout_ms) {         // stream lost: stop and hold
            enter_mode(j, RBM_MODE_HOLD);
            goto position;
        }
        float tgt = clampf(j.stream_val, -vm, vm);
        float step = am * DT;
        j.v_slew += clampf(tgt - j.v_slew, -step, step);
        float v = j.v_slew;
        if (j.limits) {                                  // brake so that the soft limit is not passed
            float up = j.pos < j.pmax ? sqrtf(2.0f * am * (float)(j.pmax - j.pos)) : 0.0f;
            float dn = j.pos > j.pmin ? sqrtf(2.0f * am * (float)(j.pos - j.pmin)) : 0.0f;
            v = clampf(v, -dn, up);
        }
        j.v_cmd = v;
        speed_loop = true;
        break;
    }

    case RBM_MODE_HOLD:
    case RBM_MODE_POSITION:
    position: {
        if (j.mode == RBM_MODE_HOLD) {                   // decelerate the reference, then keep it
            float step = am * DT;
            if (j.ref_v > step) j.ref_v -= step;
            else if (j.ref_v < -step) j.ref_v += step;
            else j.ref_v = 0;
            j.ref_p += (double)(j.ref_v * DT);
        } else if (j.traj < 0) {                         // position target (stream): trapezoidal move
            double tgt = j.stream_val;
            if (j.limits) tgt = tgt > j.pmax ? j.pmax : tgt < j.pmin ? j.pmin : tgt;
            float step = am * DT;
            double e = tgt - j.ref_p;
            float ae = (float)fabs(e);
            // fastest speed from which a stop with `am` (in DT steps) still ends at tgt
            float vl = (j.stream_vlim > 0 && j.stream_vlim < vm) ? j.stream_vlim : vm;
            float vd = fminf(fminf(0.5f * (sqrtf(step * step + 8.0f * am * ae) - step), ae / DT), vl);
            if (e < 0) vd = -vd;
            float v0 = j.ref_v;
            j.ref_v += clampf(vd - j.ref_v, -step, step);
            double dp = (double)(j.ref_v * DT);
            if (fabs(e) <= fabs(dp) + 1e-9 && fabsf(v0) <= step) { j.ref_p = tgt; j.ref_v = 0; }   // arrived
            else j.ref_p += dp;
        }
        if (j.limits && !(j.mode == RBM_MODE_POSITION && j.traj < 0)) {   // (a position target is clamped
                                                                          //  above: it enters the range smoothly)
            if (j.ref_p > j.pmax) { j.ref_p = j.pmax; if (j.ref_v > 0) j.ref_v = 0; }
            if (j.ref_p < j.pmin) { j.ref_p = j.pmin; if (j.ref_v < 0) j.ref_v = 0; }
        }
        float e = (float)(j.ref_p - j.pos);
        if (j.ferr > 0 && fabsf(e) > j.ferr) { fault(idx, RBM_FAULT_FOLLOWING); break; }
        const rbm_joint_gains_t &g = j.g;
        float pi = clampf(j.pos_i + g.pos_ki * e * DT, -g.pos_i_max, g.pos_i_max);
        float v = g.vel_ff * j.ref_v + g.pos_kp * e + pi + g.pos_kd * (j.ref_v - j.vel);
        if (!(fabsf(v) > vm && v * e > 0)) j.pos_i = pi;  // no wind-up while saturated
        j.v_cmd = clampf(v, -vm, vm);
        speed_loop = true;
        break;
    }

    default:  // OFF
        break;
    }

    if (speed_loop && j.mode != RBM_MODE_OFF) {
        const rbm_joint_gains_t &g = j.g;
        float ev = j.v_cmd - j.vel;
        j.dv_f += 0.2f * ((j.vel - j.vel_prev) / DT - j.dv_f);   // filtered acceleration
        float vi = clampf(j.vel_i + g.vel_ki * ev * DT, -g.vel_i_max, g.vel_i_max);
        float out = g.vel_kp * ev + vi - g.vel_kd * j.dv_f;
        if (!(fabsf(out) > im && out * ev > 0)) j.vel_i = vi;
        i_cmd = clampf(out, -im, im);
    }
    j.vel_prev = j.vel;

    if (!std::isfinite(i_cmd)) { i_cmd = 0; j.pos_i = j.vel_i = 0; }
    if (j.mode == RBM_MODE_OFF) i_cmd = 0;
    j.out_a = i_cmd;
    float raw = i_cmd * j.dir * raw_per_amp(j);
    float lim = is_m2006(j) ? 10000.0f : 16384.0f;
    j.out_raw = (int16_t)clampf(raw, -lim, lim);
}

void Joint_ControlTick() {
    uint32_t now = HAL_GetTick();
    ticks++;
    traj_tick();
    for (int i = 0; i < RBM_JOINTS; i++) control_joint(i, now);

    // ESC current commands: 0x200 = ESC 1-4, 0x1FF = ESC 5-8 (only groups with an enabled joint)
    for (int bus = 1; bus <= 2; bus++) {
        for (int grp = 0; grp < 2; grp++) {
            int base = (bus - 1) * 8 + grp * 4;
            bool used = false;
            uint8_t d[8];
            for (int k = 0; k < 4; k++) {
                const Joint &j = J[base + k];
                used |= j.enabled;
                int16_t v = j.enabled ? j.out_raw : 0;
                d[k * 2] = (uint8_t)((v >> 8) & 0xFF);
                d[k * 2 + 1] = (uint8_t)(v & 0xFF);
            }
            if (used) CAN_SendMotorFrame((uint8_t)bus, grp ? 0x1FF : 0x200, d);
        }
    }
}

// ============================================================================
// commands (main loop)
// ============================================================================
struct IrqLock {
    uint32_t pm;
    IrqLock() : pm(__get_PRIMASK()) { __disable_irq(); }
    ~IrqLock() { __set_PRIMASK(pm); }
};

// emergency stop: the positions are not trusted any more (the ESCs may lose power). Every joint starts again
// at 0 (+ the configured offset) from its next encoder reading; a zero / homing is gone.
void Joint_ForgetPositions() {
    IrqLock l;
    for (int i = 0; i < RBM_JOINTS; i++) {
        Joint &j = J[i];
        j.first = true;
        j.offset = j.offset_cfg;
    }
}

void Joint_SetDrive(bool drive) {
    IrqLock l;
    if (drive_on && !drive) {
        for (int s = 0; s < RBM_TRAJ_SLOTS; s++)
            if (traj_live(T[s])) traj_end(s, RBM_TRAJ_ABORTED, RBM_MODE_OFF);
        for (int i = 0; i < RBM_JOINTS; i++) { J[i].traj = -1; enter_mode(J[i], RBM_MODE_OFF); }
    }
    drive_on = drive;
}

int Joint_Configure(const rbm_joint_config_t &c) {
    if (c.joint >= RBM_JOINTS) return RBM_NACK_BAD_JOINT;
    if (!(c.gear > 0.0f) || !std::isfinite(c.gear)) return RBM_NACK_BAD_CONFIG;
    IrqLock l;
    Joint &j = J[c.joint];
    float dir = (c.flags & RBM_JF_INVERT) ? -1.0f : 1.0f;
    bool enable = (c.flags & RBM_JF_ENABLE) != 0;
    bool kinematic = c.motor != j.motor_cfg || c.gear != j.gear || dir != j.dir ||
                     c.offset != j.offset || (c.flags & RBM_JF_ZERO_HERE) || !enable;
    if (kinematic) {                                     // the position changes meaning: stop
        traj_release_joint(c.joint, RBM_TRAJ_CANCELED);
        enter_mode(j, RBM_MODE_OFF);
    }
    bool type_changed = c.motor != j.motor_cfg;
    j.enabled = enable;
    j.motor_cfg = c.motor;
    j.temp_max = c.temp_max;
    j.gear = c.gear;
    j.dir = dir;
    j.offset = c.offset;
    if (!(c.flags & RBM_JF_ZERO_HERE)) j.offset_cfg = c.offset;
    else
        j.offset = c.offset - (double)dir * (double)j.counts * (TWO_PI / 8192.0) / gear(j);
    j.limits = (c.flags & RBM_JF_LIMITS) && c.pos_min < c.pos_max;
    j.pmin = c.pos_min; j.pmax = c.pos_max;
    j.vmax_cfg = c.vel_max > 0 ? c.vel_max : 0;
    j.amax = c.acc_max > 0 ? c.acc_max : 0;
    j.imax_cfg = c.cur_max > 0 ? c.cur_max : 0;
    j.ferr = c.follow_err > 0 ? c.follow_err : 0;
    j.timeout_ms = c.stream_timeout_ms ? c.stream_timeout_ms : 100;
    if ((type_changed || j.def_gear != gear(j)) && !j.gains_set) default_gains(j, c.joint);
    return 0;
}

int Joint_SetGains(const rbm_joint_gains_t &g) {
    if (g.joint >= RBM_JOINTS) return RBM_NACK_BAD_JOINT;
    IrqLock l;
    Joint &j = J[g.joint];
    j.g = g;
    j.gains_set = true;
    if (j.g.pos_i_max < 0) j.g.pos_i_max = 0;
    if (j.g.vel_i_max < 0) j.g.vel_i_max = 0;
    j.pos_i = clampf(j.pos_i, -j.g.pos_i_max, j.g.pos_i_max);
    j.vel_i = clampf(j.vel_i, -j.g.vel_i_max, j.g.vel_i_max);
    return 0;
}

static int check_joint(uint8_t idx) {
    if (idx >= RBM_JOINTS) return RBM_NACK_BAD_JOINT;
    if (!J[idx].enabled) return RBM_NACK_NOT_CONFIGURED;
    if (!drive_on) return RBM_NACK_NOT_DRIVE;
    return 0;
}

int Joint_Stream(uint8_t idx, uint8_t mode, float value, float vlim) {
    int r = check_joint(idx);
    if (r) return r;
    if (mode != RBM_MODE_CURRENT && mode != RBM_MODE_VELOCITY && mode != RBM_MODE_POSITION) return RBM_NACK_BAD_LENGTH;
    IrqLock l;
    Joint &j = J[idx];
    if (j.traj >= 0) return RBM_NACK_JOINT_BUSY;
    j.fault = RBM_FAULT_NONE;
    if (!std::isfinite(value)) value = 0;
    j.stream_val = value;
    j.stream_vlim = (std::isfinite(vlim) && vlim > 0) ? vlim : 0;
    j.stream_tick = HAL_GetTick();
    enter_mode(j, mode);
    return 0;
}

int Joint_SetMode(uint8_t idx, uint8_t mode) {
    if (idx >= RBM_JOINTS) return RBM_NACK_BAD_JOINT;
    if (mode != RBM_MODE_OFF && mode != RBM_MODE_HOLD) return RBM_NACK_BAD_LENGTH;
    IrqLock l;
    Joint &j = J[idx];
    traj_release_joint(idx, RBM_TRAJ_CANCELED);
    if (mode == RBM_MODE_OFF) { enter_mode(j, RBM_MODE_OFF); j.fault = RBM_FAULT_NONE; return 0; }
    int r = check_joint(idx);
    if (r) return r;
    j.fault = RBM_FAULT_NONE;
    enter_mode(j, RBM_MODE_HOLD);
    return 0;
}

int Traj_Cancel(uint16_t id) {
    IrqLock l;
    for (int s = 0; s < RBM_TRAJ_SLOTS; s++)
        if (traj_live(T[s]) && (id == 0xFFFF || T[s].id == id)) traj_end(s, RBM_TRAJ_CANCELED, RBM_MODE_HOLD);
    return 0;
}

int Traj_Points(const uint8_t *p, uint16_t len, uint16_t *detail) {
    rbm_traj_hdr_t h;
    if (len < sizeof(h)) return RBM_NACK_BAD_LENGTH;
    memcpy(&h, p, sizeof(h));
    if (h.n_joints == 0 || h.n_joints > RBM_JOINTS) return RBM_NACK_BAD_JOINT;
    if (len != RBM_TRAJ_PAYLOAD_SIZE(h.n_joints, h.n_points)) return RBM_NACK_BAD_LENGTH;
    const uint8_t *jl = p + sizeof(h);
    const uint8_t *pts = jl + h.n_joints;
    *detail = h.traj_id;

    IrqLock l;
    int s = -1;
    if (h.flags & RBM_TF_FIRST) {
        uint16_t seen = 0;
        for (int k = 0; k < h.n_joints; k++) {
            int r = check_joint(jl[k]);
            if (r) { *detail = jl[k]; return r; }
            if (seen & (1u << jl[k])) { *detail = jl[k]; return RBM_NACK_BAD_JOINT; }
            seen |= (uint16_t)(1u << jl[k]);
        }
        for (int i = 0; i < RBM_TRAJ_SLOTS; i++)          // a trajectory with the same id is replaced
            if (traj_live(T[i]) && T[i].id == h.traj_id) traj_end(i, RBM_TRAJ_CANCELED, RBM_MODE_HOLD);
        for (int i = 0; i < RBM_TRAJ_SLOTS && s < 0; i++) if (!traj_live(T[i])) s = i;
        if (s < 0) return RBM_NACK_NO_SLOT;
        for (int k = 0; k < h.n_joints; k++) {            // joints leave their old trajectory / position target
            traj_release_joint(jl[k], RBM_TRAJ_CANCELED);
            if (J[jl[k]].mode == RBM_MODE_POSITION) enter_mode(J[jl[k]], RBM_MODE_HOLD);
            J[jl[k]].fault = RBM_FAULT_NONE;
        }
        Traj &t = T[s];
        t.id = h.traj_id;
        t.nj = h.n_joints;
        memcpy(t.joints, jl, h.n_joints);
        t.active = (uint16_t)((1u << h.n_joints) - 1);
        t.last_rx = false;
        t.delay = h.start_delay_ms;
        t.t_us = 0;
        t.end_us = 0;
        t.head = t.tail = 0;
        for (int k = 0; k < h.n_joints; k++) J[jl[k]].traj = (int8_t)s;
        t.state = RBM_TRAJ_WAITING;
    } else {
        for (int i = 0; i < RBM_TRAJ_SLOTS && s < 0; i++)
            if (traj_live(T[i]) && T[i].id == h.traj_id) s = i;
        if (s < 0) return RBM_NACK_BAD_TRAJ;
        if (T[s].nj != h.n_joints || memcmp(T[s].joints, jl, h.n_joints) != 0) return RBM_NACK_BAD_TRAJ;
    }

    Traj &t = T[s];
    uint32_t psz = RBM_TRAJ_POINT_SIZE(h.n_joints);
    for (int n = 0; n < h.n_points; n++) {
        const uint8_t *q = pts + n * psz;
        uint32_t tu;
        memcpy(&tu, q, 4);
        bool empty = (t.head == 0 && t.tail == 0);
        if (!empty && tu <= t.end_us) { *detail = (uint16_t)n; return RBM_NACK_BAD_TRAJ; }
        if (q_count(t) >= RBM_TRAJ_QUEUE) { *detail = (uint16_t)n; return RBM_NACK_QUEUE_FULL; }
        uint32_t i = t.head % RBM_TRAJ_QUEUE;
        t.q_t[i] = tu;
        for (int k = 0; k < h.n_joints; k++) {
            double pos; float vel;
            memcpy(&pos, q + 4 + 12 * k, 8);
            memcpy(&vel, q + 12 + 12 * k, 4);
            if (!std::isfinite(pos)) pos = J[t.joints[k]].ref_p;
            if (!std::isfinite(vel)) vel = 0;
            t.q_p[i][k] = pos;
            t.q_v[i][k] = vel;
        }
        __DMB();
        t.head++;
        t.end_us = tu;
    }
    if (h.flags & RBM_TF_LAST) t.last_rx = true;
    return 0;
}

// ============================================================================
// telemetry
// ============================================================================
uint16_t Joint_OnlineMask() {
    uint32_t now = HAL_GetTick();
    uint16_t m = 0;
    for (int i = 0; i < RBM_JOINTS; i++) if (online(J[i], now)) m |= (uint16_t)(1u << i);
    return m;
}
uint16_t Joint_M2006Mask() {
    uint16_t m = 0;
    for (int i = 0; i < RBM_JOINTS; i++) if (is_m2006(J[i])) m |= (uint16_t)(1u << i);
    return m;
}
uint16_t Joint_ConfiguredMask() {
    uint16_t m = 0;
    for (int i = 0; i < RBM_JOINTS; i++) if (J[i].enabled) m |= (uint16_t)(1u << i);
    return m;
}

int Joint_FillState(rbm_joint_state_t *out) {
    uint32_t now = HAL_GetTick();
    int n = 0;
    IrqLock l;
    for (int i = 0; i < RBM_JOINTS; i++) {
        const Joint &j = J[i];
        if (!online(j, now) && !j.enabled) continue;
        rbm_joint_state_t &s = out[n++];
        s.joint = (uint8_t)i;
        s.mode = j.mode;
        s.fault = j.fault;
        s.temp = j.temp;
        s.pos = j.pos;
        s.vel = j.vel;
        s.cur = j.cur;
        bool pos_mode = j.mode == RBM_MODE_POSITION || j.mode == RBM_MODE_HOLD;
        s.ref_pos = pos_mode ? j.ref_p : j.pos;
        s.ref_vel = (pos_mode || j.mode == RBM_MODE_VELOCITY) ? j.v_cmd : 0.0f;
        s.cmd_cur = j.out_a;
    }
    return n;
}

void Traj_FillStatus(rbm_traj_status_t *out) {
    IrqLock l;
    for (int s = 0; s < RBM_TRAJ_SLOTS; s++) {
        const Traj &t = T[s];
        rbm_traj_status_t &o = out[s];
        o.traj_id = t.id;
        o.state = t.state;
        uint32_t c = q_count(t);
        o.queued = (uint8_t)c;
        o.free = (uint8_t)(RBM_TRAJ_QUEUE - c);
        o.n_joints = (uint8_t)__builtin_popcount(t.active);
        o.reserved = 0;
        o.t_us = t.t_us;
        o.end_us = t.end_us;
    }
}

int Joint_LedMode(int i) {
    if (!online(J[i], HAL_GetTick())) return -1;
    return J[i].mode;
}

uint32_t Joint_TickCount() { return ticks; }
