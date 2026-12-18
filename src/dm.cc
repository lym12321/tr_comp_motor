#include "motor/dm.h"

#include "common.h"

#include <algorithm>
#include <cmath>

#include "bsp/sys.h"
#include "bsp/time.h"
#include "utils/logger.h"

using namespace motor;

static dm *devices[BSP_CAN_DEVICE_COUNT][DM_MOTOR_LIMIT];

static const uint8_t reset_cmd[] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xfb };
static const uint8_t enable_cmd[] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xfc };
static const uint8_t disable_cmd[] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xfd };

dm::dm(const char *name_, const param_t &param_) : param(param_) {
    internal::copy_name(name, name_);
    switch (param_.mode) {
    case MIT:
        ctrl_id = param_.slave_id;
        break;
    case POSITION_SPEED:
        ctrl_id = static_cast<uint16_t>(0x100 + param_.slave_id);
        break;
    case SPEED:
        ctrl_id = static_cast<uint16_t>(0x200 + param_.slave_id);
        break;
    default:
        break;
    }
    feedback_id = param_.master_id;
}

bsp_status_t dm::reset() const {
    return bsp_can_send(param.port, ctrl_id, reset_cmd, sizeof(reset_cmd));
}

bsp_status_t dm::enable() const {
    return bsp_can_send(param.port, ctrl_id, enable_cmd, sizeof(enable_cmd));
}

bsp_status_t dm::disable() const {
    return bsp_can_send(param.port, ctrl_id, disable_cmd, sizeof(disable_cmd));
}

static float uint_to_float(int x_int, float x_min, float x_max, int bits) {
    float span = x_max - x_min, offset = x_min;
    return static_cast<float>(x_int) * span / static_cast<float>((1 << bits) - 1) + offset;
}

static int float_to_uint(float x, float x_min, float x_max, int bits) {
    float span = x_max - x_min, offset = x_min;
    return static_cast<int>((x - offset) * (static_cast<float>((1 << bits) - 1)) / span);
}

static bsp_status_t reject_control(const dm &motor) {
    const auto status = motor.disable();
    return status == BSP_STATUS_OK ? BSP_STATUS_ERROR : status;
}

// MIT Control
bsp_status_t dm::control(float position, float speed, float Kp, float Kd, float torque) const {
    if (param.mode != MIT || !std::isfinite(position) || !std::isfinite(speed) ||
        !std::isfinite(Kp) || !std::isfinite(Kd) || !std::isfinite(torque)) {
        return reject_control(*this);
    }

    position = std::clamp(position, -param.p_max, param.p_max);
    speed = std::clamp(speed, -param.v_max, param.v_max);
    Kp = std::clamp(Kp, 0.f, 500.f);
    Kd = std::clamp(Kd, 0.f, 5.f);
    torque = std::clamp(torque, -param.t_max, param.t_max);

    uint16_t P_des = float_to_uint(position, -param.p_max, param.p_max, 16),
             V_des = float_to_uint(speed, -param.v_max, param.v_max, 12),
             Kp_ = float_to_uint(Kp, 0, 500, 12),
             Kd_ = float_to_uint(Kd, 0, 5, 12),
             T_ff = float_to_uint(torque, -param.t_max, param.t_max, 12);
    if (Kp_ != 0 && Kd_ == 0) return reject_control(*this);

    uint8_t msg[8] = {};
    msg[0] = P_des >> 8;
    msg[1] = P_des & 0xff;
    msg[2] = V_des >> 4;
    msg[3] = (V_des & 0xf) << 4 | (Kp_ >> 8);
    msg[4] = Kp_ & 0xff;
    msg[5] = Kd_ >> 4;
    msg[6] = (Kd_ & 0xf) << 4 | (T_ff >> 8);
    msg[7] = T_ff & 0xff;
    return bsp_can_send(param.port, ctrl_id, msg, sizeof msg);
}

bsp_status_t dm::control(float position, float speed) const {
    if (param.mode != POSITION_SPEED || !std::isfinite(position) || !std::isfinite(speed)) {
        return reject_control(*this);
    }
    position = std::clamp(position, -param.p_max, param.p_max);
    speed = std::clamp(speed, -param.v_max, param.v_max);
    const float f[] = { position, speed };
    static_assert(sizeof f == 8);
    return bsp_can_send(param.port, ctrl_id, reinterpret_cast<const uint8_t *>(f), sizeof f);
}

bsp_status_t dm::control(float speed) const {
    if (param.mode != SPEED || !std::isfinite(speed)) return reject_control(*this);
    speed = std::clamp(speed, -param.v_max, param.v_max);
    static_assert(sizeof speed == 4);
    return bsp_can_send(param.port, ctrl_id, reinterpret_cast<const uint8_t *>(&speed), sizeof speed);
}

void dm::decoder(bsp_can_e device, uint32_t id, const uint8_t *data, size_t len) {
    if (!data || len != 8 || static_cast<unsigned>(device) >= BSP_CAN_DEVICE_COUNT) return;

    dm *p = nullptr;
    for (auto *motor : devices[device]) {
        if (!motor) return;
        if (motor->feedback_id == id) {
            p = motor;
            break;
        }
    }
    if (!p) return;

    const auto para = p->get_param();
    const uint8_t payload_id = data[0] & 0x0f;
    if (payload_id != para->slave_id) return;

    const auto s = data;
    feedback_t next{};
    next.raw.err = s[0] >> 4;
    next.raw.id = payload_id;
    next.raw.pos = s[1] << 8 | s[2];
    next.raw.vel = s[3] << 4 | (s[4] >> 4);
    next.raw.torque = (s[4] & 0xf) << 8 | s[5];
    next.raw.temp_mos = s[6];
    next.raw.temp_rotor = s[7];

    next.pos = uint_to_float(next.raw.pos, -para->p_max, para->p_max, 16);
    next.vel = uint_to_float(next.raw.vel, -para->v_max, para->v_max, 12);
    next.torque = uint_to_float(next.raw.torque, -para->t_max, para->t_max, 12);
    next.err = next.raw.err;
    next.temp_mos = next.raw.temp_mos;
    next.temp_rotor = next.raw.temp_rotor;
    next.timestamp = bsp_time_get_ms_isr();

    const unsigned long state = bsp_sys_enter_critical();
    p->feedback = next;
    bsp_sys_exit_critical(state);
}

void dm::init() {
    BSP_ASSERT(!bsp_sys_in_isr());
    BSP_ASSERT(
        std::isfinite(param.p_max) && std::isfinite(param.v_max) &&
        std::isfinite(param.t_max) && param.p_max > 0.f &&
        param.v_max > 0.f && param.t_max > 0.f
    );
    BSP_ASSERT(0 <= param.port && param.port < BSP_CAN_DEVICE_COUNT);
    BSP_ASSERT(param.slave_id <= 0x0f);
    BSP_ASSERT(param.mode == MIT || param.mode == POSITION_SPEED || param.mode == SPEED);
    const unsigned long state = bsp_sys_enter_critical();
    auto &list = devices[param.port];
    size_t idx = 0;
    while (idx < DM_MOTOR_LIMIT && list[idx]) {
        BSP_ASSERT(list[idx] != this && list[idx]->feedback_id != feedback_id);
        ++idx;
    }
    BSP_ASSERT(idx < DM_MOTOR_LIMIT);
    list[idx] = this;
    bsp_sys_exit_critical(state);
    BSP_ASSERT(bsp_can_set_callback(param.port, feedback_id, decoder) == BSP_STATUS_OK);
    logger::info("motor '%s' inited", name);
}

dm::feedback_t dm::state() const {
    const unsigned long state = bsp_sys_enter_critical();
    const feedback_t copy = feedback;
    bsp_sys_exit_critical(state);
    return copy;
}
