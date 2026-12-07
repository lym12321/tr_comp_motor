#include "motor/dm.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

#include "bsp/sys.h"
#include "bsp/time.h"
#include "utils/logger.h"

using namespace motor;

#include "device_registry.h"

static internal::device_registry<dm, DM_MOTOR_LIMIT> registry;

static const uint8_t reset_cmd[] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xfb };
static const uint8_t enable_cmd[] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xfc };
static const uint8_t disable_cmd[] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xfd };

static void copy_motor_name(char (&dst)[16], const char *src) {
    size_t i = 0;
    if (src != nullptr) {
        while (i + 1 < sizeof(dst) && src[i] != '\0') {
            dst[i] = src[i];
            ++i;
        }
    }
    dst[i] = '\0';
}

dm::dm(const char *name_, const param_t &param_) : param(param_) {
    copy_motor_name(name, name_);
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

dm::~dm() {
    if (registered) registry.remove(param.port, this);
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

// MIT Control
bsp_status_t dm::control(float position, float speed, float Kp, float Kd, float torque) const {
    if (param.mode != MIT) { (void) disable(); return BSP_STATUS_ERROR; }
    if (!std::isfinite(position) || !std::isfinite(speed) || !std::isfinite(Kp) ||
        !std::isfinite(Kd) || !std::isfinite(torque)) {
        (void) disable();
        return BSP_STATUS_ERROR;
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
    if (Kp_ != 0 && Kd_ == 0) { (void) disable(); return BSP_STATUS_ERROR; }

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
    if (param.mode != POSITION_SPEED) { (void) disable(); return BSP_STATUS_ERROR; }
    if (!std::isfinite(position) || !std::isfinite(speed)) {
        (void) disable();
        return BSP_STATUS_ERROR;
    }
    position = std::clamp(position, -param.p_max, param.p_max);
    speed = std::clamp(speed, -param.v_max, param.v_max);
    const float f[] = { position, speed };
    static_assert(sizeof f == 8);
    return bsp_can_send(param.port, ctrl_id, reinterpret_cast<const uint8_t *>(f), sizeof f);
}

bsp_status_t dm::control(float speed) const {
    if (param.mode != SPEED) { (void) disable(); return BSP_STATUS_ERROR; }
    if (!std::isfinite(speed)) {
        (void) disable();
        return BSP_STATUS_ERROR;
    }
    speed = std::clamp(speed, -param.v_max, param.v_max);
    static_assert(sizeof speed == 4);
    return bsp_can_send(param.port, ctrl_id, reinterpret_cast<const uint8_t *>(&speed), sizeof speed);
}

void dm::decoder(bsp_can_e device, uint32_t id, const uint8_t *data, size_t len) {
    if (!data || len != 8) return;

    dm *p = registry.find_by_feedback_id(device, static_cast<uint16_t>(id));
    if (!p) return;

    const auto para = p->get_param();
    const uint8_t payload_id = data[0] & 0x0f;
    if (payload_id != (para->slave_id & 0x0f)) return;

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
    if (registered) return;
    BSP_ASSERT(
        std::isfinite(param.p_max) && std::isfinite(param.v_max) &&
        std::isfinite(param.t_max) && param.p_max > 0.f &&
        param.v_max > 0.f && param.t_max > 0.f
    );
    BSP_ASSERT(0 <= param.port && param.port < BSP_CAN_DEVICE_COUNT);
    BSP_ASSERT(param.mode == MIT || param.mode == POSITION_SPEED || param.mode == SPEED);
    BSP_ASSERT(registry.add(param.port, this));
    registered = true;
    BSP_ASSERT(bsp_can_set_callback(param.port, feedback_id, decoder) == BSP_STATUS_OK);
    logger::info("motor '%s' inited", name);
}

dm::feedback_t dm::state() const {
    const unsigned long state = bsp_sys_enter_critical();
    const feedback_t copy = feedback;
    bsp_sys_exit_critical(state);
    return copy;
}
