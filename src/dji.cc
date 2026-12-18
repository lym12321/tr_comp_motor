#include "motor/dji.h"

#include "common.h"

#include "bsp/can.h"
#include "bsp/sys.h"
#include "bsp/time.h"
#include "utils/logger.h"

#include "task.h"

#include <algorithm>
#include <cmath>
#include <iterator>

#include "cmsis_os2.h"

using namespace motor;

#define TASK_STACK_SIZE 512

void dji::update_round(uint16_t raw_angle) {
    if (feedback_received) {
        const int32_t delta = static_cast<int32_t>(raw_angle) - lst_angle;
        if (delta < -static_cast<int32_t>(encoder_resolution / 2))
            ++feedback.round;
        else if (delta > static_cast<int32_t>(encoder_resolution / 2))
            --feedback.round;
    }
    lst_angle = raw_angle;
    feedback_received = true;
}

// 电机默认减速比
#define GM6020_DEFAULT_RATIO 1.f
#define M3508_DEFAULT_RATIO (3591.f/187.f)
#define M2006_DEFAULT_RATIO (36.f/1.f)

// 电机默认转矩常数（24V下）
#define GM6020_TORQUE_CONSTANT 0.741f
#define M3508_TORQUE_CONSTANT 0.3f
#define M2006_TORQUE_CONSTANT 0.18f

// 映射和限幅
#define GM6020_VOLTAGE_LIMIT 25000.f
#define GM6020_CURRENT_LIMIT 16384.f
#define M3508_CURRENT_LIMIT 16384.f
#define M2006_CURRENT_LIMIT 10000.f
#define GM6020_CURRENT_LIMIT_REAL 3.f
#define M3508_CURRENT_LIMIT_REAL 20.f
#define M2006_CURRENT_LIMIT_REAL 10.f

// 电机功率默认拟合系数
// W = K0 + K1 * current + K2 * speed + K3 * current * speed + K4 * current * current + K5 * speed * speed)
constexpr dji::power_param_t GM6020_DEFAULT_POWER_PARAM = {
    .k0 = 0.7507578,
    .k1 = -0.0759636,
    .k2 = -0.00153397,
    .k3 = 0.01225624,
    .k4 = 0.19101805,
    .k5 = 0.0000066450
};

constexpr dji::power_param_t M3508_DEFAULT_POWER_PARAM = {
    .k0 = 0.65213,
    .k1 = -0.15659,
    .k2 = 0.00041660,
    .k3 = 0.00235415,
    .k4 = 0.20022,
    .k5 = 1.08e-7
};

constexpr dji::power_param_t M2006_DEFAULT_POWER_PARAM = {
    .k0 = 0, .k1 = 0, .k2 = 0, .k3 = 0, .k4 = 0, .k5 = 0
};


static constexpr uint16_t feedback_base = 0x201;
static constexpr uint16_t ctrl_id_map[] = { 0x2ff, 0x1ff, 0x2fe, 0x1fe, 0x200 };
static constexpr size_t group_count = std::size(ctrl_id_map);

static dji* devices[BSP_CAN_DEVICE_COUNT][0x20b - feedback_base + 1];
static uint8_t device_count[BSP_CAN_DEVICE_COUNT];
static uint8_t ctrl_slots[BSP_CAN_DEVICE_COUNT][group_count];
static uint8_t can_tx_buf[BSP_CAN_DEVICE_COUNT][group_count][8];


// FreeRTOS Task
static StaticTask_t task_buffer;
static BSP_DTCM_BSS StackType_t task_stack[TASK_STACK_SIZE];
static TaskHandle_t task_handle = nullptr;


dji::dji(const char* name, const model_e& model, const param_t& param)
    : dji(name, model, param, -1) {}

dji::dji(const char* name, const model_e& model, const param_t& param, int timeout_ms)
    : dji(name, model, param, timeout_ms,
          model == GM6020 ? GM6020_DEFAULT_RATIO
        : model == M3508  ? M3508_DEFAULT_RATIO
                          : M2006_DEFAULT_RATIO) {}

dji::dji(const char* name, const model_e& model, const param_t& param,
         int timeout_ms, float ratio)
    : dji(name, model, param, timeout_ms, ratio,
          model == GM6020 ? GM6020_DEFAULT_POWER_PARAM
        : model == M3508  ? M3508_DEFAULT_POWER_PARAM
                          : M2006_DEFAULT_POWER_PARAM) {}

dji::dji(const char* name, const model_e& model, const param_t& param,
         int timeout_ms, float ratio, const power_param_t& power_param)
    : ratio(ratio), power_param(power_param), timeout_ms(timeout_ms),
      model(model), param(param)
{
    internal::copy_name(this->name, name);
    switch (model) {
    case GM6020:
        ctrl_id = param.mode == VOLTAGE ? (param.id < 5 ? 0x1ff : 0x2ff)
                                        : (param.id < 5 ? 0x1fe : 0x2fe);
        feedback_id = static_cast<uint16_t>(0x204 + param.id);
        break;
    case M3508:
    case M2006:
        ctrl_id = param.id < 5 ? 0x200 : 0x1ff;
        feedback_id = static_cast<uint16_t>(0x200 + param.id);
        break;
    default:
        break;
    }
}

void dji::update(float val) {
    // 控制链路的运行时异常不能让整机停在断言中，非有限输入按零输出处理。
    if (!std::isfinite(val)) val = 0.0f;
    int16_t next_output = 0;
    switch (model) {
    case GM6020:
        if (param.mode == VOLTAGE)
            next_output = static_cast<int16_t>(
                std::clamp(val, -GM6020_VOLTAGE_LIMIT, GM6020_VOLTAGE_LIMIT));
        else
            next_output = static_cast<int16_t>(
                std::clamp(val, -GM6020_CURRENT_LIMIT, GM6020_CURRENT_LIMIT));
        break;
    case M3508:
        next_output = static_cast<int16_t>(
            std::clamp(val, -M3508_CURRENT_LIMIT, M3508_CURRENT_LIMIT));
        break;
    case M2006:
        next_output = static_cast<int16_t>(
            std::clamp(val, -M2006_CURRENT_LIMIT, M2006_CURRENT_LIMIT));
        break;
    }

    const unsigned long state = bsp_sys_enter_critical();
    if (!enabled || tx == nullptr) {
        bsp_sys_exit_critical(state);
        return;
    }
    output = next_output;
    lst_update_time = bsp_time_get_ms();
    tx[0] = output >> 8;
    tx[1] = output & 0xff;
    bsp_sys_exit_critical(state);
}

void dji::enable() {
    const unsigned long state = bsp_sys_enter_critical();
    enabled = true;
    bsp_sys_exit_critical(state);
}

void dji::disable() {
    const unsigned long state = bsp_sys_enter_critical();
    enabled = false;
    clear_output();
    bsp_sys_exit_critical(state);
}

// void dji::update_torque(float val) {
//     ;
// }

void dji::clear_output() {
    output = 0;
    if (tx == nullptr) return;
    tx[0] = 0;
    tx[1] = 0;
}

void dji::clear() {
    const unsigned long state = bsp_sys_enter_critical();
    clear_output();
    feedback = feedback_t{};
    lst_angle = 0;
    feedback_received = false;
    bsp_sys_exit_critical(state);
}


// speed 为 raw, 但 current 不是
static float calc_power(float k0, float k1, float k2, float k3,
                        float k4, float k5, float current, float speed) {
    current = std::abs(current);
    speed = std::abs(speed);
    current /= 1000;
    return k0 + k1 * current + k2 * speed
           + k3 * current * speed
           + k4 * current * current
           + k5 * speed * speed;
}

// 不妨考虑速度不突变, 假设控制量为 val, 估计功率
float dji::predict_power(float val) const {
    auto [k0, k1, k2, k3, k4, k5] = power_param;
    return calc_power(k0, k1, k2, k3, k4, k5, val, state().raw.speed);
}

dji::feedback_t dji::state() const {
    const unsigned long state = bsp_sys_enter_critical();
    const feedback_t copy = feedback;
    bsp_sys_exit_critical(state);
    return copy;
}

void dji::decoder(bsp_can_e device, uint32_t id, const uint8_t* data, size_t len) {
    const uint32_t idx = id - feedback_base;
    if (!data || len != 8 || static_cast<unsigned>(device) >= BSP_CAN_DEVICE_COUNT ||
        idx >= std::size(devices[0])) return;

    dji* p = devices[device][idx];
    if (!p) return;

    const auto raw_angle = static_cast<uint16_t>(data[0] << 8 | data[1]);
    if (raw_angle >= encoder_resolution) return;

    feedback_t next{};
    next.raw.angle   = raw_angle;
    next.raw.speed   = static_cast<int16_t>(data[2] << 8 | data[3]);
    next.raw.current = static_cast<int16_t>(data[4] << 8 | data[5]);
    next.raw.temp    = data[6];

    // angle 始终反映编码器轴单圈绝对值；round 仅记录启动后检测到的过零圈数。
    next.angle = static_cast<float>(raw_angle) * two_pi
               / static_cast<float>(encoder_resolution);

    // speed - rad/s
    next.speed = static_cast<float>(next.raw.speed) / 30.f
               * static_cast<float>(M_PI) / p->ratio;
    // current - A, torque - Nm
    switch (p->model) {
    case GM6020:
        next.current = static_cast<float>(next.raw.current) / GM6020_CURRENT_LIMIT
                     * GM6020_CURRENT_LIMIT_REAL;
        next.torque  = next.current * p->ratio / GM6020_DEFAULT_RATIO
                     * GM6020_TORQUE_CONSTANT;
        break;
    case M3508:
        next.current = static_cast<float>(next.raw.current) / M3508_CURRENT_LIMIT
                     * M3508_CURRENT_LIMIT_REAL;
        next.torque  = next.current * p->ratio / M3508_DEFAULT_RATIO
                     * M3508_TORQUE_CONSTANT;
        break;
    case M2006:
        next.current = static_cast<float>(next.raw.current) / M2006_CURRENT_LIMIT
                     * M2006_CURRENT_LIMIT_REAL;
        next.torque  = next.current * p->ratio / M2006_DEFAULT_RATIO
                     * M2006_TORQUE_CONSTANT;
        break;
    }
    // power - W
    auto [k0, k1, k2, k3, k4, k5] = p->power_param;
    next.power     = calc_power(k0, k1, k2, k3, k4, k5, next.raw.current, next.raw.speed);
    next.timestamp = bsp_time_get_ms_isr();

    const unsigned long state = bsp_sys_enter_critical();
    p->update_round(raw_angle);
    next.round = p->feedback.round;
    p->feedback = next;
    bsp_sys_exit_critical(state);
}

void dji::init() {
    BSP_ASSERT(!bsp_sys_in_isr());
    BSP_ASSERT(std::isfinite(ratio) && ratio > 0.f && timeout_ms >= -1);
    BSP_ASSERT(
        std::isfinite(power_param.k0) && std::isfinite(power_param.k1) &&
        std::isfinite(power_param.k2) && std::isfinite(power_param.k3) &&
        std::isfinite(power_param.k4) && std::isfinite(power_param.k5)
    );
    BSP_ASSERT(0 <= param.port && param.port < BSP_CAN_DEVICE_COUNT);
    switch (model) {
    case GM6020:
        BSP_ASSERT(1 <= param.id && param.id <= 7);
        BSP_ASSERT(param.mode == VOLTAGE || param.mode == CURRENT);
        break;
    case M3508:
    case M2006:
        BSP_ASSERT(1 <= param.id && param.id <= 8);
        BSP_ASSERT(param.mode == CURRENT);
        break;
    default:
        BSP_ASSERT(false);
    }

    const auto port = param.port;
    const uint32_t idx = feedback_id - feedback_base;
    BSP_ASSERT(idx < std::size(devices[0]));
    const size_t group = std::find(std::begin(ctrl_id_map), std::end(ctrl_id_map), ctrl_id) - ctrl_id_map;
    BSP_ASSERT(group < group_count);
    const uint8_t slot = (param.id - 1) % 4;
    const uint8_t bit = 1U << slot;
    const unsigned long state = bsp_sys_enter_critical();
    BSP_ASSERT(devices[port][idx] == nullptr);
    BSP_ASSERT(device_count[port] < DJI_MOTOR_LIMIT);
    BSP_ASSERT((ctrl_slots[port][group] & bit) == 0);
    tx = &can_tx_buf[port][group][slot * 2];
    init_ms = bsp_time_get_ms();
    devices[port][idx] = this;
    ++device_count[port];
    ctrl_slots[port][group] |= bit;
    bsp_sys_exit_critical(state);

    BSP_ASSERT(bsp_can_set_callback(port, feedback_id, decoder) == BSP_STATUS_OK);
    vTaskSuspendAll();
    if (task_handle == nullptr) {
        task_handle = xTaskCreateStatic(
            task, "motor::dji", TASK_STACK_SIZE, nullptr,
            osPriorityHigh, task_stack, &task_buffer
        );
    }
    (void) xTaskResumeAll();
    BSP_ASSERT(task_handle != nullptr);
    enable();
    logger::info("motor '%s' inited", name);
}

void dji::check_timeout(uint32_t cur_ms) {
    if (timeout_ms == -1) return;
    const unsigned long state = bsp_sys_enter_critical();
    check_timeout_locked(cur_ms);
    bsp_sys_exit_critical(state);
}

void dji::check_timeout_locked(uint32_t now_ms) {
    const auto limit = static_cast<uint32_t>(timeout_ms);
    const uint32_t last_rx = feedback_received ? feedback.timestamp : init_ms;
    if (output != 0 && (now_ms - last_rx > limit || now_ms - lst_update_time > limit)) {
        clear_output();
    }
}

void dji::task(void*) {
    logger::info("module inited");
    TickType_t lst_wkup = xTaskGetTickCount();
    for (;;) {
        for (uint8_t i = 0; i < BSP_CAN_DEVICE_COUNT; i++) {
            if (!device_count[i]) continue;
            for (auto* motor : devices[i]) {
                if (motor == nullptr || motor->timeout_ms == -1) continue;
                const unsigned long state = bsp_sys_enter_critical();
                motor->check_timeout_locked(bsp_time_get_ms());
                bsp_sys_exit_critical(state);
            }
            for (size_t j = 0; j < group_count; ++j) {
                if (!ctrl_slots[i][j]) continue;
                (void) bsp_can_send(static_cast<bsp_can_e>(i), ctrl_id_map[j], can_tx_buf[i][j], 8);
            }
        }
        vTaskDelayUntil(&lst_wkup, pdMS_TO_TICKS(1));
    }
}
