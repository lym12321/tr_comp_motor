#include "motor/gyj.h"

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

static constexpr uint16_t feedback_base = 0xf0;
static constexpr uint16_t ctrl_id_map[] = { 0xaf, 0xae };
static constexpr size_t group_count = std::size(ctrl_id_map);

static gyj *devices[BSP_CAN_DEVICE_COUNT][GYJ_MOTOR_LIMIT];
static bool ctrl_id_used[BSP_CAN_DEVICE_COUNT][group_count];
static uint8_t can_tx_buf[BSP_CAN_DEVICE_COUNT][group_count][8];

// ── FreeRTOS 任务 ────────────────────────────────────────────────────────────

[[noreturn]] static void task(void *args);
static StaticTask_t task_buffer;
static StackType_t task_stack[TASK_STACK_SIZE];
static TaskHandle_t task_handle = nullptr;

gyj::gyj(const char *name, const param_t &param, float ratio)
    : ratio(ratio), param(param)
{
    internal::copy_name(this->name, name);
    ctrl_id     = ctrl_id_map[param.id < 4 ? 0 : 1];
    feedback_id = static_cast<uint16_t>(feedback_base + param.id);
}

void gyj::update(float val) {
    if (!std::isfinite(val)) val = 0.0f;
    const auto next_output = static_cast<int16_t>(
        std::clamp(val, -32768.0f, 32767.0f));
    const unsigned long state = bsp_sys_enter_critical();
    if (!enabled || tx == nullptr) {
        bsp_sys_exit_critical(state);
        return;
    }
    output = next_output;
    tx[0] = output >> 8;
    tx[1] = output & 0xff;
    bsp_sys_exit_critical(state);
}

void gyj::clear_output() {
    output = 0;
    if (tx == nullptr) return;
    tx[0] = 0;
    tx[1] = 0;
}

bsp_status_t gyj::enable() {
    const unsigned long state = bsp_sys_enter_critical();
    const auto status = submit_mode(param.mode, param.have_feedback);
    bsp_sys_exit_critical(state);
    return status;
}

bsp_status_t gyj::disable() {
    return set_mode(DISABLE, false, false);
}

void gyj::clear() {
    const unsigned long state = bsp_sys_enter_critical();
    clear_output();
    feedback = feedback_t{};
    bsp_sys_exit_critical(state);
}

gyj::feedback_t gyj::state() const {
    const unsigned long state = bsp_sys_enter_critical();
    const feedback_t copy = feedback;
    bsp_sys_exit_critical(state);
    return copy;
}

static uint8_t mode_data[BSP_CAN_DEVICE_COUNT][8];

bsp_status_t gyj::set_mode(mode_e m, bool have_feedback, bool save) {
    const unsigned long state = bsp_sys_enter_critical();
    const auto status = submit_mode(m, have_feedback);
    if (status == BSP_STATUS_OK && save) {
        param.mode = m;
        param.have_feedback = have_feedback;
    }
    bsp_sys_exit_critical(state);
    return status;
}

bsp_status_t gyj::submit_mode(mode_e mode, bool have_feedback) {
    if (tx == nullptr || mode < DISABLE || mode > POSITION_LOOP) return BSP_STATUS_ERROR;
    if (mode == DISABLE) {
        enabled = false;
        clear_output();
    }

    auto &data = mode_data[param.port];
    const uint8_t previous = data[param.id];
    data[param.id] = (have_feedback << 3) | (mode & 0x07);
    const auto status = bsp_can_send(param.port, 0x0a, data, sizeof(data));
    if (status != BSP_STATUS_OK) {
        data[param.id] = previous;
    } else if (mode != DISABLE) {
        if ((previous & 0x07) != mode) clear_output();
        enabled = true;
    }
    return status;
}

void gyj::decoder(bsp_can_e device, uint32_t id, const uint8_t *data, size_t len) {
    const uint32_t idx = id - feedback_base;
    if (!data || len != 8 || static_cast<unsigned>(device) >= BSP_CAN_DEVICE_COUNT ||
        idx >= GYJ_MOTOR_LIMIT) return;

    gyj *p = devices[device][idx];
    if (!p) return;

    if (data[0] >> 4 != p->param.id) return;

    feedback_t next{};
    next.raw.current = static_cast<int16_t>(data[1] << 8 | data[2]);
    next.raw.speed   = static_cast<int16_t>(data[3] << 8 | data[4]);
    next.raw.angle   = static_cast<int16_t>(data[5] << 8 | data[6]);
    next.raw.temp    = data[7];

    next.angle     = next.raw.angle;
    next.speed     = next.raw.speed;
    next.current   = next.raw.current;
    next.timestamp = bsp_time_get_ms_isr();

    const unsigned long state = bsp_sys_enter_critical();
    p->feedback = next;
    bsp_sys_exit_critical(state);
}

bsp_status_t gyj::init() {
    BSP_ASSERT(!bsp_sys_in_isr());
    BSP_ASSERT(std::isfinite(ratio) && ratio > 0.f);
    BSP_ASSERT(0 <= param.port && param.port < BSP_CAN_DEVICE_COUNT);
    BSP_ASSERT(param.id < GYJ_MOTOR_LIMIT);
    BSP_ASSERT(feedback_id == feedback_base + param.id);
    const uint8_t group = param.id / 4;
    const uint8_t slot = param.id % 4;
    const unsigned long state = bsp_sys_enter_critical();
    BSP_ASSERT(devices[param.port][param.id] == nullptr);
    tx = &can_tx_buf[param.port][group][slot * 2];
    devices[param.port][param.id] = this;
    ctrl_id_used[param.port][group] = true;
    bsp_sys_exit_critical(state);

    BSP_ASSERT(bsp_can_set_callback(param.port, feedback_id, decoder) == BSP_STATUS_OK);
    vTaskSuspendAll();
    if (task_handle == nullptr) {
        task_handle = xTaskCreateStatic(
            task, "motor::gyj", TASK_STACK_SIZE, nullptr,
            osPriorityHigh, task_stack, &task_buffer
        );
    }
    (void) xTaskResumeAll();
    BSP_ASSERT(task_handle != nullptr);
    logger::info("motor '%s' inited", name);
    return enable();
}

static void task(void *args) {
    logger::info("module inited");
    TickType_t lst_wkup = xTaskGetTickCount();
    for (;;) {
        for (uint8_t i = 0; i < BSP_CAN_DEVICE_COUNT; i++) {
            for (size_t j = 0; j < group_count; ++j) {
                if (!ctrl_id_used[i][j]) continue;
                (void) bsp_can_send(static_cast<bsp_can_e>(i), ctrl_id_map[j], can_tx_buf[i][j], 8);
            }
        }
        vTaskDelayUntil(&lst_wkup, pdMS_TO_TICKS(5));
    }
}
