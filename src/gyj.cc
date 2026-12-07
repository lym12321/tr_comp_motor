#include "motor/gyj.h"

#include "device_registry.h"

#include "bsp/can.h"
#include "bsp/sys.h"
#include "bsp/time.h"
#include "utils/logger.h"

#include "task.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "cmsis_os2.h"

using namespace motor;

#define TASK_STACK_SIZE 512

#define ID_COUNT 2
static constexpr uint16_t ctrl_id_map[] = { 0xaf, 0xae };

static uint8_t id_trans(uint16_t x) {
    for (uint8_t i = 0; i < ID_COUNT; i++)
        if (ctrl_id_map[i] == x) return i;
    return 0;
}

static internal::device_registry<gyj, GYJ_MOTOR_LIMIT> registry;
static bool ctrl_id_used[BSP_CAN_DEVICE_COUNT][ID_COUNT];
static uint8_t can_tx_buf[BSP_CAN_DEVICE_COUNT][ID_COUNT][8];

// ── FreeRTOS 任务 ────────────────────────────────────────────────────────────

static bool inited = false;
[[noreturn]] static void task(void *args);
static StaticTask_t task_buffer;
static StackType_t task_stack[TASK_STACK_SIZE];
static TaskHandle_t task_handle = nullptr;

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

gyj::gyj(const char *name, const param_t &param, float ratio)
    : ratio(ratio), param(param)
{
    copy_motor_name(this->name, name);
    ctrl_id     = param.id < 4 ? 0xaf : 0xae;
    feedback_id = static_cast<uint16_t>(0xf0 + param.id);
}

gyj::~gyj() {
    if (!registered) return;
    const bool lock = xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED;
    const unsigned long state = lock ? bsp_sys_enter_critical() : 0UL;
    clear_output();
    if (lock) bsp_sys_exit_critical(state);
    registry.remove(param.port, this);
}

void gyj::update(float val) {
    if (!std::isfinite(val)) val = 0.0f;
    const auto next_output = static_cast<int16_t>(
        std::clamp(val, -32768.0f, 32767.0f));
    const uint8_t cid = id_trans(ctrl_id);
    const uint8_t mid = param.id < 4 ? param.id : param.id - 4;
    const unsigned long state = bsp_sys_enter_critical();
    if (!enabled) {
        bsp_sys_exit_critical(state);
        return;
    }
    output = next_output;
    can_tx_buf[param.port][cid][mid << 1]       = output >> 8;
    can_tx_buf[param.port][cid][(mid << 1) | 1] = output & 0xff;
    bsp_sys_exit_critical(state);
}

void gyj::clear_output() {
    const uint8_t cid = id_trans(ctrl_id);
    const uint8_t mid = param.id < 4 ? param.id : param.id - 4;
    output = 0;
    can_tx_buf[param.port][cid][mid << 1]       = 0;
    can_tx_buf[param.port][cid][(mid << 1) | 1] = 0;
}

bsp_status_t gyj::enable() {
    const unsigned long state = bsp_sys_enter_critical();
    const auto status = submit_mode(param.mode, param.have_feedback);
    if (status == BSP_STATUS_OK) enabled = param.mode != DISABLE;
    bsp_sys_exit_critical(state);
    return status;
}

bsp_status_t gyj::disable() {
    const unsigned long state = bsp_sys_enter_critical();
    enabled = false;
    clear_output();
    const auto status = submit_mode(DISABLE, false);
    bsp_sys_exit_critical(state);
    return status;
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

bsp_status_t gyj::set_mode(mode_e m, bool have_feedback, bool modified) {
    const unsigned long state = bsp_sys_enter_critical();
    const auto status = submit_mode(m, have_feedback);
    if (status == BSP_STATUS_OK && modified) {
        param.mode = m;
        param.have_feedback = have_feedback;
    }
    bsp_sys_exit_critical(state);
    return status;
}

bsp_status_t gyj::submit_mode(mode_e mode, bool have_feedback) {
    auto &data = mode_data[param.port];
    const uint8_t previous = data[param.id];
    data[param.id] = (have_feedback << 3) | (mode & 0x07);
    const auto status = bsp_can_send(param.port, 0x0a, data, sizeof(data));
    if (status != BSP_STATUS_OK) data[param.id] = previous;
    return status;
}

void gyj::decoder(bsp_can_e device, uint32_t id, const uint8_t *data, size_t len) {
    if (!data || len != 8) return;

    gyj *p = registry.find_by_feedback_id(device, static_cast<uint16_t>(id));
    if (!p) return;

    // CAN 数据来自外设，错误 ID 只丢弃该帧，不能按程序不变量处理。
    if (data[0] >> 4 != p->param.id) return;

    feedback_t next{};
    next.raw.current = static_cast<int16_t>(data[1] << 8 | data[2]);
    next.raw.speed   = static_cast<int16_t>(data[3] << 8 | data[4]);
    next.raw.angle   = static_cast<int16_t>(data[5] << 8 | data[6]);
    next.raw.temp    = data[7];

    // 协议单位尚未定义，保持原始计数语义，避免伪造 rad/rad/s 单位。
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
    if (!registered) {
        BSP_ASSERT(std::isfinite(ratio) && ratio > 0.f);
        BSP_ASSERT(0 <= param.port && param.port < BSP_CAN_DEVICE_COUNT);
        BSP_ASSERT(param.id < GYJ_MOTOR_LIMIT);
        BSP_ASSERT(registry.add(param.port, this));
        const unsigned long state = bsp_sys_enter_critical();
        ctrl_id_used[param.port][id_trans(ctrl_id)] = true;
        bsp_sys_exit_critical(state);

        vTaskSuspendAll();
        if (!inited) {
            task_handle = xTaskCreateStatic(
                task, "motor::gyj", TASK_STACK_SIZE, nullptr,
                osPriorityHigh, task_stack, &task_buffer
            );
            inited = task_handle != nullptr;
        }
        (void) xTaskResumeAll();
        BSP_ASSERT(inited);

        BSP_ASSERT(bsp_can_set_callback(param.port, feedback_id, decoder) == BSP_STATUS_OK);
        registered = true;
        logger::info("motor '%s' inited", name);
    }
    return enable();
}

static void task(void *args) {
    logger::info("module inited");
    TickType_t lst_wkup = xTaskGetTickCount();
    for (;;) {
        for (uint8_t i = 0; i < BSP_CAN_DEVICE_COUNT; i++) {
            if (!registry.cnt[i]) continue;
            for (uint8_t j = 0; j < ID_COUNT; j++) {
                if (!ctrl_id_used[i][j]) continue;
                uint8_t frame[8];
                const unsigned long state = bsp_sys_enter_critical();
                std::memcpy(frame, can_tx_buf[i][j], sizeof(frame));
                bsp_sys_exit_critical(state);
                bsp_can_send(static_cast<bsp_can_e>(i), ctrl_id_map[j], frame, 8);
            }
        }
        vTaskDelayUntil(&lst_wkup, pdMS_TO_TICKS(5));
    }
}
