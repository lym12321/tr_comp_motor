#pragma once

#include "FreeRTOS.h"
#include "task.h"
#include "bsp/can.h"
#include "bsp/sys.h"

#include <cstdint>

namespace motor::internal {

template <typename T, uint8_t Limit>
struct device_registry {
    T*      devices[BSP_CAN_DEVICE_COUNT][Limit] = {};
    uint8_t cnt[BSP_CAN_DEVICE_COUNT]            = {};

    [[nodiscard]] bool add(bsp_can_e port, T* dev) {
        const bool lock = xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED;
        const unsigned long state = lock ? bsp_sys_enter_critical() : 0UL;
        bool ok = false;
        if (cnt[port] < Limit && find_by_feedback_id_unlocked(port, dev->feedback_id) == nullptr) {
            devices[port][cnt[port]++] = dev;
            ok = true;
        }
        if (lock) bsp_sys_exit_critical(state);
        return ok;
    }

    void remove(bsp_can_e port, const T* dev) {
        if (port < 0 || port >= BSP_CAN_DEVICE_COUNT) return;
        const bool lock = xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED;
        const unsigned long state = lock ? bsp_sys_enter_critical() : 0UL;
        for (uint8_t i = 0; i < cnt[port]; i++) {
            if (devices[port][i] == dev) {
                devices[port][i] = devices[port][cnt[port] - 1];
                devices[port][--cnt[port]] = nullptr;
                break;
            }
        }
        if (lock) bsp_sys_exit_critical(state);
    }

    [[nodiscard]] T* find_by_feedback_id(bsp_can_e port, uint16_t fid) const {
        return find_by_feedback_id_unlocked(port, fid);
    }

private:
    [[nodiscard]] T* find_by_feedback_id_unlocked(bsp_can_e port, uint16_t fid) const {
        for (uint8_t i = 0; i < cnt[port]; i++)
            if (devices[port][i]->feedback_id == fid)
                return devices[port][i];
        return nullptr;
    }
};

}
