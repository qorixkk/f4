#pragma once

#include "referee_vt.hpp"

namespace mod {

/**
 * @brief Video-transmission (图传) referee link task wrapper (decoupled from robot_def.h).
 */
class RefereeVtTask {
public:
    RefereeVtTask() = default;
    ~RefereeVtTask() = default;

    RefereeVtTask(const RefereeVtTask &)            = delete;
    RefereeVtTask &operator=(const RefereeVtTask &) = delete;
    RefereeVtTask(RefereeVtTask &&)                 = delete;
    RefereeVtTask &operator=(RefereeVtTask &&)      = delete;

    /**
     * @brief Initialize VT-link referee receiver via RefereeVt::instance().
     */
    RefereeVtInfo *init(UART_HandleTypeDef *vt_usart_handle);

    [[nodiscard]] RefereeVtInfo *info() noexcept { return vt_info_; }
    [[nodiscard]] const RefereeVtInfo *info() const noexcept { return vt_info_; }

    static RefereeVtTask &instance() noexcept;

private:
    RefereeVtInfo *vt_info_ = nullptr;
};

} // namespace mod
