#include "referee_vt_task.hpp"

namespace mod {

RefereeVtTask &RefereeVtTask::instance() noexcept {
    static RefereeVtTask s_instance;
    return s_instance;
}

RefereeVtInfo *RefereeVtTask::init(UART_HandleTypeDef *vt_usart_handle) {
    auto &vt = RefereeVt::instance();
    vt.init(vt_usart_handle);
    vt_info_ = &vt.info();
    return vt_info_;
}

} // namespace mod
