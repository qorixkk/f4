/**
 * @file referee_vt_task.cpp
 * @brief 裁判系统图传链路任务入口封装，负责初始化 RefereeVt 并暴露只读数据指针
 */
#include "referee_vt_task.hpp"

namespace mod {

/**
 * @brief 获取全局唯一 RefereeVtTask 单例引用
 */
RefereeVtTask &RefereeVtTask::instance() noexcept {
    static RefereeVtTask s_instance;
    return s_instance;
}

/**
 * @brief 初始化图传链路串口驱动并返回解包后的图传信息结构体指针
 */
RefereeVtInfo *RefereeVtTask::init(UART_HandleTypeDef *vt_usart_handle) {
    auto &vt = RefereeVt::instance();
    vt.init(vt_usart_handle);
    vt_info_ = &vt.info();
    return vt_info_;
}

} // namespace mod
