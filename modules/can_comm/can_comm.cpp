/**
 * @file can_comm.cpp
 * @brief 板间 CAN 长帧通信模块实现，支持多帧自动分包/组包、CRC8 校验及离线守护
 */
#include "can_comm.hpp"

#include "bsp_log.h"
#include "crc8.hpp"

#include <cstring>

namespace mod {

std::array<CanComm, CanComm::kMaxCount> CanComm::s_pool_{};
std::size_t CanComm::s_pool_used_ = 0;

/**
 * @brief 复位接收状态机并清空已缓存的原始分包数据
 */
void CanComm::resetRx() noexcept {
    if (cur_recv_len_ > 0) {
        std::memset(raw_recvbuf_.data(), 0, cur_recv_len_);
    }
    recv_state_   = 0;
    cur_recv_len_ = 0;
}

/**
 * @brief CAN 接收静态回调跳板，执行多包重组、帧尾及 CRC8 校验并喂狗
 */
void CanComm::rxCallback(bsp::CanDevice* device) {
    if (device == nullptr || device->owner() == nullptr) {
        return;
    }

    auto* comm          = static_cast<CanComm*>(device->owner());
    const uint8_t* rx   = device->rxBuff();
    const uint8_t rxlen = device->rxLen();

    // 空闲态下检查帧头与期望有效载荷长度：[kHeader][recv_data_len_]
    if (comm->recv_state_ == 0) {
        if (rxlen >= 2 && rx[0] == kHeader && rx[1] == comm->recv_data_len_) {
            comm->recv_state_ = 1;
        } else {
            return;
        }
    }

    if (comm->recv_state_ != 0) {
        // 防止异常超长分包越界，溢出则丢弃当前帧并复位状态机
        if (static_cast<uint16_t>(comm->cur_recv_len_) + rxlen > comm->recv_buf_len_) {
            comm->resetRx();
            return;
        }

        std::memcpy(comm->raw_recvbuf_.data() + comm->cur_recv_len_, rx, rxlen);
        comm->cur_recv_len_ = static_cast<uint8_t>(comm->cur_recv_len_ + rxlen);

        // 收齐整帧（帧头+长度+载荷+CRC8+帧尾）后执行完整性校验
        if (comm->cur_recv_len_ == comm->recv_buf_len_) {
            if (comm->raw_recvbuf_[comm->recv_buf_len_ - 1] == kTail) {
                const uint8_t expected_crc =
                    alg::crc::crc8(comm->raw_recvbuf_.data() + 2, comm->recv_data_len_);
                if (comm->raw_recvbuf_[comm->recv_buf_len_ - 2] == expected_crc) {
                    // 校验通过：拷贝解包数据、置更新标志并重载离线守护计数
                    std::memcpy(comm->unpacked_recv_data_.data(),
                                comm->raw_recvbuf_.data() + 2,
                                comm->recv_data_len_);
                    comm->update_flag_ = true;
                    comm->daemon_.reload();
                }
            }
            comm->resetRx();
        }
    }
}

/**
 * @brief 守护线程离线静态回调跳板，超时丢包时复位接收状态机并输出警告日志
 */
void CanComm::lostCallback(void* owner) {
    if (owner == nullptr) {
        return;
    }
    auto* comm = static_cast<CanComm*>(owner);
    comm->resetRx();
    bsp::log::warning("[can_comm] can comm rx[0x%lx] lost, reset rx state.",
                      static_cast<unsigned long>(comm->can_dev_.rxId()));
}

/**
 * @brief 初始化 CAN 通信实例，配置帧封装参数、底层 CAN 设备及离线守护模块
 */
bool CanComm::init(const Config& config) {
    if (initialized_ || config.can_config.can_handle == nullptr) {
        return false;
    }
    if (config.send_data_len > kMaxBuffSize || config.recv_data_len > kMaxBuffSize) {
        return false;
    }

    raw_sendbuf_.fill(0);
    raw_recvbuf_.fill(0);
    unpacked_recv_data_.fill(0);
    recv_state_   = 0;
    cur_recv_len_ = 0;
    update_flag_  = false;

    recv_data_len_ = config.recv_data_len;
    recv_buf_len_  = static_cast<uint8_t>(config.recv_data_len + kOffsetBytes);
    send_data_len_ = config.send_data_len;
    send_buf_len_  = static_cast<uint8_t>(config.send_data_len + kOffsetBytes);

    // 预填发送缓冲区固定字段：帧头、载荷长度、帧尾
    raw_sendbuf_[0]                 = kHeader;
    raw_sendbuf_[1]                 = send_data_len_;
    raw_sendbuf_[send_buf_len_ - 1] = kTail;

    bsp::CanDevice::Config can_cfg = config.can_config;
    can_cfg.owner                  = this;
    can_cfg.callback               = &CanComm::rxCallback;
    if (!can_dev_.init(can_cfg)) {
        return false;
    }

    // 注册离线守护，超时后自动调用 lostCallback 清理半包状态
    Daemon::Config daemon_cfg{};
    daemon_cfg.reload_count = config.daemon_count;
    daemon_cfg.init_count   = 0;
    daemon_cfg.callback     = &CanComm::lostCallback;
    daemon_cfg.owner        = this;
    if (!daemon_.init(daemon_cfg)) {
        return false;
    }

    initialized_ = true;
    return true;
}

/**
 * @brief 从静态对象池分配并初始化一个 CanComm 实例
 */
CanComm* CanComm::registerInstance(const Config& config) {
    if (s_pool_used_ >= kMaxCount) {
        return nullptr;
    }
    CanComm& instance = s_pool_[s_pool_used_];
    if (!instance.init(config)) {
        return nullptr;
    }
    ++s_pool_used_;
    return &instance;
}

/**
 * @brief 打包载荷并附加 CRC8 后，按单包最大 8 字节切片通过 CAN 连续发送
 */
void CanComm::send(const uint8_t* data) {
    if (!initialized_ || data == nullptr) {
        return;
    }

    // 填充载荷与尾部 CRC8 校验字节
    std::memcpy(raw_sendbuf_.data() + 2, data, send_data_len_);
    raw_sendbuf_[2 + send_data_len_] = alg::crc::crc8(data, send_data_len_);

    // 按标准 CAN 单帧最大长度（8 字节）分段发送
    for (uint8_t i = 0; i < send_buf_len_; i = static_cast<uint8_t>(i + bsp::CanDevice::kMaxDataLen)) {
        const uint8_t remaining = static_cast<uint8_t>(send_buf_len_ - i);
        const uint8_t send_len  = remaining >= bsp::CanDevice::kMaxDataLen
                                      ? bsp::CanDevice::kMaxDataLen
                                      : remaining;
        can_dev_.transmit(raw_sendbuf_.data() + i, send_len);
    }
}

/**
 * @brief 获取最新解包的接收数据指针并清除更新标志
 */
void* CanComm::get() noexcept {
    update_flag_ = false;
    return unpacked_recv_data_.data();
}

} // namespace mod
