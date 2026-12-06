#include "can_comm.hpp"

#include "bsp_log.h"
#include "crc8.hpp"

#include <cstring>

namespace mod {

std::array<CanComm, CanComm::kMaxCount> CanComm::s_pool_{};
std::size_t CanComm::s_pool_used_ = 0;

void CanComm::resetRx() noexcept {
    if (cur_recv_len_ > 0) {
        std::memset(raw_recvbuf_.data(), 0, cur_recv_len_);
    }
    recv_state_   = 0;
    cur_recv_len_ = 0;
}

void CanComm::rxCallback(bsp::CanDevice* device) {
    if (device == nullptr || device->owner() == nullptr) {
        return;
    }

    auto* comm          = static_cast<CanComm*>(device->owner());
    const uint8_t* rx   = device->rxBuff();
    const uint8_t rxlen = device->rxLen();

    // Check frame header and expected payload length when idle
    if (comm->recv_state_ == 0) {
        if (rxlen >= 2 && rx[0] == kHeader && rx[1] == comm->recv_data_len_) {
            comm->recv_state_ = 1;
        } else {
            return;
        }
    }

    if (comm->recv_state_ != 0) {
        if (static_cast<uint16_t>(comm->cur_recv_len_) + rxlen > comm->recv_buf_len_) {
            comm->resetRx();
            return;
        }

        std::memcpy(comm->raw_recvbuf_.data() + comm->cur_recv_len_, rx, rxlen);
        comm->cur_recv_len_ = static_cast<uint8_t>(comm->cur_recv_len_ + rxlen);

        if (comm->cur_recv_len_ == comm->recv_buf_len_) {
            if (comm->raw_recvbuf_[comm->recv_buf_len_ - 1] == kTail) {
                const uint8_t expected_crc =
                    alg::crc::crc8(comm->raw_recvbuf_.data() + 2, comm->recv_data_len_);
                if (comm->raw_recvbuf_[comm->recv_buf_len_ - 2] == expected_crc) {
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

void CanComm::lostCallback(void* owner) {
    if (owner == nullptr) {
        return;
    }
    auto* comm = static_cast<CanComm*>(owner);
    comm->resetRx();
    bsp::log::warning("[can_comm] can comm rx[0x%lx] lost, reset rx state.",
                      static_cast<unsigned long>(comm->can_dev_.rxId()));
}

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

    raw_sendbuf_[0]                 = kHeader;
    raw_sendbuf_[1]                 = send_data_len_;
    raw_sendbuf_[send_buf_len_ - 1] = kTail;

    bsp::CanDevice::Config can_cfg = config.can_config;
    can_cfg.owner                  = this;
    can_cfg.callback               = &CanComm::rxCallback;
    if (!can_dev_.init(can_cfg)) {
        return false;
    }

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

void CanComm::send(const uint8_t* data) {
    if (!initialized_ || data == nullptr) {
        return;
    }

    std::memcpy(raw_sendbuf_.data() + 2, data, send_data_len_);
    raw_sendbuf_[2 + send_data_len_] = alg::crc::crc8(data, send_data_len_);

    for (uint8_t i = 0; i < send_buf_len_; i = static_cast<uint8_t>(i + bsp::CanDevice::kMaxDataLen)) {
        const uint8_t remaining = static_cast<uint8_t>(send_buf_len_ - i);
        const uint8_t send_len  = remaining >= bsp::CanDevice::kMaxDataLen
                                      ? bsp::CanDevice::kMaxDataLen
                                      : remaining;
        can_dev_.transmit(raw_sendbuf_.data() + i, send_len);
    }
}

void* CanComm::get() noexcept {
    update_flag_ = false;
    return unpacked_recv_data_.data();
}

} // namespace mod
