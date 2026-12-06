/**
 * @file seasky_protocol.cpp
 * @brief Seasky 上下位机串口通信协议编解码与 CRC8/CRC16 校验实现
 */
#include "seasky_protocol.hpp"

#include "crc16.hpp"
#include "crc8.hpp"

#include <cstddef>
#include <cstring>

namespace mod {

/**
 * @brief 计算指定缓冲区的 CRC8 校验值
 */
uint8_t SeaskyProtocol::calcCrc8(const uint8_t* data, uint16_t len) {
    return alg::crc::crc8(data, len);
}

/**
 * @brief 校验缓冲区末尾 1 字节 CRC8 是否与前 len-1 字节匹配
 */
bool SeaskyProtocol::verifyCrc8(const uint8_t* data, uint16_t len) {
    if (data == nullptr || len <= 2) {
        return false;
    }
    const uint8_t expected = alg::crc::crc8(data, static_cast<uint16_t>(len - 1));
    return expected == data[len - 1];
}

/**
 * @brief 计算指定缓冲区的 CRC16 校验值
 */
uint16_t SeaskyProtocol::calcCrc16(const uint8_t* data, uint16_t len) {
    return alg::crc::crc16(data, len);
}

/**
 * @brief 校验缓冲区末尾 2 字节（小端）CRC16 是否与前 len-2 字节匹配
 */
bool SeaskyProtocol::verifyCrc16(const uint8_t* data, uint16_t len) {
    if (data == nullptr || len <= 2) {
        return false;
    }
    const uint16_t expected = alg::crc::crc16(data, static_cast<uint16_t>(len - 2));
    return ((expected & 0xFFu) == data[len - 2]) &&
           (((expected >> 8) & 0xFFu) == data[len - 1]);
}

/**
 * @brief 校验帧头 SOF 与 4 字节帧头 CRC8，并解析数据长度与命令码 cmd_id
 */
bool SeaskyProtocol::checkHeader(Frame& frame, const uint8_t* rx_buf) {
    if (rx_buf == nullptr || rx_buf[0] != kSof) {
        return false;
    }
    frame.header.sof = rx_buf[0];
    // 帧头布局：[0]=SOF, [1..2]=data_length(小端), [3]=CRC8
    if (!verifyCrc8(rx_buf, 4)) {
        return false;
    }
    frame.header.data_length = static_cast<uint16_t>((static_cast<uint16_t>(rx_buf[2]) << 8) | rx_buf[1]);
    frame.header.crc_check   = rx_buf[3];
    frame.cmd_id             = static_cast<uint16_t>((static_cast<uint16_t>(rx_buf[5]) << 8) | rx_buf[4]);
    return true;
}

/**
 * @brief 按 Seasky 帧格式打包发送数据：[SOF][Len][CRC8][CmdID][Flags][Float*N][CRC16]
 */
uint16_t SeaskyProtocol::packSendData(uint16_t send_id,
                                      uint16_t flags_register,
                                      const float* tx_data,
                                      uint8_t float_length,
                                      uint8_t* tx_buf,
                                      uint16_t* tx_buf_len) {
    if (tx_buf == nullptr || (float_length > 0 && tx_data == nullptr)) {
        if (tx_buf_len != nullptr) {
            *tx_buf_len = 0;
        }
        return 0;
    }

    // data_len 包含 2 字节 flags_register 与 float_length 个 4 字节浮点数
    const uint16_t data_len = static_cast<uint16_t>(static_cast<uint16_t>(float_length) * 4u + 2u);

    // 帧头（4 字节）：SOF + 2 字节小端数据长度 + 1 字节帧头 CRC8
    tx_buf[0] = kSof;
    tx_buf[1] = static_cast<uint8_t>(data_len & 0xFFu);
    tx_buf[2] = static_cast<uint8_t>((data_len >> 8) & 0xFFu);
    tx_buf[3] = alg::crc::crc8(tx_buf, 3);

    // 命令 ID（2 字节小端）
    tx_buf[4] = static_cast<uint8_t>(send_id & 0xFFu);
    tx_buf[5] = static_cast<uint8_t>((send_id >> 8) & 0xFFu);

    // 16 位状态标志寄存器（2 字节小端）
    tx_buf[6] = static_cast<uint8_t>(flags_register & 0xFFu);
    tx_buf[7] = static_cast<uint8_t>((flags_register >> 8) & 0xFFu);

    // 浮点载荷区
    if (float_length > 0) {
        std::memcpy(tx_buf + 8, tx_data, static_cast<std::size_t>(float_length) * sizeof(float));
    }

    // 整帧 CRC16 校验（覆盖帧头至载荷末尾，小端写入帧尾）
    const uint16_t crc16      = alg::crc::crc16(tx_buf, static_cast<uint16_t>(data_len + 6u));
    tx_buf[data_len + 6u]     = static_cast<uint8_t>(crc16 & 0xFFu);
    tx_buf[data_len + 7u]     = static_cast<uint8_t>((crc16 >> 8) & 0xFFu);
    const uint16_t total_len  = static_cast<uint16_t>(data_len + kOffsetBytes);

    if (tx_buf_len != nullptr) {
        *tx_buf_len = total_len;
    }
    return total_len;
}

/**
 * @brief 校验并解包一帧 Seasky 接收数据，返回解析到的 cmd_id（失败返回 0）
 */
uint16_t SeaskyProtocol::parseRecvData(const uint8_t* rx_buf,
                                       uint16_t& flags_register,
                                       uint8_t* rx_data,
                                       uint16_t max_rx_len) {
    if (rx_buf == nullptr || rx_data == nullptr) {
        return 0;
    }

    // 先校验帧头与帧头 CRC8
    Frame frame{};
    if (!checkHeader(frame, rx_buf)) {
        return 0;
    }

    // 数据区至少需包含 2 字节标志寄存器
    if (frame.header.data_length < 2) {
        return 0;
    }

    const uint16_t total_len   = static_cast<uint16_t>(kOffsetBytes + frame.header.data_length);
    const uint16_t payload_len = static_cast<uint16_t>(frame.header.data_length - 2u);
    if (max_rx_len > 0 && payload_len > max_rx_len) {
        return 0;
    }

    // 校验整帧 CRC16
    if (!verifyCrc16(rx_buf, total_len)) {
        return 0;
    }

    flags_register = static_cast<uint16_t>((static_cast<uint16_t>(rx_buf[7]) << 8) | rx_buf[6]);
    if (payload_len > 0) {
        std::memcpy(rx_data, rx_buf + 8, payload_len);
    }
    return frame.cmd_id;
}

} // namespace mod
