/**
 * @file unicomm.cpp
 * @brief 通用可配置帧协议编解码器实现，支持定长/变长帧、帧头帧尾与 CRC8/CRC16 校验
 */
#include "unicomm.hpp"

#include "crc16.hpp"
#include "crc8.hpp"

#include <cstring>

namespace mod {

/**
 * @brief 返回当前校验方式占用的字节数（None=0, CRC8=1, CRC16=2）
 */
uint16_t UniComm::checksumSize() const noexcept {
    switch (config_.checksum) {
        case ChecksumType::Crc8:
            return 1;
        case ChecksumType::Crc16:
            return 2;
        case ChecksumType::None:
        default:
            return 0;
    }
}

/**
 * @brief 计算单帧除有效载荷外的协议固定开销字节数（帧头 + 可选长度 + 校验 + 可选帧尾）
 */
uint16_t UniComm::frameOverhead() const noexcept {
    uint16_t overhead = 1; // 1 字节帧头
    if (config_.variable_length) {
        overhead = static_cast<uint16_t>(overhead + 1);
    }
    overhead = static_cast<uint16_t>(overhead + checksumSize());
    if (config_.use_tail) {
        overhead = static_cast<uint16_t>(overhead + 1);
    }
    return overhead;
}

/**
 * @brief 将载荷封装为完整协议帧：[Header][可选 Len][Payload][可选 CRC8/CRC16][可选 Tail]
 */
uint16_t UniComm::pack(const uint8_t* payload,
                       uint16_t payload_len,
                       uint8_t* out_buf,
                       uint16_t out_capacity) const noexcept {
    if (out_buf == nullptr || (payload_len > 0 && payload == nullptr)) {
        return 0;
    }
    if (payload_len > kMaxPayloadSize) {
        return 0;
    }
    if (!config_.variable_length && config_.fixed_payload_len > 0 &&
        payload_len != config_.fixed_payload_len) {
        return 0;
    }
    if (config_.variable_length && payload_len > 0xFFu) {
        return 0;
    }

    const uint16_t total_len = static_cast<uint16_t>(payload_len + frameOverhead());
    if (total_len > out_capacity) {
        return 0;
    }

    // 写入帧头及可选 1 字节载荷长度
    uint16_t pos   = 0;
    out_buf[pos++] = config_.header;
    if (config_.variable_length) {
        out_buf[pos++] = static_cast<uint8_t>(payload_len & 0xFFu);
    }

    if (payload_len > 0) {
        std::memcpy(out_buf + pos, payload, payload_len);
        pos = static_cast<uint16_t>(pos + payload_len);
    }

    // 追加校验字段：CRC8 仅覆盖载荷区，CRC16 覆盖从帧头到载荷末尾的完整前缀（小端写入）
    switch (config_.checksum) {
        case ChecksumType::Crc8:
            out_buf[pos++] = alg::crc::crc8(payload, payload_len);
            break;
        case ChecksumType::Crc16: {
            const uint16_t crc = alg::crc::crc16(out_buf, pos);
            out_buf[pos++]     = static_cast<uint8_t>(crc & 0xFFu);
            out_buf[pos++]     = static_cast<uint8_t>((crc >> 8) & 0xFFu);
            break;
        }
        case ChecksumType::None:
        default:
            break;
    }

    if (config_.use_tail) {
        out_buf[pos++] = config_.tail;
    }

    return pos;
}

/**
 * @brief 在原始字节流中滑动搜索合法帧头，校验帧尾与 CRC 后提取首帧有效载荷
 */
uint16_t UniComm::unpack(const uint8_t* raw_buf,
                         uint16_t raw_len,
                         uint8_t* out_payload,
                         uint16_t out_capacity) const noexcept {
    if (raw_buf == nullptr || out_payload == nullptr) {
        return 0;
    }

    const uint16_t overhead = frameOverhead();
    if (raw_len < overhead) {
        return 0;
    }

    // 逐字节滑动窗口搜索帧头，支持跳过前导噪声字节
    for (uint16_t start = 0; start + overhead <= raw_len; ++start) {
        if (raw_buf[start] != config_.header) {
            continue;
        }

        uint16_t pos         = static_cast<uint16_t>(start + 1);
        uint16_t payload_len = config_.fixed_payload_len;
        if (config_.variable_length) {
            payload_len = raw_buf[pos++];
        }

        if (payload_len == 0 || payload_len > kMaxPayloadSize || payload_len > out_capacity) {
            continue;
        }

        const uint16_t frame_len = static_cast<uint16_t>(payload_len + overhead);
        if (static_cast<uint32_t>(start) + frame_len > raw_len) {
            continue;
        }

        const uint8_t* payload_ptr = raw_buf + pos;
        uint16_t check_pos         = static_cast<uint16_t>(pos + payload_len);

        // 若启用帧尾，先校验末字节是否匹配
        if (config_.use_tail && raw_buf[start + frame_len - 1] != config_.tail) {
            continue;
        }

        // 执行 CRC8 或 CRC16 校验，失败则继续向后滑动搜索
        bool checksum_ok = true;
        switch (config_.checksum) {
            case ChecksumType::Crc8:
                checksum_ok = (raw_buf[check_pos] == alg::crc::crc8(payload_ptr, payload_len));
                break;
            case ChecksumType::Crc16: {
                const uint16_t expected =
                    alg::crc::crc16(raw_buf + start, static_cast<uint16_t>(check_pos - start));
                const uint16_t actual = static_cast<uint16_t>(
                    raw_buf[check_pos] | (static_cast<uint16_t>(raw_buf[check_pos + 1]) << 8));
                checksum_ok = (expected == actual);
                break;
            }
            case ChecksumType::None:
            default:
                break;
        }

        if (!checksum_ok) {
            continue;
        }

        std::memcpy(out_payload, payload_ptr, payload_len);
        return payload_len;
    }

    return 0;
}

} // namespace mod
