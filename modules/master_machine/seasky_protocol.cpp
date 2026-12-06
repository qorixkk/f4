#include "seasky_protocol.hpp"

#include "crc16.hpp"
#include "crc8.hpp"

#include <cstddef>
#include <cstring>

namespace mod {

uint8_t SeaskyProtocol::calcCrc8(const uint8_t* data, uint16_t len) {
    return alg::crc::crc8(data, len);
}

bool SeaskyProtocol::verifyCrc8(const uint8_t* data, uint16_t len) {
    if (data == nullptr || len <= 2) {
        return false;
    }
    const uint8_t expected = alg::crc::crc8(data, static_cast<uint16_t>(len - 1));
    return expected == data[len - 1];
}

uint16_t SeaskyProtocol::calcCrc16(const uint8_t* data, uint16_t len) {
    return alg::crc::crc16(data, len);
}

bool SeaskyProtocol::verifyCrc16(const uint8_t* data, uint16_t len) {
    if (data == nullptr || len <= 2) {
        return false;
    }
    const uint16_t expected = alg::crc::crc16(data, static_cast<uint16_t>(len - 2));
    return ((expected & 0xFFu) == data[len - 2]) &&
           (((expected >> 8) & 0xFFu) == data[len - 1]);
}

bool SeaskyProtocol::checkHeader(Frame& frame, const uint8_t* rx_buf) {
    if (rx_buf == nullptr || rx_buf[0] != kSof) {
        return false;
    }
    frame.header.sof = rx_buf[0];
    if (!verifyCrc8(rx_buf, 4)) {
        return false;
    }
    frame.header.data_length = static_cast<uint16_t>((static_cast<uint16_t>(rx_buf[2]) << 8) | rx_buf[1]);
    frame.header.crc_check   = rx_buf[3];
    frame.cmd_id             = static_cast<uint16_t>((static_cast<uint16_t>(rx_buf[5]) << 8) | rx_buf[4]);
    return true;
}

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

    const uint16_t data_len = static_cast<uint16_t>(static_cast<uint16_t>(float_length) * 4u + 2u);

    // Header
    tx_buf[0] = kSof;
    tx_buf[1] = static_cast<uint8_t>(data_len & 0xFFu);
    tx_buf[2] = static_cast<uint8_t>((data_len >> 8) & 0xFFu);
    tx_buf[3] = alg::crc::crc8(tx_buf, 3);

    // Command ID
    tx_buf[4] = static_cast<uint8_t>(send_id & 0xFFu);
    tx_buf[5] = static_cast<uint8_t>((send_id >> 8) & 0xFFu);

    // 16-bit flags register
    tx_buf[6] = static_cast<uint8_t>(flags_register & 0xFFu);
    tx_buf[7] = static_cast<uint8_t>((flags_register >> 8) & 0xFFu);

    // Float payload
    if (float_length > 0) {
        std::memcpy(tx_buf + 8, tx_data, static_cast<std::size_t>(float_length) * sizeof(float));
    }

    // Whole-frame CRC16
    const uint16_t crc16      = alg::crc::crc16(tx_buf, static_cast<uint16_t>(data_len + 6u));
    tx_buf[data_len + 6u]     = static_cast<uint8_t>(crc16 & 0xFFu);
    tx_buf[data_len + 7u]     = static_cast<uint8_t>((crc16 >> 8) & 0xFFu);
    const uint16_t total_len  = static_cast<uint16_t>(data_len + kOffsetBytes);

    if (tx_buf_len != nullptr) {
        *tx_buf_len = total_len;
    }
    return total_len;
}

uint16_t SeaskyProtocol::parseRecvData(const uint8_t* rx_buf,
                                       uint16_t& flags_register,
                                       uint8_t* rx_data,
                                       uint16_t max_rx_len) {
    if (rx_buf == nullptr || rx_data == nullptr) {
        return 0;
    }

    Frame frame{};
    if (!checkHeader(frame, rx_buf)) {
        return 0;
    }

    if (frame.header.data_length < 2) {
        return 0;
    }

    const uint16_t total_len   = static_cast<uint16_t>(kOffsetBytes + frame.header.data_length);
    const uint16_t payload_len = static_cast<uint16_t>(frame.header.data_length - 2u);
    if (max_rx_len > 0 && payload_len > max_rx_len) {
        return 0;
    }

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
