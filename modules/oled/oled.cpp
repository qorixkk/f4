#include "oled.hpp"
#include "oledfont.hpp"

#include <cstdarg>
#include <cstdio>

namespace mod {

void Oled::writeCommand(uint8_t cmd)
{
    uint8_t frame[2] = {kControlCmd, cmd};
    i2c_.transmit(frame, sizeof(frame), bsp::I2cDevice::SeqMode::Release);
}

void Oled::writeData(uint8_t data)
{
    uint8_t frame[2] = {kControlData, data};
    i2c_.transmit(frame, sizeof(frame), bsp::I2cDevice::SeqMode::Release);
}

bool Oled::init(const Config& config)
{
    if (config.i2c_handle == nullptr) {
        return false;
    }

    bsp::I2cDevice::Config i2c_cfg{};
    i2c_cfg.handle      = config.i2c_handle;
    i2c_cfg.dev_address = config.dev_address;
    i2c_cfg.work_mode   = config.work_mode;
    i2c_cfg.owner       = this;
    i2c_.init(i2c_cfg);

    static constexpr uint8_t kInitCmds[] = {
        0xAE, // display off
        0x20, // set memory addressing mode
        0x10, // page addressing mode
        0xB0, // set page start address (0-7)
        0xC8, // set COM output scan direction
        0x00, // set low column address
        0x10, // set high column address
        0x40, // set start line address
        0x81, // set contrast control register
        0xFF, // brightness 0x00~0xFF
        0xA1, // set segment re-map 0 to 127
        0xA6, // set normal display
        0xA8, // set multiplex ratio (1 to 64)
        0x3F,
        0xA4, // output follows RAM content
        0xD3, // set display offset
        0x00, // no offset
        0xD5, // set display clock divide ratio / oscillator frequency
        0xF0, // divide ratio
        0xD9, // set pre-charge period
        0x22,
        0xDA, // set COM pins hardware configuration
        0x12,
        0xDB, // set VCOMH
        0x20, // 0.77xVcc
        0x8D, // set DC-DC enable
        0x14,
        0xAF, // turn on OLED panel
    };

    for (uint8_t cmd : kInitCmds) {
        writeCommand(cmd);
    }

    operateGram(Pen::Clear);
    initialized_ = true;
    return true;
}

void Oled::displayOn()
{
    if (!initialized_) {
        return;
    }
    writeCommand(0x8D);
    writeCommand(0x14);
    writeCommand(0xAF);
}

void Oled::displayOff()
{
    if (!initialized_) {
        return;
    }
    writeCommand(0x8D);
    writeCommand(0x10);
    writeCommand(0xAE);
}

void Oled::operateGram(Pen pen)
{
    for (uint8_t x = 0; x < kWidth; ++x) {
        for (uint8_t page = 0; page < kPages; ++page) {
            switch (pen) {
            case Pen::Write:
                gram_[x][page] = 0xFF;
                break;
            case Pen::Clear:
                gram_[x][page] = 0x00;
                break;
            case Pen::Inversion:
                gram_[x][page] = static_cast<uint8_t>(~gram_[x][page]);
                break;
            }
        }
    }
}

void Oled::setPos(uint8_t x, uint8_t y)
{
    writeCommand(static_cast<uint8_t>(0xB0U + (y & 0x07U)));
    writeCommand(static_cast<uint8_t>(((x & 0xF0U) >> 4U) | 0x10U));
    writeCommand(static_cast<uint8_t>(x & 0x0FU));
}

void Oled::drawPoint(int16_t x, int16_t y, Pen pen)
{
    if (x < 0 || x >= static_cast<int16_t>(kWidth) ||
        y < 0 || y >= static_cast<int16_t>(kHeight)) {
        return;
    }

    const uint8_t page = static_cast<uint8_t>(y / 8);
    const uint8_t bit  = static_cast<uint8_t>(1U << (y % 8));

    switch (pen) {
    case Pen::Write:
        gram_[static_cast<uint8_t>(x)][page] |= bit;
        break;
    case Pen::Inversion:
        gram_[static_cast<uint8_t>(x)][page] ^= bit;
        break;
    case Pen::Clear:
        gram_[static_cast<uint8_t>(x)][page] &= static_cast<uint8_t>(~bit);
        break;
    }
}

void Oled::drawLine(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, Pen pen)
{
    int16_t x        = x1;
    int16_t y        = y1;
    const int16_t dx = (x2 >= x1) ? static_cast<int16_t>(x2 - x1) : static_cast<int16_t>(x1 - x2);
    const int16_t dy = (y2 >= y1) ? static_cast<int16_t>(y2 - y1) : static_cast<int16_t>(y1 - y2);
    const int16_t sx = (x1 <= x2) ? 1 : -1;
    const int16_t sy = (y1 <= y2) ? 1 : -1;
    int16_t err      = dx - dy;

    while (true) {
        drawPoint(x, y, pen);
        if (x == static_cast<int16_t>(x2) && y == static_cast<int16_t>(y2)) {
            break;
        }
        const int16_t e2 = static_cast<int16_t>(err * 2);
        if (e2 > -dy) {
            err = static_cast<int16_t>(err - dy);
            x   = static_cast<int16_t>(x + sx);
        }
        if (e2 < dx) {
            err = static_cast<int16_t>(err + dx);
            y   = static_cast<int16_t>(y + sy);
        }
    }
}

void Oled::showChar(uint8_t row, uint8_t col, char chr)
{
    if (chr < ' ' || chr > '~') {
        return;
    }

    int16_t x        = static_cast<int16_t>(col * kCharWidth);
    int16_t y        = static_cast<int16_t>(row * kCharHeight);
    const int16_t y0 = y;
    const auto idx   = static_cast<std::size_t>(chr - ' ');

    for (uint8_t t = 0; t < kCharHeight; ++t) {
        uint8_t temp = oled_font::kAsc2_1206[idx][t];
        for (uint8_t bit = 0; bit < 8; ++bit) {
            drawPoint(x, y, (temp & 0x80U) != 0U ? Pen::Write : Pen::Clear);
            temp = static_cast<uint8_t>(temp << 1U);
            ++y;
            if ((y - y0) == static_cast<int16_t>(kCharHeight)) {
                y = y0;
                ++x;
                break;
            }
        }
    }
}

void Oled::showString(uint8_t row, uint8_t col, const char* str)
{
    if (str == nullptr) {
        return;
    }

    while (*str != '\0') {
        showChar(row, col, *str++);
        ++col;
        if (col >= kMaxCols) {
            col = 0;
            ++row;
        }
    }
}

void Oled::printf(uint8_t row, uint8_t col, const char* fmt, ...)
{
    if (fmt == nullptr || row >= kMaxRows || col >= kMaxCols) {
        return;
    }

    char buf[128]{};
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    const uint8_t remain = static_cast<uint8_t>(kMaxCols - col);
    buf[remain]          = '\0';
    showString(row, col, buf);
}

void Oled::refreshGram()
{
    if (!initialized_) {
        return;
    }

    uint8_t page_frame[kWidth + 1];
    page_frame[0] = kControlData;

    for (uint8_t page = 0; page < kPages; ++page) {
        setPos(0, page);
        for (uint8_t x = 0; x < kWidth; ++x) {
            page_frame[x + 1] = gram_[x][page];
        }
        i2c_.transmit(page_frame, static_cast<uint16_t>(sizeof(page_frame)), bsp::I2cDevice::SeqMode::Release);
    }
}

void Oled::showLogo()
{
    operateGram(Pen::Clear);

    for (uint8_t y = 0; y < kHeight; y = static_cast<uint8_t>(y + 8)) {
        const uint8_t page = static_cast<uint8_t>(y / 8);
        for (uint8_t x = 0; x < kWidth; ++x) {
            uint8_t temp = oled_font::kLogoBmp[x][page];
            for (uint8_t bit = 0; bit < 8; ++bit) {
                drawPoint(x, static_cast<int16_t>(y + bit),
                          (temp & 0x80U) != 0U ? Pen::Write : Pen::Clear);
                temp = static_cast<uint8_t>(temp << 1U);
            }
        }
    }

    refreshGram();
}

} // namespace mod
