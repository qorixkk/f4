/**
 * @file oled.cpp
 * @brief SSD1306 I2C OLED 显示屏驱动实现，提供显存绘图、字符/格式化文本输出与整屏刷新
 */
#include "oled.hpp"
#include "oledfont.hpp"

#include <cstdarg>
#include <cstdio>

namespace mod {

/**
 * @brief 通过 I2C 向 OLED 写入单字节控制命令
 */
void Oled::writeCommand(uint8_t cmd)
{
    uint8_t frame[2] = {kControlCmd, cmd};
    i2c_.transmit(frame, sizeof(frame), bsp::I2cDevice::SeqMode::Release);
}

/**
 * @brief 通过 I2C 向 OLED 写入单字节显存数据
 */
void Oled::writeData(uint8_t data)
{
    uint8_t frame[2] = {kControlData, data};
    i2c_.transmit(frame, sizeof(frame), bsp::I2cDevice::SeqMode::Release);
}

/**
 * @brief 初始化 I2C 设备并下发 SSD1306 上电配置序列，随后清空显存
 */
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

    // SSD1306 128x64 页寻址模式初始化指令序列
    static constexpr uint8_t kInitCmds[] = {
        0xAE, // 关闭显示
        0x20, // 设置内存寻址模式
        0x10, // 页寻址模式
        0xB0, // 设置起始页地址（0~7）
        0xC8, // 设置 COM 输出扫描方向
        0x00, // 设置列地址低 4 位
        0x10, // 设置列地址高 4 位
        0x40, // 设置显示起始行
        0x81, // 设置对比度控制寄存器
        0xFF, // 亮度值 0x00~0xFF
        0xA1, // 设置段重映射（0~127）
        0xA6, // 设置正常显示（非反显）
        0xA8, // 设置多路复用比（1~64）
        0x3F,
        0xA4, // 输出跟随显存 RAM 内容
        0xD3, // 设置显示偏移
        0x00, // 无偏移
        0xD5, // 设置显示时钟分频比与振荡器频率
        0xF0, // 分频比
        0xD9, // 设置预充电周期
        0x22,
        0xDA, // 设置 COM 引脚硬件配置
        0x12,
        0xDB, // 设置 VCOMH 电压倍率
        0x20, // 0.77xVcc
        0x8D, // 设置内部电荷泵使能
        0x14,
        0xAF, // 开启 OLED 面板显示
    };

    for (uint8_t cmd : kInitCmds) {
        writeCommand(cmd);
    }

    operateGram(Pen::Clear);
    initialized_ = true;
    return true;
}

/**
 * @brief 使能电荷泵并开启 OLED 显示
 */
void Oled::displayOn()
{
    if (!initialized_) {
        return;
    }
    writeCommand(0x8D);
    writeCommand(0x14);
    writeCommand(0xAF);
}

/**
 * @brief 关闭电荷泵并熄灭 OLED 显示
 */
void Oled::displayOff()
{
    if (!initialized_) {
        return;
    }
    writeCommand(0x8D);
    writeCommand(0x10);
    writeCommand(0xAE);
}

/**
 * @brief 对本地全屏显存执行整体填充、清零或反色操作
 */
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

/**
 * @brief 设置 SSD1306 页地址（y: 0~7）与列地址（x: 0~127）
 */
void Oled::setPos(uint8_t x, uint8_t y)
{
    writeCommand(static_cast<uint8_t>(0xB0U + (y & 0x07U)));
    writeCommand(static_cast<uint8_t>(((x & 0xF0U) >> 4U) | 0x10U));
    writeCommand(static_cast<uint8_t>(x & 0x0FU));
}

/**
 * @brief 在本地显存中绘制单个像素点
 */
void Oled::drawPoint(int16_t x, int16_t y, Pen pen)
{
    if (x < 0 || x >= static_cast<int16_t>(kWidth) ||
        y < 0 || y >= static_cast<int16_t>(kHeight)) {
        return;
    }

    // 纵向每 8 行映射为一页，页内 bit0~bit7 对应从上到下 8 个像素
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

/**
 * @brief 使用 Bresenham 算法在本地显存中绘制直线
 */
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

/**
 * @brief 在指定字符网格位置（row, col）渲染单个 12x6 ASCII 字符至显存
 */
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

/**
 * @brief 在指定字符网格位置起输出以 '\0' 结尾的字符串（超出列宽自动换行）
 */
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

/**
 * @brief 在指定行/列格式化打印字符串（截断至当前行剩余列宽）
 */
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

/**
 * @brief 按页将本地显存（128x8 字节）通过 I2C 批量刷新至 OLED 屏幕
 */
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

/**
 * @brief 在屏幕上绘制内置开机 Logo 位图并立即刷新
 */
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
