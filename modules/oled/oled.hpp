#pragma once

#include "bsp_iic.hpp"

#include <array>
#include <cstdint>

namespace mod {

/**
 * @brief SSD1306 128x64 I2C OLED display driver using bsp::I2cDevice.
 */
class Oled {
public:
    static constexpr uint8_t kDefaultI2cAddress = 0x3C; // 7-bit address (0x78 >> 1)
    static constexpr uint8_t kWidth             = 128;
    static constexpr uint8_t kHeight            = 64;
    static constexpr uint8_t kPages             = kHeight / 8;
    static constexpr uint8_t kCharWidth         = 6;
    static constexpr uint8_t kCharHeight        = 12;
    static constexpr uint8_t kMaxCols           = 21; // 0..20
    static constexpr uint8_t kMaxRows           = 5;  // 0..4

    enum class Pen : uint8_t {
        Clear     = 0x00,
        Write     = 0x01,
        Inversion = 0x02,
    };

    struct Config {
        I2C_HandleTypeDef* i2c_handle      = nullptr;
        uint8_t dev_address                = kDefaultI2cAddress; // 7-bit I2C address
        bsp::I2cDevice::WorkMode work_mode = bsp::I2cDevice::WorkMode::Block;
    };

    Oled()  = default;
    ~Oled() = default;

    Oled(const Oled&)            = delete;
    Oled& operator=(const Oled&) = delete;
    Oled(Oled&&)                 = delete;
    Oled& operator=(Oled&&)      = delete;

    /**
     * @brief Initialize I2C device and configure the SSD1306 panel.
     */
    bool init(const Config& config);

    /** @brief Turn OLED display on. */
    void displayOn();

    /** @brief Turn OLED display off. */
    void displayOff();

    /**
     * @brief Fill, clear, or invert the entire local GRAM buffer.
     */
    void operateGram(Pen pen);

    /** @brief Clear the local GRAM buffer (does not flush until refreshGram()). */
    void clear() { operateGram(Pen::Clear); }

    /**
     * @brief Set SSD1306 page and column cursor position.
     * @param x Column [0, 127]
     * @param y Page [0, 7]
     */
    void setPos(uint8_t x, uint8_t y);

    /**
     * @brief Draw a single pixel in the local GRAM buffer.
     */
    void drawPoint(int16_t x, int16_t y, Pen pen);

    /**
     * @brief Draw a line between (x1, y1) and (x2, y2) using Bresenham's algorithm.
     */
    void drawLine(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, Pen pen);

    /**
     * @brief Render a single 6x12 ASCII character into GRAM at text (row, col).
     */
    void showChar(uint8_t row, uint8_t col, char chr);

    /**
     * @brief Render a null-terminated string into GRAM starting at text (row, col).
     */
    void showString(uint8_t row, uint8_t col, const char* str);

    /**
     * @brief Format and render text into GRAM at (row, col) (0 <= row <= 4, 0 <= col <= 20).
     */
    void printf(uint8_t row, uint8_t col, const char* fmt, ...);

    /**
     * @brief Flush the entire 128x8 local GRAM buffer to the OLED panel over I2C.
     */
    void refreshGram();

    /**
     * @brief Draw the RoboMaster logo into GRAM and refresh the display.
     */
    void showLogo();

    [[nodiscard]] bool isInitialized() const noexcept { return initialized_; }

private:
    static constexpr uint8_t kControlCmd  = 0x00;
    static constexpr uint8_t kControlData = 0x40;

    void writeCommand(uint8_t cmd);
    void writeData(uint8_t data);

    bsp::I2cDevice i2c_{};
    std::array<std::array<uint8_t, kPages>, kWidth> gram_{};
    bool initialized_ = false;
};

} // namespace mod
