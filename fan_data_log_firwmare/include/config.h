#pragma once
#include <stdint.h>

namespace cfg
{

    // Every PLACEHOLDER below is 0 and must be set before the firmware can work.
    // The planned value, where one exists, is in the comment.
    constexpr int PIN_ONEWIRE   = GPIO_NUM_14;          // PLACEHOLDER: DS18B20 bus (planned: GPIO14)
    constexpr int PIN_I2C_SDA   = GPIO_NUM_21;          // PLACEHOLDER: ADXL345 SDA (planned: GPIO21)
    constexpr int PIN_I2C_SCL   = GPIO_NUM_22;          // PLACEHOLDER: ADXL345 SCL (planned: GPIO22)
    constexpr int PIN_ADXL_INT1 = GPIO_NUM_27;        // PLACEHOLDER: ADXL345 INT1 (GPIO not chosen yet)
    constexpr int PIN_TACH      = GPIO_NUM_26;             // PLACEHOLDER: fan tach (planned: GPIO27)
    constexpr uint8_t ADXL_I2C_ADDR = 0x53;    // I2C address (planned: 0x53)
    constexpr uint8_t ROM_AMBIENT[8] = {0x28, 0x4B, 0x36, 0x58, 0x11, 0x00, 0x00, 0xAE}; // DS18B20 ROM address, ambient
    constexpr uint8_t ROM_MOTOR[8] = {0x28, 0xFE, 0xC7, 0x58, 0x11, 0x00, 0x00, 0x29};   // DS18B20 ROM address, fan motor

    constexpr uint32_t BAUD = 460800;
    constexpr uint32_t TACH_WINDOW_MS = 1000;
    constexpr uint32_t TEMP_PERIOD_MS = 1000;

} // namespace cfg
