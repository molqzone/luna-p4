#include "esp_log.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "MLX90640.hpp"
#include "csv_logger.hpp"
#include "esp_i2c.hpp"
#include "esp_timebase.hpp"
#include "libxr.hpp"
#include "ov5647_camera.hpp"
#include "sd_card_storage.hpp"

#include <cstddef>
#include <cstdint>
#include <new>

static const char* TAG = "luna_p4";

namespace
{

constexpr uint8_t kMlxAddress = 0x33;
constexpr gpio_num_t kMlxSclPin = GPIO_NUM_3;
constexpr gpio_num_t kMlxSdaPin = GPIO_NUM_2;
constexpr uint32_t kMlxProbeClockHz = 100000;
constexpr uint32_t kMlxFallbackClockHz = 50000;
constexpr uint32_t kMlxI2cTimeoutMs = 50;

LibXR::ErrorCode ReadMlxRegister16(LibXR::I2C& i2c, uint16_t reg, uint8_t* out,
                                   size_t size)
{
    LibXR::ReadOperation op;
    return i2c.MemRead(kMlxAddress, reg, LibXR::RawData(out, size), op,
                       LibXR::I2C::MemAddrLength::BYTE_16);
}

void LogMlxBusLevels()
{
    ESP_LOGI(TAG, "MLX90640 I2C1 line level: SCL(GPIO%d)=%d SDA(GPIO%d)=%d",
             static_cast<int>(kMlxSclPin),
             gpio_get_level(kMlxSclPin),
             static_cast<int>(kMlxSdaPin),
             gpio_get_level(kMlxSdaPin));
}

bool ProbeI2cAddress(LibXR::I2C& i2c, uint8_t address, LibXR::ErrorCode* out_ec = nullptr)
{
    LibXR::WriteOperation op;
    const auto ec = i2c.Write(address, LibXR::ConstRawData(nullptr, 0), op);
    if (out_ec != nullptr)
    {
        *out_ec = ec;
    }
    return ec == LibXR::ErrorCode::OK;
}

void ScanMlxI2cBus(LibXR::I2C& i2c)
{
    int found_count = 0;
    int abnormal_error_count = 0;

    for (uint8_t address = 0x03; address <= 0x77; ++address)
    {
        LibXR::ErrorCode ec = LibXR::ErrorCode::OK;
        if (ProbeI2cAddress(i2c, address, &ec))
        {
            ++found_count;
            ESP_LOGI(TAG, "I2C1 device ACK at 0x%02X%s",
                     address,
                     (address == kMlxAddress) ? " (MLX90640 expected)" : "");
            continue;
        }

        if (ec != LibXR::ErrorCode::NO_RESPONSE)
        {
            ++abnormal_error_count;
            if (abnormal_error_count <= 3)
            {
                ESP_LOGW(TAG, "I2C1 scan addr 0x%02X failed with ec=%d",
                         address,
                         static_cast<int>(ec));
            }
            if (abnormal_error_count >= 5)
            {
                ESP_LOGW(TAG, "I2C1 scan aborted after repeated bus errors");
                break;
            }
        }
    }

    if (found_count == 0)
    {
        ESP_LOGW(TAG, "I2C1 scan found no devices on SCL=GPIO%d SDA=GPIO%d",
                 static_cast<int>(kMlxSclPin),
                 static_cast<int>(kMlxSdaPin));
    }
    else if (!ProbeI2cAddress(i2c, kMlxAddress))
    {
        ESP_LOGW(TAG, "I2C1 scan found %d device(s), but not MLX90640 at 0x%02X",
                 found_count,
                 kMlxAddress);
    }
}

}  // namespace

static bool LogMlxRegister16(LibXR::I2C& i2c, uint16_t reg, const char* name)
{
    uint8_t bytes[2] = {};
    const auto ec = ReadMlxRegister16(i2c, reg, bytes, sizeof(bytes));
    if (ec == LibXR::ErrorCode::OK)
    {
        ESP_LOGI(TAG, "MLX90640 %s 0x%04X = 0x%02X%02X", name, reg, bytes[0],
                 bytes[1]);
        return true;
    }

    ESP_LOGE(TAG, "MLX90640 %s 0x%04X read failed: %d", name, reg,
             static_cast<int>(ec));
    return false;
}

static bool ProbeMlx90640(LibXR::I2C& i2c)
{
    LogMlxBusLevels();

    const bool status_ok = LogMlxRegister16(i2c, 0x8000, "status register");
    if (status_ok)
    {
        ESP_LOGI(TAG, "MLX90640 responding at 0x33");
    }

    const bool control_ok = LogMlxRegister16(i2c, 0x800D, "control register");
    const bool eeprom_ok = LogMlxRegister16(i2c, 0x2400, "EEPROM");
    const bool detected = status_ok && control_ok && eeprom_ok;
    if (detected)
    {
        return true;
    }

    ESP_LOGW(TAG, "MLX90640 probe failed at %lu Hz, retry at %lu Hz",
             static_cast<unsigned long>(kMlxProbeClockHz),
             static_cast<unsigned long>(kMlxFallbackClockHz));
    const auto clock_ec = i2c.SetConfig({kMlxFallbackClockHz});
    if (clock_ec != LibXR::ErrorCode::OK)
    {
        ESP_LOGW(TAG, "MLX90640 fallback clock config failed: %d",
                 static_cast<int>(clock_ec));
    }
    vTaskDelay(pdMS_TO_TICKS(5));
    LogMlxBusLevels();

    uint8_t bytes[2] = {};
    const auto retry_ec = ReadMlxRegister16(i2c, 0x8000, bytes, sizeof(bytes));
    if (retry_ec == LibXR::ErrorCode::OK)
    {
        ESP_LOGI(TAG, "MLX90640 responded after fallback: status 0x8000 = 0x%02X%02X",
                 bytes[0],
                 bytes[1]);
        return LogMlxRegister16(i2c, 0x800D, "control register") &&
               LogMlxRegister16(i2c, 0x2400, "EEPROM");
    }

    ESP_LOGW(TAG, "MLX90640 fallback read still failed: %d", static_cast<int>(retry_ec));
    ScanMlxI2cBus(i2c);
    return false;
}

extern "C" void app_main(void)
{
    static LibXR::ESP32Timebase timebase;
    LibXR::PlatformInit();

    static LibXR::ESP32I2C i2c1(I2C_NUM_1, /*scl*/ kMlxSclPin, /*sda*/ kMlxSdaPin,
                                kMlxProbeClockHz, true, kMlxI2cTimeoutMs, UINT32_MAX);
    const bool mlx90640_present = ProbeMlx90640(i2c1);
    static SdCardStorage sd_card;
    (void)sd_card;

    static LibXR::ApplicationManager app_manager;
    static Ov5647Camera ov5647(app_manager);
    (void)ov5647;

    static LibXR::HardwareContainer hw(
        LibXR::Entry<LibXR::I2C>{i2c1, {"i2c1"}}
    );

    if (mlx90640_present)
    {
        alignas(MLX90640) static std::byte mlx90640_storage[sizeof(MLX90640)];
        auto* mlx90640 = new (mlx90640_storage) MLX90640(
            hw,
            app_manager,
            MLX90640::RefreshRate::HZ_8,
            0.95f,
            8.0f,
            true,
            "mlx90640_temperature",
            "mlx90640_image",
            "mlx90640_stats",
            "i2c1",
            kMlxAddress
        );
        (void)mlx90640;
        ESP_LOGI(TAG, "MLX90640 test app started: I2C1 SCL=GPIO%d SDA=GPIO%d",
                 static_cast<int>(kMlxSclPin),
                 static_cast<int>(kMlxSdaPin));
    }
    else
    {
        ESP_LOGW(TAG, "MLX90640 not detected on I2C1 SCL=GPIO%d SDA=GPIO%d, skip module",
                 static_cast<int>(kMlxSclPin),
                 static_cast<int>(kMlxSdaPin));
    }

    ESP_LOGI(TAG, "OV5647 uses SCCB I2C0 SCL=GPIO8 SDA=GPIO7");

    static CsvLogger csv_logger(app_manager, sd_card, ov5647);
    (void)csv_logger;

    while (true)
    {
        app_manager.MonitorAll();
        static uint32_t heartbeat = 0;
        if ((heartbeat++ % 100U) == 0U)
        {
            ESP_LOGI(TAG, "app heartbeat");
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
