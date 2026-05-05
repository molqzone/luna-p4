#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"

#include "MLX90640.hpp"
#include "libxr.hpp"

#include <array>
#include <cstdint>
#include <cstring>
#include <vector>

static const char* TAG = "luna_p4";

namespace
{

class EspIdfI2CAdapter final : public LibXR::I2C
{
 public:
    EspIdfI2CAdapter(i2c_port_num_t port, gpio_num_t scl_pin, gpio_num_t sda_pin,
                     uint32_t clock_hz = 400000, uint32_t timeout_ms = 100)
        : clock_hz_(clock_hz), timeout_ms_(timeout_ms)
    {
        i2c_master_bus_config_t bus_cfg = {};
        bus_cfg.i2c_port = port;
        bus_cfg.scl_io_num = scl_pin;
        bus_cfg.sda_io_num = sda_pin;
        bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
        bus_cfg.glitch_ignore_cnt = 7;
        bus_cfg.intr_priority = 0;
        bus_cfg.trans_queue_depth = 1;
        bus_cfg.flags.enable_internal_pullup = 1;
        bus_cfg.flags.allow_pd = 0;

        const esp_err_t err = i2c_new_master_bus(&bus_cfg, &bus_handle_);
        if (err != ESP_OK)
        {
            ESP_LOGE(TAG, "i2c_new_master_bus failed: %s", esp_err_to_name(err));
        }
    }

    ~EspIdfI2CAdapter()
    {
        ResetDevices();
        if (bus_handle_ != nullptr)
        {
            const esp_err_t err = i2c_del_master_bus(bus_handle_);
            if (err != ESP_OK)
            {
                ESP_LOGW(TAG, "i2c_del_master_bus failed: %s", esp_err_to_name(err));
            }
            bus_handle_ = nullptr;
        }
    }

    LibXR::ErrorCode Read(uint16_t slave_addr, LibXR::RawData read_data, LibXR::ReadOperation&,
                          bool = false) override
    {
        i2c_master_dev_handle_t dev = nullptr;
        const auto ec = GetOrCreateDevice(slave_addr, &dev);
        if (ec != LibXR::ErrorCode::OK)
        {
            return ec;
        }
        const esp_err_t err =
            i2c_master_receive(dev, static_cast<uint8_t*>(read_data.addr_), read_data.size_,
                               static_cast<int>(timeout_ms_));
        return MapEspErr(err);
    }

    LibXR::ErrorCode Write(uint16_t slave_addr, LibXR::ConstRawData write_data,
                           LibXR::WriteOperation&, bool = false) override
    {
        i2c_master_dev_handle_t dev = nullptr;
        const auto ec = GetOrCreateDevice(slave_addr, &dev);
        if (ec != LibXR::ErrorCode::OK)
        {
            return ec;
        }
        const esp_err_t err =
            i2c_master_transmit(dev, static_cast<const uint8_t*>(write_data.addr_),
                                write_data.size_, static_cast<int>(timeout_ms_));
        return MapEspErr(err);
    }

    LibXR::ErrorCode SetConfig(Configuration config) override
    {
        if (config.clock_speed == 0U)
        {
            return LibXR::ErrorCode::ARG_ERR;
        }
        clock_hz_ = config.clock_speed;
        ResetDevices();
        return LibXR::ErrorCode::OK;
    }

    LibXR::ErrorCode MemRead(uint16_t slave_addr, uint16_t mem_addr, LibXR::RawData read_data,
                             LibXR::ReadOperation&,
                             MemAddrLength mem_addr_size = MemAddrLength::BYTE_8,
                             bool = false) override
    {
        i2c_master_dev_handle_t dev = nullptr;
        const auto ec = GetOrCreateDevice(slave_addr, &dev);
        if (ec != LibXR::ErrorCode::OK)
        {
            return ec;
        }

        uint8_t reg_buf[2];
        size_t reg_len = 1;
        reg_buf[0] = static_cast<uint8_t>(mem_addr & 0xFFU);
        if (mem_addr_size == MemAddrLength::BYTE_16)
        {
            reg_buf[0] = static_cast<uint8_t>((mem_addr >> 8U) & 0xFFU);
            reg_buf[1] = static_cast<uint8_t>(mem_addr & 0xFFU);
            reg_len = 2;
        }

        const esp_err_t err = i2c_master_transmit_receive(
            dev, reg_buf, reg_len, static_cast<uint8_t*>(read_data.addr_), read_data.size_,
            static_cast<int>(timeout_ms_));
        return MapEspErr(err);
    }

    LibXR::ErrorCode MemWrite(uint16_t slave_addr, uint16_t mem_addr,
                              LibXR::ConstRawData write_data, LibXR::WriteOperation&,
                              MemAddrLength mem_addr_size = MemAddrLength::BYTE_8,
                              bool = false) override
    {
        i2c_master_dev_handle_t dev = nullptr;
        const auto ec = GetOrCreateDevice(slave_addr, &dev);
        if (ec != LibXR::ErrorCode::OK)
        {
            return ec;
        }

        const size_t reg_len = (mem_addr_size == MemAddrLength::BYTE_16) ? 2U : 1U;
        std::vector<uint8_t> tx(reg_len + write_data.size_);
        if (mem_addr_size == MemAddrLength::BYTE_16)
        {
            tx[0] = static_cast<uint8_t>((mem_addr >> 8U) & 0xFFU);
            tx[1] = static_cast<uint8_t>(mem_addr & 0xFFU);
        }
        else
        {
            tx[0] = static_cast<uint8_t>(mem_addr & 0xFFU);
        }

        if (write_data.size_ > 0)
        {
            std::memcpy(tx.data() + reg_len, write_data.addr_, write_data.size_);
        }

        const esp_err_t err =
            i2c_master_transmit(dev, tx.data(), tx.size(), static_cast<int>(timeout_ms_));
        return MapEspErr(err);
    }

 private:
    struct DeviceSlot
    {
        i2c_master_dev_handle_t handle = nullptr;
        uint32_t speed_hz = 0;
    };

    static LibXR::ErrorCode MapEspErr(esp_err_t err)
    {
        switch (err)
        {
            case ESP_OK:
                return LibXR::ErrorCode::OK;
            case ESP_ERR_INVALID_ARG:
                return LibXR::ErrorCode::ARG_ERR;
            case ESP_ERR_INVALID_RESPONSE:
                return LibXR::ErrorCode::NO_RESPONSE;
            case ESP_ERR_NOT_FOUND:
                return LibXR::ErrorCode::NOT_FOUND;
            case ESP_ERR_TIMEOUT:
                return LibXR::ErrorCode::TIMEOUT;
            case ESP_ERR_NO_MEM:
                return LibXR::ErrorCode::NO_MEM;
            default:
                return LibXR::ErrorCode::FAILED;
        }
    }

    void ResetDevices()
    {
        if (bus_handle_ == nullptr)
        {
            return;
        }
        for (auto& slot : devices_)
        {
            if (slot.handle != nullptr)
            {
                const esp_err_t err = i2c_master_bus_rm_device(slot.handle);
                if (err != ESP_OK)
                {
                    ESP_LOGW(TAG, "i2c_master_bus_rm_device failed: %s",
                             esp_err_to_name(err));
                }
                slot.handle = nullptr;
                slot.speed_hz = 0;
            }
        }
    }

    LibXR::ErrorCode GetOrCreateDevice(uint16_t addr, i2c_master_dev_handle_t* out)
    {
        if (out == nullptr)
        {
            return LibXR::ErrorCode::ARG_ERR;
        }
        if (bus_handle_ == nullptr)
        {
            return LibXR::ErrorCode::INIT_ERR;
        }
        if (addr > 0x7FU)
        {
            return LibXR::ErrorCode::ARG_ERR;
        }

        DeviceSlot& slot = devices_[addr];
        if (slot.handle != nullptr && slot.speed_hz == clock_hz_)
        {
            *out = slot.handle;
            return LibXR::ErrorCode::OK;
        }

        if (slot.handle != nullptr)
        {
            const esp_err_t rm_err = i2c_master_bus_rm_device(slot.handle);
            if (rm_err != ESP_OK)
            {
                return MapEspErr(rm_err);
            }
            slot.handle = nullptr;
            slot.speed_hz = 0;
        }

        i2c_device_config_t dev_cfg = {};
        dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        dev_cfg.device_address = static_cast<uint16_t>(addr);
        dev_cfg.scl_speed_hz = clock_hz_;
        dev_cfg.scl_wait_us = 0;
        dev_cfg.flags.disable_ack_check = 0;

        const esp_err_t add_err = i2c_master_bus_add_device(bus_handle_, &dev_cfg, &slot.handle);
        if (add_err != ESP_OK)
        {
            return MapEspErr(add_err);
        }

        slot.speed_hz = clock_hz_;
        *out = slot.handle;
        return LibXR::ErrorCode::OK;
    }

    i2c_master_bus_handle_t bus_handle_ = nullptr;
    std::array<DeviceSlot, 128> devices_ = {};
    uint32_t clock_hz_ = 400000;
    uint32_t timeout_ms_ = 100;
};

}  // namespace

extern "C" void app_main(void)
{
    static EspIdfI2CAdapter i2c1(I2C_NUM_1, /*scl*/ GPIO_NUM_8, /*sda*/ GPIO_NUM_7, 400000);
    static LibXR::ApplicationManager app_manager;
    static LibXR::HardwareContainer hw(
        LibXR::Entry<LibXR::I2C>{i2c1, {"i2c1"}}
    );

    static MLX90640 mlx90640(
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
        0x33
    );

    ESP_LOGI(TAG, "MLX90640 test app started: I2C1 SCL=GPIO8 SDA=GPIO7");

    while (true)
    {
        app_manager.MonitorAll();
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
