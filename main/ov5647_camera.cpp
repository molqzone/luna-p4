#include "ov5647_camera.hpp"

#include "driver/i2c_master.h"
#include "esp_cam_ctlr.h"
#include "esp_cam_ctlr_csi.h"
#include "esp_cam_sensor.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_ldo_regulator.h"
#include "esp_log.h"
#include "esp_private/esp_cache_private.h"
#include "esp_sccb_intf.h"
#include "driver/isp.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "ov5647.h"

extern "C" {
#include "esp_sccb_i2c.h"
}

#include <algorithm>
#include <cinttypes>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace
{

static const char* TAG = "ov5647_camera";

constexpr int kMipiLdoChannel = 3;
constexpr int kMipiLdoVoltageMv = 2500;
constexpr i2c_port_num_t kSccbI2cPort = I2C_NUM_0;
constexpr gpio_num_t kSccbScl = GPIO_NUM_8;
constexpr gpio_num_t kSccbSda = GPIO_NUM_7;
constexpr uint32_t kSccbClockHz = 100 * 1000;
constexpr const char* kTargetFormat = "MIPI_2lane_24Minput_RAW8_800x640_50fps";
constexpr int kExpectedLaneBitRateMbps = 200;
constexpr uint32_t kFnv1aOffset = 2166136261U;
constexpr uint32_t kFnv1aPrime = 16777619U;

bool CheckEsp(esp_err_t err, const char* what)
{
    if (err == ESP_OK)
    {
        return true;
    }

    ESP_LOGE(TAG, "%s failed: %s", what, esp_err_to_name(err));
    return false;
}

bool ReadSensorReg(esp_cam_sensor_device_t* sensor, uint16_t reg, uint8_t* value)
{
    if (sensor == nullptr || value == nullptr)
    {
        return false;
    }

    esp_cam_sensor_reg_val_t reg_val = {};
    reg_val.regaddr = reg;
    const esp_err_t err = esp_cam_sensor_ioctl(sensor, ESP_CAM_SENSOR_IOC_G_REG, &reg_val);
    if (err != ESP_OK)
    {
        ESP_LOGW(TAG, "OV5647 reg 0x%04X read failed: %s", reg, esp_err_to_name(err));
        return false;
    }

    *value = static_cast<uint8_t>(reg_val.value & 0xFFU);
    return true;
}

void LogSensorReg(esp_cam_sensor_device_t* sensor, uint16_t reg, const char* name)
{
    uint8_t value = 0;
    if (ReadSensorReg(sensor, reg, &value))
    {
        ESP_LOGI(TAG, "OV5647 %s 0x%04X = 0x%02X", name, reg, value);
    }
}

void LogSensorState(esp_cam_sensor_device_t* sensor, const char* phase)
{
    ESP_LOGI(TAG, "OV5647 sensor state: %s", phase);
    LogSensorReg(sensor, 0x0100, "stream");
    LogSensorReg(sensor, 0x4800, "mipi_ctrl00");
    LogSensorReg(sensor, 0x3034, "raw_mode");
    LogSensorReg(sensor, 0x3035, "sysclk_div");
    LogSensorReg(sensor, 0x3036, "pll_multiplier");
    LogSensorReg(sensor, 0x4837, "mipi_pclk_period");
    LogSensorReg(sensor, 0x3808, "width_hi");
    LogSensorReg(sensor, 0x3809, "width_lo");
    LogSensorReg(sensor, 0x380A, "height_hi");
    LogSensorReg(sensor, 0x380B, "height_lo");
}

size_t Raw8FrameSizeBytes(const esp_cam_sensor_format_t& format)
{
    if (format.format != ESP_CAM_SENSOR_PIXFORMAT_RAW8)
    {
        ESP_LOGE(TAG, "unsupported camera pixel format: %d", static_cast<int>(format.format));
        return 0;
    }

    return static_cast<size_t>(format.width) * static_cast<size_t>(format.height);
}

const esp_cam_sensor_format_t* SelectFormat(esp_cam_sensor_device_t* sensor)
{
    esp_cam_sensor_format_array_t formats = {};
    if (!CheckEsp(esp_cam_sensor_query_format(sensor, &formats), "query OV5647 formats"))
    {
        return nullptr;
    }

    const esp_cam_sensor_format_t* selected = nullptr;
    for (uint32_t i = 0; i < formats.count; ++i)
    {
        const esp_cam_sensor_format_t& format = formats.format_array[i];
        ESP_LOGI(TAG,
                 "OV5647 fmt[%" PRIu32 "]: %s %ux%u fps=%u port=%d pix=%d"
                 " mipi_clk=%" PRIu32 " lanes=%" PRIu32 " line_sync=%d",
                 i, format.name, format.width, format.height, format.fps,
                 static_cast<int>(format.port), static_cast<int>(format.format),
                 format.mipi_info.mipi_clk, format.mipi_info.lane_num,
                 format.mipi_info.line_sync_en ? 1 : 0);
        if (std::strcmp(format.name, kTargetFormat) == 0)
        {
            selected = &format;
        }
    }

    if (selected == nullptr)
    {
        ESP_LOGE(TAG, "OV5647 target format not found: %s", kTargetFormat);
        return nullptr;
    }

    return selected;
}

}  // namespace

bool Ov5647Camera::InitSensor(const esp_cam_sensor_format_t** selected_format)
{
    i2c_master_bus_config_t bus_config = {};
    bus_config.i2c_port = kSccbI2cPort;
    bus_config.sda_io_num = kSccbSda;
    bus_config.scl_io_num = kSccbScl;
    bus_config.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_config.glitch_ignore_cnt = 7;
    bus_config.flags.enable_internal_pullup = true;
    if (!CheckEsp(i2c_new_master_bus(&bus_config, &i2c_bus_), "create OV5647 SCCB I2C bus"))
    {
        return false;
    }

    sccb_i2c_config_t sccb_config = {};
    sccb_config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    sccb_config.device_address = OV5647_SCCB_ADDR;
    sccb_config.scl_speed_hz = kSccbClockHz;
    if (!CheckEsp(sccb_new_i2c_io(i2c_bus_, &sccb_config, &sccb_), "create OV5647 SCCB IO"))
    {
        return false;
    }

    esp_cam_sensor_config_t sensor_config = {};
    sensor_config.sccb_handle = sccb_;
    sensor_config.reset_pin = GPIO_NUM_NC;
    sensor_config.pwdn_pin = GPIO_NUM_NC;
    sensor_config.xclk_pin = GPIO_NUM_NC;
    sensor_config.sensor_port = ESP_CAM_SENSOR_MIPI_CSI;

    sensor_ = ov5647_detect(&sensor_config);
    if (sensor_ == nullptr)
    {
        ESP_LOGE(TAG, "OV5647 not detected at SCCB addr 0x%02X on I2C%d SCL=GPIO%d SDA=GPIO%d",
                 OV5647_SCCB_ADDR, static_cast<int>(kSccbI2cPort),
                 static_cast<int>(kSccbScl), static_cast<int>(kSccbSda));
        return false;
    }

    ESP_LOGI(TAG, "OV5647 detected: %s pid=0x%04X", esp_cam_sensor_get_name(sensor_),
             sensor_->id.pid);

    const esp_cam_sensor_format_t* format = SelectFormat(sensor_);
    if (format == nullptr)
    {
        return false;
    }

    if (!CheckEsp(esp_cam_sensor_set_format(sensor_, format), "set OV5647 format"))
    {
        return false;
    }

    LogSensorState(sensor_, "after format set, stream still off");

    *selected_format = format;
    return true;
}

bool Ov5647Camera::StartSensorStream()
{
    int stream_on = 1;
    if (!CheckEsp(esp_cam_sensor_ioctl(sensor_, ESP_CAM_SENSOR_IOC_S_STREAM, &stream_on),
                  "start OV5647 stream"))
    {
        return false;
    }

    sensor_streaming_ = true;
    vTaskDelay(pdMS_TO_TICKS(20));
    LogSensorState(sensor_, "after stream on");
    return true;
}

bool Ov5647Camera::AllocateBuffers(const esp_cam_sensor_format_t& format)
{
    expected_frame_size_ = Raw8FrameSizeBytes(format);
    if (expected_frame_size_ == 0)
    {
        return false;
    }

    size_t alignment = 0;
    if (!CheckEsp(esp_cache_get_alignment(0, &alignment), "get camera buffer alignment"))
    {
        return false;
    }

    // Match the official ESP-IDF OV5647 CSI test style: keep one long-lived
    // transaction buffer and let the CSI driver reuse it continuously.
    buffer_size_ = expected_frame_size_ * 2U;
    buffer_ = heap_caps_aligned_calloc(alignment, 1, buffer_size_,
                                       MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (buffer_ == nullptr)
    {
        ESP_LOGE(TAG, "camera frame buffer allocation failed: %u bytes, caps=SPIRAM|8BIT",
                 static_cast<unsigned>(buffer_size_));
        return false;
    }
    trans_.buffer = buffer_;
    trans_.buflen = buffer_size_;

    ESP_LOGI(TAG,
             "camera frame buffer allocated: %u bytes, expected RAW8 frame=%u bytes, "
             "alignment=%u",
             static_cast<unsigned>(buffer_size_),
             static_cast<unsigned>(expected_frame_size_),
             static_cast<unsigned>(alignment));
    return true;
}

int LaneBitRateMbps(const esp_cam_sensor_format_t& format)
{
    if (format.mipi_info.mipi_clk != 0 && format.mipi_info.lane_num != 0)
    {
        // Matches the IDF OV5647 CSI test: 400 MHz format entry -> 200 Mbps CSI PHY setting.
        const uint32_t per_lane = format.mipi_info.mipi_clk / format.mipi_info.lane_num;
        const int mbps = static_cast<int>(per_lane / 1000000U);
        if (mbps > 0)
        {
            return mbps;
        }
    }

    return kExpectedLaneBitRateMbps;
}

Ov5647Camera::Snapshot Ov5647Camera::GetSnapshot() const
{
    Snapshot snapshot = {};
    snapshot.started = started_;
    snapshot.failed = failed_;
    snapshot.frame_count = frame_count_;
    snapshot.new_buffer_count = new_buffer_count_;
    snapshot.last_frame_size = last_frame_size_;
    snapshot.expected_frame_size = expected_frame_size_;

    const auto* bytes = static_cast<const uint8_t*>(buffer_);
    if (bytes == nullptr || expected_frame_size_ == 0)
    {
        return snapshot;
    }

    const size_t sample_size = std::min<size_t>(expected_frame_size_, 256U);
    uint32_t hash = kFnv1aOffset;
    for (size_t i = 0; i < sample_size; ++i)
    {
        hash ^= bytes[i];
        hash *= kFnv1aPrime;
    }
    snapshot.sample_hash = hash;

    const size_t first_size = std::min<size_t>(expected_frame_size_, sizeof(snapshot.first_bytes));
    for (size_t i = 0; i < first_size; ++i)
    {
        snapshot.first_bytes[i] = bytes[i];
    }

    const size_t sample_span = std::min(expected_frame_size_, buffer_size_);
    for (size_t i = 0; i < Snapshot::SAMPLE_COUNT; ++i)
    {
        const size_t index =
            (Snapshot::SAMPLE_COUNT <= 1 || sample_span <= 1)
                ? 0
                : (i * (sample_span - 1U)) / (Snapshot::SAMPLE_COUNT - 1U);
        snapshot.sample_bytes[i] = bytes[index];
    }

    return snapshot;
}

bool Ov5647Camera::InitCsi(const esp_cam_sensor_format_t& format)
{
    esp_cam_ctlr_csi_config_t csi_config = {};
    csi_config.ctlr_id = 0;
    csi_config.h_res = format.width;
    csi_config.v_res = format.height;
    csi_config.data_lane_num = format.mipi_info.lane_num ? format.mipi_info.lane_num : 2;
    csi_config.lane_bit_rate_mbps = LaneBitRateMbps(format);
    csi_config.input_data_color_type = CAM_CTLR_COLOR_RAW8;
    csi_config.output_data_color_type = CAM_CTLR_COLOR_RAW8;
    csi_config.queue_items = 1;
    csi_config.byte_swap_en = false;
    csi_config.bk_buffer_dis = false;

    ESP_LOGI(TAG, "CSI config: %ux%u RAW8 lanes=%u lane_rate=%dMbps",
             format.width, format.height, csi_config.data_lane_num,
             csi_config.lane_bit_rate_mbps);

    if (!CheckEsp(esp_cam_new_csi_ctlr(&csi_config, &cam_), "create CSI controller"))
    {
        return false;
    }

    esp_cam_ctlr_evt_cbs_t callbacks = {};
    callbacks.on_get_new_trans = CameraGetNewBuffer;
    callbacks.on_trans_finished = CameraTransFinished;
    if (!CheckEsp(esp_cam_ctlr_register_event_callbacks(cam_, &callbacks, this),
                  "register CSI callbacks"))
    {
        return false;
    }

    if (!CheckEsp(esp_cam_ctlr_enable(cam_), "enable CSI controller"))
    {
        return false;
    }
    cam_enabled_ = true;

    esp_isp_processor_cfg_t isp_config = {};
    isp_config.clk_hz = 80 * 1000 * 1000;
    isp_config.input_data_source = ISP_INPUT_DATA_SOURCE_CSI;
    isp_config.input_data_color_type = ISP_COLOR_RAW8;
    isp_config.output_data_color_type = ISP_COLOR_RGB565;
    isp_config.has_line_start_packet = false;
    isp_config.has_line_end_packet = false;
    isp_config.h_res = format.width;
    isp_config.v_res = format.height;
    if (!CheckEsp(esp_isp_new_processor(&isp_config, &isp_), "create ISP processor"))
    {
        return false;
    }

    if (!CheckEsp(esp_isp_enable(isp_), "enable ISP processor"))
    {
        return false;
    }
    isp_enabled_ = true;

    if (!CheckEsp(esp_cam_ctlr_start(cam_), "start CSI controller"))
    {
        return false;
    }
    cam_started_ = true;

    return true;
}

bool IRAM_ATTR Ov5647Camera::CameraGetNewBuffer(esp_cam_ctlr_handle_t,
                                                esp_cam_ctlr_trans_t* trans,
                                                void* user_data)
{
    auto* self = static_cast<Ov5647Camera*>(user_data);
    trans->buffer = self->trans_.buffer;
    trans->buflen = self->buffer_size_;
    self->new_buffer_count_ = self->new_buffer_count_ + 1U;
    return false;
}

bool IRAM_ATTR Ov5647Camera::CameraTransFinished(esp_cam_ctlr_handle_t,
                                                 esp_cam_ctlr_trans_t* trans,
                                                 void* user_data)
{
    auto* self = static_cast<Ov5647Camera*>(user_data);
    self->last_frame_size_ = trans->received_size;
    self->frame_count_ = self->frame_count_ + 1U;
    return false;
}

Ov5647Camera::Ov5647Camera(LibXR::ApplicationManager& app)
{
    Start();
    app.Register(*this);
}

Ov5647Camera::~Ov5647Camera()
{
    CleanupPartial();
}

void Ov5647Camera::CleanupPartial()
{
    if (cam_ != nullptr)
    {
        if (cam_started_)
        {
            esp_cam_ctlr_stop(cam_);
            cam_started_ = false;
        }

        if (cam_enabled_)
        {
            esp_cam_ctlr_disable(cam_);
            cam_enabled_ = false;
        }

        esp_cam_ctlr_del(cam_);
        cam_ = nullptr;
    }

    if (isp_ != nullptr)
    {
        if (isp_enabled_)
        {
            esp_isp_disable(isp_);
            isp_enabled_ = false;
        }

        esp_isp_del_processor(isp_);
        isp_ = nullptr;
    }

    if (sensor_ != nullptr)
    {
        if (sensor_streaming_)
        {
            int stream_off = 0;
            esp_cam_sensor_ioctl(sensor_, ESP_CAM_SENSOR_IOC_S_STREAM, &stream_off);
            sensor_streaming_ = false;
        }

        esp_cam_sensor_del_dev(sensor_);
        sensor_ = nullptr;
    }

    if (sccb_ != nullptr)
    {
        esp_sccb_del_i2c_io(sccb_);
        sccb_ = nullptr;
    }

    if (i2c_bus_ != nullptr)
    {
        i2c_del_master_bus(i2c_bus_);
        i2c_bus_ = nullptr;
    }

    if (buffer_ != nullptr)
    {
        heap_caps_free(buffer_);
        buffer_ = nullptr;
    }
    trans_ = {};
    buffer_size_ = 0;
    expected_frame_size_ = 0;

    if (ldo_ != nullptr)
    {
        esp_ldo_release_channel(ldo_);
        ldo_ = nullptr;
    }
}

void Ov5647Camera::Start()
{
    if (started_ || failed_)
    {
        return;
    }

    ESP_LOGI(TAG, "OV5647 start: SCCB I2C%d SCL=GPIO%d SDA=GPIO%d",
             static_cast<int>(kSccbI2cPort), static_cast<int>(kSccbScl),
             static_cast<int>(kSccbSda));

    esp_ldo_channel_config_t ldo_config = {};
    ldo_config.chan_id = kMipiLdoChannel;
    ldo_config.voltage_mv = kMipiLdoVoltageMv;
    if (!CheckEsp(esp_ldo_acquire_channel(&ldo_config, &ldo_), "acquire MIPI PHY LDO"))
    {
        failed_ = true;
        CleanupPartial();
        return;
    }

    const esp_cam_sensor_format_t* format = nullptr;
    if (!InitSensor(&format) || !AllocateBuffers(*format) || !InitCsi(*format) ||
        !StartSensorStream())
    {
        failed_ = true;
        CleanupPartial();
        return;
    }

    started_ = true;
    last_logged_tick_ = xTaskGetTickCount();
    last_wait_log_tick_ = xTaskGetTickCount();
    ESP_LOGI(TAG, "OV5647 streaming started");
}

void Ov5647Camera::OnMonitor()
{
    if (!started_)
    {
        return;
    }

    const uint32_t frames = frame_count_;
    const TickType_t now = xTaskGetTickCount();
    if (frames == 0)
    {
        if ((now - last_wait_log_tick_) >= pdMS_TO_TICKS(2000))
        {
            ESP_LOGW(TAG, "waiting for OV5647 CSI frames, new_buffer=%" PRIu32,
                     new_buffer_count_);
            last_wait_log_tick_ = now;
        }
        return;
    }

    const uint32_t delta_frames = frames - last_logged_frame_;
    if (last_logged_frame_ != 0 && delta_frames < 50)
    {
        return;
    }

    const size_t last_frame_size = last_frame_size_;
    const size_t received_size = std::min<size_t>(last_frame_size, expected_frame_size_);

    const TickType_t elapsed_ticks = now - last_logged_tick_;
    const uint32_t elapsed_ms = static_cast<uint32_t>(elapsed_ticks * portTICK_PERIOD_MS);
    const uint32_t fps_x100 = (elapsed_ms > 0) ? (delta_frames * 100000UL / elapsed_ms) : 0;

    ESP_LOGI(TAG,
             "OV5647 frames=%" PRIu32 " new_buffer=%" PRIu32
             " last=%u/%u bytes rate=%" PRIu32 ".%02" PRIu32 "fps",
             frames, new_buffer_count_, static_cast<unsigned>(received_size),
             static_cast<unsigned>(expected_frame_size_),
             fps_x100 / 100, fps_x100 % 100);

    last_logged_frame_ = frames;
    last_logged_tick_ = now;
}
