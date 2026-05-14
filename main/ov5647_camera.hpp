#pragma once

#include <cstddef>
#include <cstdint>

#include "app_framework.hpp"
#include "driver/i2c_master.h"
#include "driver/isp.h"
#include "esp_cam_ctlr.h"
#include "esp_cam_sensor.h"
#include "esp_ldo_regulator.h"
#include "esp_sccb_intf.h"
#include "freertos/FreeRTOS.h"

class Ov5647Camera final : public LibXR::Application
{
 public:
    struct Snapshot
    {
        static constexpr size_t SAMPLE_COUNT = 16;

        bool started = false;
        bool failed = false;
        uint32_t frame_count = 0;
        uint32_t new_buffer_count = 0;
        size_t last_frame_size = 0;
        size_t expected_frame_size = 0;
        uint32_t sample_hash = 0;
        uint8_t first_bytes[4] = {};
        uint8_t sample_bytes[SAMPLE_COUNT] = {};
    };

    explicit Ov5647Camera(LibXR::ApplicationManager& app);
    ~Ov5647Camera() override;

    Ov5647Camera(const Ov5647Camera&) = delete;
    Ov5647Camera& operator=(const Ov5647Camera&) = delete;

    void OnMonitor() override;
    [[nodiscard]] Snapshot GetSnapshot() const;

 private:
    void Start();
    void CleanupPartial();
    bool InitSensor(const esp_cam_sensor_format_t** selected_format);
    bool StartSensorStream();
    bool AllocateBuffers(const esp_cam_sensor_format_t& format);
    bool InitCsi(const esp_cam_sensor_format_t& format);

    static bool CameraGetNewBuffer(esp_cam_ctlr_handle_t cam, esp_cam_ctlr_trans_t* trans,
                                   void* user_data);
    static bool CameraTransFinished(esp_cam_ctlr_handle_t cam, esp_cam_ctlr_trans_t* trans,
                                    void* user_data);

    bool started_ = false;
    bool failed_ = false;
    bool sensor_streaming_ = false;
    bool cam_enabled_ = false;
    bool cam_started_ = false;
    bool isp_enabled_ = false;

    esp_ldo_channel_handle_t ldo_ = nullptr;
    i2c_master_bus_handle_t i2c_bus_ = nullptr;
    esp_sccb_io_handle_t sccb_ = nullptr;
    esp_cam_sensor_device_t* sensor_ = nullptr;
    esp_cam_ctlr_handle_t cam_ = nullptr;
    isp_proc_handle_t isp_ = nullptr;

    esp_cam_ctlr_trans_t trans_ = {};
    void* buffer_ = nullptr;
    size_t buffer_size_ = 0;
    size_t expected_frame_size_ = 0;

    volatile uint32_t new_buffer_count_ = 0;
    volatile uint32_t frame_count_ = 0;
    volatile size_t last_frame_size_ = 0;

    uint32_t last_logged_frame_ = 0;
    TickType_t last_logged_tick_ = 0;
    TickType_t last_wait_log_tick_ = 0;
};
