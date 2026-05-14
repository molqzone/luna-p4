#pragma once

#include <cstdio>
#include <cstdint>

#include "app_framework.hpp"
#include "freertos/FreeRTOS.h"
#include "message.hpp"

class Ov5647Camera;
class SdCardStorage;

class CsvLogger final : public LibXR::Application
{
 public:
    CsvLogger(LibXR::ApplicationManager& app,
              const SdCardStorage& storage,
              const Ov5647Camera& camera,
              const char* file_name = "luna_log.csv",
              const char* mlx_stats_topic_name = "mlx90640_stats",
              uint32_t interval_ms = 1000);
    ~CsvLogger() override;

    CsvLogger(const CsvLogger&) = delete;
    CsvLogger& operator=(const CsvLogger&) = delete;

    void OnMonitor() override;

 private:
    bool OpenLogFile();
    void CloseLogFile();
    bool WriteHeader();
    bool ResolveMlxStatsTopic();

    const SdCardStorage& storage_;
    const Ov5647Camera& camera_;
    const char* file_name_;
    const char* mlx_stats_topic_name_;
    uint32_t interval_ms_;

    FILE* file_ = nullptr;
    LibXR::Topic::TopicHandle mlx_stats_topic_ = nullptr;
    TickType_t last_log_tick_ = 0;
    bool sd_missing_logged_ = false;
    bool open_failed_logged_ = false;
    bool mlx_topic_logged_ = false;
};
