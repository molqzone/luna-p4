#include "csv_logger.hpp"

#include "MLX90640.hpp"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/task.h"
#include "ov5647_camera.hpp"
#include "sd_card_storage.hpp"

#include <cerrno>
#include <cinttypes>
#include <cstdio>
#include <cstring>
#include <sys/stat.h>

namespace
{

static const char* TAG = "csv_logger";

constexpr size_t kMaxPathLength = 96;

uint64_t TimestampToUs(LibXR::MicrosecondTimestamp timestamp)
{
    return static_cast<uint64_t>(timestamp);
}

bool IsFileEmptyOrMissing(const char* path)
{
    struct stat st = {};
    if (stat(path, &st) != 0)
    {
        return true;
    }
    return st.st_size == 0;
}

}  // namespace

CsvLogger::CsvLogger(LibXR::ApplicationManager& app,
                     const SdCardStorage& storage,
                     const Ov5647Camera& camera,
                     const char* file_name,
                     const char* mlx_image_topic_name,
                     uint32_t interval_ms)
    : storage_(storage),
      camera_(camera),
      file_name_(file_name),
      mlx_image_topic_name_(mlx_image_topic_name),
      interval_ms_(interval_ms)
{
    app.Register(*this);
}

CsvLogger::~CsvLogger()
{
    CloseLogFile();
}

bool CsvLogger::ResolveMlxImageTopic()
{
    if (mlx_image_topic_ != nullptr)
    {
        return true;
    }

    mlx_image_topic_ = LibXR::Topic::Find(mlx_image_topic_name_);
    if (mlx_image_topic_ != nullptr && !mlx_topic_logged_)
    {
        ESP_LOGI(TAG, "using MLX image topic: %s", mlx_image_topic_name_);
        mlx_topic_logged_ = true;
    }

    return mlx_image_topic_ != nullptr;
}

bool CsvLogger::WriteHeader()
{
    if (file_ == nullptr)
    {
        return false;
    }

    if (std::fprintf(file_, "timestamp_us,mlx_timestamp_us,mlx_valid,mlx_frame") <= 0)
    {
        return false;
    }

    for (size_t i = 0; i < MLX90640::PIXEL_COUNT; ++i)
    {
        if (std::fprintf(file_, ",mlx_p%03u", static_cast<unsigned>(i)) <= 0)
        {
            return false;
        }
    }

    if (std::fprintf(file_,
                     ",camera_started,camera_failed,camera_frames,camera_new_buffers,"
                     "camera_last_bytes,camera_expected_bytes,camera_sample_hash") <= 0)
    {
        return false;
    }

    for (size_t i = 0; i < Ov5647Camera::Snapshot::SAMPLE_COUNT; ++i)
    {
        if (std::fprintf(file_, ",camera_s%02u", static_cast<unsigned>(i)) <= 0)
        {
            return false;
        }
    }

    return std::fprintf(file_, "\n") > 0 && std::fflush(file_) == 0;
}

bool CsvLogger::OpenLogFile()
{
    if (file_ != nullptr)
    {
        return true;
    }

    if (!storage_.Mounted())
    {
        if (!sd_missing_logged_)
        {
            ESP_LOGW(TAG, "SD card is not mounted; CSV logging disabled");
            sd_missing_logged_ = true;
        }
        return false;
    }

    char path[kMaxPathLength] = {};
    const int path_ret = std::snprintf(path, sizeof(path), "%s/%s", storage_.MountPoint(),
                                       file_name_);
    if (path_ret <= 0 || static_cast<size_t>(path_ret) >= sizeof(path))
    {
        ESP_LOGE(TAG, "CSV log path is too long");
        return false;
    }

    const bool need_header = IsFileEmptyOrMissing(path);
    file_ = std::fopen(path, "a");
    if (file_ == nullptr)
    {
        if (!open_failed_logged_)
        {
            ESP_LOGW(TAG, "failed to open CSV log %s: errno=%d (%s)", path, errno,
                     std::strerror(errno));
            open_failed_logged_ = true;
        }
        return false;
    }

    open_failed_logged_ = false;
    ESP_LOGI(TAG, "CSV logging to %s", path);

    if (need_header && !WriteHeader())
    {
        ESP_LOGW(TAG, "failed to write CSV header");
        CloseLogFile();
        return false;
    }

    return true;
}

void CsvLogger::CloseLogFile()
{
    if (file_ == nullptr)
    {
        return;
    }

    std::fflush(file_);
    std::fclose(file_);
    file_ = nullptr;
}

void CsvLogger::OnMonitor()
{
    const TickType_t now_tick = xTaskGetTickCount();
    if (last_log_tick_ != 0 &&
        (now_tick - last_log_tick_) < pdMS_TO_TICKS(interval_ms_))
    {
        return;
    }
    last_log_tick_ = now_tick;

    if (!OpenLogFile())
    {
        return;
    }

    MLX90640::ThermalImage mlx_image = {};
    uint64_t mlx_timestamp_us = 0;
    bool mlx_valid = false;
    if (ResolveMlxImageTopic())
    {
        LibXR::Topic topic(mlx_image_topic_);
        LibXR::MicrosecondTimestamp mlx_timestamp;
        const auto ec = topic.DumpData(mlx_image, mlx_timestamp);
        if (ec == LibXR::ErrorCode::OK)
        {
            mlx_timestamp_us = TimestampToUs(mlx_timestamp);
            mlx_valid = true;
        }
    }

    const auto camera = camera_.GetSnapshot();
    const uint64_t timestamp_us = static_cast<uint64_t>(esp_timer_get_time());
    const size_t camera_last_size =
        (camera.last_frame_size < camera.expected_frame_size) ? camera.last_frame_size
                                                              : camera.expected_frame_size;

    bool write_ok =
        std::fprintf(file_, "%" PRIu64 ",%" PRIu64 ",%u,%" PRIu32, timestamp_us,
                     mlx_timestamp_us, mlx_valid ? 1U : 0U, mlx_image.frame_counter) > 0;

    for (float pixel : mlx_image.image)
    {
        if (!write_ok || std::fprintf(file_, ",%.3f", static_cast<double>(pixel)) <= 0)
        {
            write_ok = false;
            break;
        }
    }

    write_ok = write_ok &&
               std::fprintf(file_,
                            ",%u,%u,%" PRIu32 ",%" PRIu32 ",%u,%u,0x%08" PRIX32,
                            camera.started ? 1U : 0U,
                            camera.failed ? 1U : 0U,
                            camera.frame_count,
                            camera.new_buffer_count,
                            static_cast<unsigned>(camera_last_size),
                            static_cast<unsigned>(camera.expected_frame_size),
                            camera.sample_hash) > 0;

    for (size_t i = 0; i < Ov5647Camera::Snapshot::SAMPLE_COUNT; ++i)
    {
        if (!write_ok ||
            std::fprintf(file_, ",0x%02X",
                         static_cast<unsigned>(camera.sample_bytes[i])) <= 0)
        {
            write_ok = false;
            break;
        }
    }

    write_ok = write_ok && std::fprintf(file_, "\n") > 0;

    if (!write_ok || std::fflush(file_) != 0)
    {
        ESP_LOGW(TAG, "failed to write CSV row; closing log file");
        CloseLogFile();
    }
}
