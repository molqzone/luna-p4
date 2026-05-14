#include "sd_card_storage.hpp"

#include "driver/sdmmc_host.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_vfs_fat.h"

#include <cstdio>

namespace
{

static const char* TAG = "sd_card";

constexpr int kSdBusWidth = 1;
constexpr int kMaxOpenFiles = 5;
constexpr size_t kAllocationUnitSize = 16 * 1024;

}  // namespace

SdCardStorage::SdCardStorage(const char* mount_point) : mount_point_(mount_point)
{
    Mount();
}

SdCardStorage::~SdCardStorage()
{
    Unmount();
}

void SdCardStorage::Mount()
{
    if (mounted_)
    {
        return;
    }

    esp_vfs_fat_sdmmc_mount_config_t mount_config = {};
    mount_config.format_if_mount_failed = false;
    mount_config.max_files = kMaxOpenFiles;
    mount_config.allocation_unit_size = kAllocationUnitSize;

    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    sdmmc_slot_config_t slot_config = SDMMC_SLOT_CONFIG_DEFAULT();
    slot_config.width = kSdBusWidth;
    slot_config.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;

    ESP_LOGI(TAG,
             "mounting SD card at %s: SDMMC slot=%d width=%d CLK=GPIO%d CMD=GPIO%d D0=GPIO%d",
             mount_point_,
             host.slot,
             static_cast<int>(slot_config.width),
             static_cast<int>(slot_config.clk),
             static_cast<int>(slot_config.cmd),
             static_cast<int>(slot_config.d0));

    const esp_err_t err =
        esp_vfs_fat_sdmmc_mount(mount_point_, &host, &slot_config, &mount_config, &card_);
    if (err != ESP_OK)
    {
        card_ = nullptr;
        if (err == ESP_FAIL)
        {
            ESP_LOGW(TAG, "failed to mount FAT filesystem at %s; card may need FAT32 formatting",
                     mount_point_);
        }
        else
        {
            ESP_LOGW(TAG,
                     "failed to initialize SD card: %s. Check CLK/CMD/D0 wiring and pull-ups",
                     esp_err_to_name(err));
        }
        return;
    }

    mounted_ = true;
    ESP_LOGI(TAG, "SD card mounted at %s", mount_point_);
    sdmmc_card_print_info(stdout, card_);
}

void SdCardStorage::Unmount()
{
    if (!mounted_ || card_ == nullptr)
    {
        return;
    }

    esp_vfs_fat_sdcard_unmount(mount_point_, card_);
    card_ = nullptr;
    mounted_ = false;
    ESP_LOGI(TAG, "SD card unmounted");
}
