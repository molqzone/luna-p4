#pragma once

#include "sdmmc_cmd.h"

class SdCardStorage final
{
 public:
    static constexpr const char* DEFAULT_MOUNT_POINT = "/sdcard";

    explicit SdCardStorage(const char* mount_point = DEFAULT_MOUNT_POINT);
    ~SdCardStorage();

    SdCardStorage(const SdCardStorage&) = delete;
    SdCardStorage& operator=(const SdCardStorage&) = delete;

    [[nodiscard]] bool Mounted() const { return mounted_; }
    [[nodiscard]] const char* MountPoint() const { return mount_point_; }
    [[nodiscard]] const sdmmc_card_t* Card() const { return card_; }

 private:
    void Mount();
    void Unmount();

    const char* mount_point_;
    sdmmc_card_t* card_ = nullptr;
    bool mounted_ = false;
};
