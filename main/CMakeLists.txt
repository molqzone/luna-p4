idf_component_register(SRCS "main.cpp" "ov5647_camera.cpp" "sd_card_storage.cpp" "csv_logger.cpp"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES esp_driver_cam esp_driver_isp esp_driver_i2c esp_driver_sdmmc esp_hw_support esp_mm esp_psram esp_timer fatfs sdmmc espressif__esp_cam_sensor espressif__esp_sccb_intf)

target_compile_features(${COMPONENT_LIB} PRIVATE cxx_std_17)

set(XROBOT_MODULES_DIR "${CMAKE_CURRENT_LIST_DIR}/../Modules")
include(${CMAKE_CURRENT_LIST_DIR}/../libxr/CMake/esp32.cmake)
