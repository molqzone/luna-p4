idf_component_register(SRCS "main.cpp"
                       INCLUDE_DIRS ".")

target_compile_features(${COMPONENT_LIB} PRIVATE cxx_std_17)

set(XROBOT_MODULES_DIR "${CMAKE_CURRENT_LIST_DIR}/../Modules")
include(${CMAKE_CURRENT_LIST_DIR}/../libxr/CMake/esp32.cmake)
