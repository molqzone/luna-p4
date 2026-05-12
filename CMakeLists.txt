cmake_minimum_required(VERSION 3.16)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(LIBXR_NO_EIGEN ON CACHE BOOL "Disable Eigen for ESP32" FORCE)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(luna_p4)
