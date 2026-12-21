cmake_minimum_required(VERSION 3.22)

# ESP-IDF v6.1, target esp32s31 (preview). Vendored (patched) USB host stack lives in ./components/usb
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(sdrplay_hmi)
