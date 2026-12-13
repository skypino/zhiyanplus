# vibe_receiver — ESP32-S3 USB OTG (TinyUSB HID + CDC + UAC mic)
# Native ESP-IDF v6.0.1 project, same build environment as ../handheld and
# ../receiver-C3: CMakeLists + sdkconfig.defaults + idf.py, no PlatformIO.
cmake_minimum_required(VERSION 3.16)
set(EXTRA_COMPONENT_DIRS ../components)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(vibe_receiver)
