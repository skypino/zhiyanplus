# Distributed under the OSI-approved BSD 3-Clause License.  See accompanying
# file LICENSE.rst or https://cmake.org/licensing for details.

cmake_minimum_required(VERSION ${CMAKE_VERSION}) # this file comes with cmake

# If CMAKE_DISABLE_SOURCE_CHANGES is set to true and the source directory is an
# existing directory in our source tree, calling file(MAKE_DIRECTORY) on it
# would cause a fatal error, even though it would be a no-op.
if(NOT EXISTS "/root/esp/esp-idf/components/ulp/cmake")
  file(MAKE_DIRECTORY "/root/esp/esp-idf/components/ulp/cmake")
endif()
file(MAKE_DIRECTORY
  "/mnt/e/myproject/ESP32/zhiyan/zhiyan/firmware/handheld/build-linux/esp-idf/main/ulp_main"
  "/mnt/e/myproject/ESP32/zhiyan/zhiyan/firmware/handheld/build-linux/esp-idf/main/ulp_main-prefix"
  "/mnt/e/myproject/ESP32/zhiyan/zhiyan/firmware/handheld/build-linux/esp-idf/main/ulp_main-prefix/tmp"
  "/mnt/e/myproject/ESP32/zhiyan/zhiyan/firmware/handheld/build-linux/esp-idf/main/ulp_main-prefix/src/ulp_main-stamp"
  "/mnt/e/myproject/ESP32/zhiyan/zhiyan/firmware/handheld/build-linux/esp-idf/main/ulp_main-prefix/src"
  "/mnt/e/myproject/ESP32/zhiyan/zhiyan/firmware/handheld/build-linux/esp-idf/main/ulp_main-prefix/src/ulp_main-stamp"
)

set(configSubDirs )
foreach(subDir IN LISTS configSubDirs)
    file(MAKE_DIRECTORY "/mnt/e/myproject/ESP32/zhiyan/zhiyan/firmware/handheld/build-linux/esp-idf/main/ulp_main-prefix/src/ulp_main-stamp/${subDir}")
endforeach()
if(cfgdir)
  file(MAKE_DIRECTORY "/mnt/e/myproject/ESP32/zhiyan/zhiyan/firmware/handheld/build-linux/esp-idf/main/ulp_main-prefix/src/ulp_main-stamp${cfgdir}") # cfgdir has leading slash
endif()
