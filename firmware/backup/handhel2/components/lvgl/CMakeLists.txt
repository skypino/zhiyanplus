# lvgl —— 把从 ESP32_MO 工程移植过来的 LVGL 9.6 编成 ESP-IDF 组件
#
# 来源: E:/myproject/Zcode/ESP32_MO/lib/lvgl-9.6 (只保留 include/ + src/ + 公共头)
# 配置: 本目录 lv_conf.h (RGB565 / LV_OS_NONE / CLIB 内存 / 小屏精简字体)
#
# 用 GLOB_RECURSE 收源文件: LVGL 有 400+ 个 .c, 逐个列不现实。
# 代价: 新增/删除 .c 后要重新 configure (touch 本文件或删 build 目录即可),
# 只改现有文件不受影响。
file(GLOB_RECURSE LVGL_SRCS "${CMAKE_CURRENT_LIST_DIR}/src/*.c")

idf_component_register(
    SRCS ${LVGL_SRCS}
    INCLUDE_DIRS "." "src"
    REQUIRES freertos
)

# 让 lv_conf_internal.h 按名字 `#include "lv_conf.h"` 找到本组件根目录下的配置头。
target_compile_definitions(${COMPONENT_LIB} PRIVATE LV_CONF_INCLUDE_SIMPLE)

# LVGL 是第三方代码, 不参与本工程的告警治理 (IDF 默认 -Wall -Wextra)。
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-unused-parameter -Wno-unused-variable -Wno-sign-compare)
