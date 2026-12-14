set(srcs
    "app_main.c"
    "radio.c"
    "audio_ring.c"
    "chip_temp_monitor.c"
    "ota_relay.c"
    "status_led.c"
    "usb/usb_descriptors.c"
    "usb/vk_usb.c"
)

idf_component_register(
    SRCS ${srcs}
    INCLUDE_DIRS "." "usb"
    REQUIRES
        common
        esp_wifi
        nvs_flash
        esp_timer
    # ESP-IDF v5.4+/v6 dropped the "driver" umbrella and the core "usb" and
    # "tinyusb" components:
    #   driver      -> per-peripheral esp_driver_* components (gpio, rmt)
    #   usb         -> esp_private/usb_phy.h now lives in esp_hw_support
    #   tinyusb     -> managed component espressif/tinyusb (see idf_component.yml)
    PRIV_REQUIRES
        esp_driver_gpio
        esp_driver_rmt
        # 片内温度传感器驱动（driver/temperature_sensor.h）。v5.4+ 起它从 "driver"
        # 伞组件独立成 esp_driver_tsens；只有 chip_temp_monitor.c 用，所以放 PRIV_REQUIRES
        # （chip_temp_monitor.h 对外只暴露 esp_err.h/stdbool/stdint，不泄漏驱动头文件）。
        esp_driver_tsens
        esp_hw_support
        espressif__tinyusb
        espressif__led_strip
)

# Hand the project's own tusb_config.h (UAC1 mic + HID + CDC, 4 interfaces) to
# the TinyUSB component: the device stack compiles tusb_config.h from this
# include path, so the class set has to be visible on the tinyusb lib target.
idf_component_get_property(tusb_lib espressif__tinyusb COMPONENT_LIB)
if(NOT tusb_lib)
    idf_component_get_property(tusb_lib tinyusb COMPONENT_LIB) # locally provided copy
endif()
if(NOT tusb_lib)
    message(FATAL_ERROR "TinyUSB component library not found — check main/idf_component.yml")
endif()
target_include_directories(${tusb_lib} BEFORE PUBLIC "${CMAKE_CURRENT_LIST_DIR}/usb")

# Link anchor for usb/usb_descriptors.c.
# The device stack references tud_descriptor_*_cb / tud_hid_descriptor_report_cb
# from inside libespressif__tinyusb.a, but that archive only pulls usbd.o in its
# second scan — by then libmain.a has already been passed, so the descriptor
# object is never extracted and the link fails with "undefined reference to
# tud_descriptor_device_cb". Forcing the symbol to stay undefined forces the
# object in; all four callbacks live in that one translation unit.
idf_component_get_property(main_lib main COMPONENT_LIB)
target_link_options(${main_lib} INTERFACE "-Wl,-u,tud_descriptor_device_cb")
