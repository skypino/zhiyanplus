set(srcs
    "app_main.c"
    "radio.c"
    "status_led.c"
    "host_link.c"
    "ble_hid.c"
    "esp_hid_gap.c"
)

idf_component_register(
    SRCS ${srcs}
    INCLUDE_DIRS "."
    # ESP-IDF v5.4+/v6 split the old "driver" umbrella into per-peripheral
    # components: name the ones we actually include (gpio, usb_serial_jtag).
    REQUIRES
        common
        esp_wifi
        nvs_flash
        esp_timer
        bt
        esp_hid
        esp_event
    PRIV_REQUIRES
        esp_driver_gpio
        esp_driver_usb_serial_jtag
)
