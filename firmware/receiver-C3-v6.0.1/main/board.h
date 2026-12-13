#pragma once

#include "driver/gpio.h"

/*
 * ESP32-C3FN4 "Super Mini" (22.52 x 18 mm) — Zhiyan receiver port.
 *
 * The module has exactly ONE software-controllable user LED: a blue LED on
 * GPIO8, wired 3V3 -> resistor -> LED -> GPIO8, so the pin must be driven LOW
 * to light it (active low). GPIO8 is also a strapping pin that must read HIGH
 * at reset, which is exactly what "LED off" means — the two requirements agree,
 * but it also means the LED pin can never be used as a button.
 *
 * No WS2812 / addressable LED exists on this board, so the S3 firmware's
 * led_strip + RMT status light is replaced by plain GPIO blinks (status_led.c).
 */
#define PIN_STATUS_LED       GPIO_NUM_8
#define BOARD_LED_ACTIVE_LOW 1 /* 1 = LOW lights the LED (Super Mini default) */

/*
 * Pins that are NOT available on this module. Listed so nobody re-uses them
 * from the S3 GPIO map (48 / 47 / 42 / 41 ... do not exist on a C3 at all).
 */
#define PIN_USB_DM    GPIO_NUM_18 /* USB D- , USB-Serial/JTAG only, fixed */
#define PIN_USB_DP    GPIO_NUM_19 /* USB D+ , USB-Serial/JTAG only, fixed */
#define PIN_UART0_RX  GPIO_NUM_20 /* console RX (UART0)                   */
#define PIN_UART0_TX  GPIO_NUM_21 /* console TX (UART0)                   */
#define PIN_STRAP_BOOT GPIO_NUM_9 /* BOOT button, strapping, low = download */

/* Free GPIOs left after the above and the SPI flash bus: 0..7 and 10. */
