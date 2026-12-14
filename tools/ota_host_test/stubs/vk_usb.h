#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum { VK_CDC_CH_TEXT = 0, VK_CDC_CH_OTA = 1 } vk_cdc_chan_t;

typedef struct {
    uint32_t queued;
    uint32_t sent;
    uint32_t dropped;
    uint32_t short_writes;
    uint32_t lock_timeouts;
} vk_cdc_tx_stats_t;

bool vk_usb_cdc_send_frame(const void *data, size_t len, uint32_t timeout_ms);
void vk_usb_cdc_tx_stats(vk_cdc_tx_stats_t *out);
void vk_usb_cdc_write(const void *data, size_t len);
