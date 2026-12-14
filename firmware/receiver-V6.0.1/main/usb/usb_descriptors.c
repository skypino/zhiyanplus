#include "usb_descriptors.h"

#include "tusb.h"

#include <string.h>

tusb_desc_device_t const desc_device = {
    .bLength = sizeof(tusb_desc_device_t),
    .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200,
    .bDeviceClass = TUSB_CLASS_MISC,
    .bDeviceSubClass = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor = USB_VID,
    .idProduct = USB_PID,
    .bcdDevice = 0x0100,
    .iManufacturer = 0x01,
    .iProduct = 0x02,
    .iSerialNumber = 0x03,
    .bNumConfigurations = 0x01,
};

uint8_t const *tud_descriptor_device_cb(void)
{
    return (uint8_t const *)&desc_device;
}

enum {
    STRID_LANGID = 0,
    STRID_MANUFACTURER,
    STRID_PRODUCT,
    STRID_SERIAL,
    STRID_CDC,
    STRID_HID,
    STRID_AUDIO,
};

uint8_t const desc_hid_report[] = {
    TUD_HID_REPORT_DESC_KEYBOARD()
};

uint8_t const *tud_hid_descriptor_report_cb(uint8_t instance)
{
    (void)instance;
    return desc_hid_report;
}

/* TinyUSB 0.19+ dropped the protocol-agnostic TUD_AUDIO_MIC_ONE_CH_* helpers
 * and split them into AUDIO10 (UAC1) / AUDIO20 (UAC2) template pairs.
 *
 * Pick AUDIO20 here, for two reasons:
 *  1. The 0.17 template this project was written against WAS UAC2 (bcdADC
 *     0x0200 with a Clock Source entity), and vk_usb.c still services the UAC2
 *     side of that contract: entityID 4 = clock source, and the sample-rate
 *     range is an audio_control_range_4_n_t (4-byte subranges, UAC2 layout).
 *  2. The AUDIO10 template has NO Interface Association Descriptor. This device
 *     advertises bDeviceClass = MISC/COMMON/IAD (composite), so every function
 *     that spans more than one interface MUST carry an IAD — the audio function
 *     (AudioControl 3 + AudioStreaming 4) did not, which is exactly why Windows
 *     never created an audio function node and no "Zhiyan Mic" showed up.
 *     AUDIO20 starts with TUD_AUDIO20_DESC_IAD, which fixes that.
 *
 * Total length is verified by the _Static_assert below. */
#define CONFIG_TOTAL_LEN \
    (TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN + TUD_HID_DESC_LEN + \
     TUD_AUDIO20_MIC_ONE_CH_DESC_LEN)

uint8_t const desc_fs_configuration[] = {
        /*
     * bMaxPower: 申报 500 mA（USB 2.0 总线供电设备上限；宏内部 /2 写成 250）。
     *
     * 原来是 100 mA —— 这个设备同时跑 Wi-Fi（ESP-NOW 连发，峰值数百 mA）、
     * USB CDC/HID 和 UAC 麦克风，100 mA 既不真实，也会让部分主机/带电源管理的
     * Hub 真的按 100 mA 限流或反复重协商；那条路径上的电压跌落会被记成
     * PANIC/UNKNOWN，看起来像"软件崩溃"，实际是供电不足。
     * 申报真实需求不会让设备更耗电，只是不再被主机误限。
     */
    TUD_CONFIG_DESCRIPTOR(1, ITF_NUM_TOTAL, 0, CONFIG_TOTAL_LEN, 0x00, 500),
    TUD_CDC_DESCRIPTOR(ITF_NUM_CDC, 4, EPNUM_CDC_NOTIF, 8, EPNUM_CDC_OUT, EPNUM_CDC_IN, 64),
    TUD_HID_DESCRIPTOR(ITF_NUM_HID, 5, false, sizeof(desc_hid_report), EPNUM_HID, CFG_TUD_HID_EP_BUFSIZE, 10),
    TUD_AUDIO20_MIC_ONE_CH_DESCRIPTOR(
        ITF_NUM_AUDIO_CONTROL, 6,
        CFG_TUD_AUDIO_FUNC_1_N_BYTES_PER_SAMPLE_TX,
        CFG_TUD_AUDIO_FUNC_1_N_BYTES_PER_SAMPLE_TX * 8,
        EPNUM_AUDIO,
        CFG_TUD_AUDIO_EP_SZ_IN),
};

_Static_assert(sizeof(desc_fs_configuration) == CONFIG_TOTAL_LEN,
               "config descriptor length does not match CONFIG_TOTAL_LEN");

/* The UAC1 one-mic template hardcodes one channel, 16-bit subframes and an EP
 * that carries one millisecond of PCM; keep tusb_config.h in step with it so a
 * config edit cannot silently produce a descriptor the class driver rejects. */
_Static_assert(CFG_TUD_AUDIO_FUNC_1_N_CHANNELS_TX == 1,
               "TUD_AUDIO20_MIC_ONE_CH_DESCRIPTOR is single-channel");
_Static_assert(CFG_TUD_AUDIO_FUNC_1_N_BYTES_PER_SAMPLE_TX == 2,
               "16-bit PCM: subframe size must match s_audio_buf in vk_usb.c");
_Static_assert(CFG_TUD_AUDIO_EP_SZ_IN >=
                   (CFG_TUD_AUDIO_FUNC_1_SAMPLE_RATE / 1000 + 1) *
                       CFG_TUD_AUDIO_FUNC_1_N_BYTES_PER_SAMPLE_TX *
                       CFG_TUD_AUDIO_FUNC_1_N_CHANNELS_TX,
               "isochronous IN endpoint must carry one millisecond of PCM");

uint8_t const *tud_descriptor_configuration_cb(uint8_t index)
{
    (void)index;
    return desc_fs_configuration;
}

static char const *string_desc_arr[] = {
    (const char[]){0x09, 0x04},
    "Zhiyan",
    "Zhiyan Receiver",
    "0001",
    "Zhiyan CDC",
    "Zhiyan Keys",
    "Zhiyan Mic",
};

static uint16_t _desc_str[32];

uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid)
{
    (void)langid;
    uint8_t chr_count;

    if (index == 0) {
        memcpy(&_desc_str[1], string_desc_arr[0], 2);
        chr_count = 1;
    } else {
        if (!(index < sizeof(string_desc_arr) / sizeof(string_desc_arr[0]))) {
            return NULL;
        }
        const char *str = string_desc_arr[index];
        chr_count = (uint8_t)strlen(str);
        if (chr_count > 31) {
            chr_count = 31;
        }
        for (uint8_t i = 0; i < chr_count; i++) {
            _desc_str[1 + i] = str[i];
        }
    }

    _desc_str[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2 * chr_count + 2));
    return _desc_str;
}
