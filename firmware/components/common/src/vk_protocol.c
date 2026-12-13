#include "vk_protocol.h"

#include <string.h>

size_t vk_pack(uint8_t *out, size_t cap, vk_pkt_type_t type, uint16_t seq,
               const void *payload, uint8_t len)
{
    if (out == NULL || cap < (size_t)(VK_HDR_SIZE + len)) {
        return 0;
    }
    if (payload == NULL && len != 0) {
        return 0;
    }

    vk_hdr_t hdr;
    hdr.magic = VK_MAGIC;
    hdr.ver = VK_PROTO_VER;
    hdr.type = (uint8_t)type;
    hdr.seq = seq;
    hdr.len = len;
    hdr.flags = 0;
    memcpy(out, &hdr, sizeof(hdr));
    if (len != 0) {
        memcpy(out + VK_HDR_SIZE, payload, len);
    }
    return (size_t)VK_HDR_SIZE + len;
}

bool vk_parse(const uint8_t *in, size_t n, vk_hdr_t *hdr, const uint8_t **payload)
{
    if (in == NULL || hdr == NULL || n < VK_HDR_SIZE) {
        return false;
    }
    memcpy(hdr, in, sizeof(*hdr));
    if (hdr->magic != VK_MAGIC || hdr->ver != VK_PROTO_VER) {
        return false;
    }
    if ((size_t)VK_HDR_SIZE + hdr->len > n) {
        return false;
    }
    if (payload != NULL) {
        *payload = (hdr->len == 0) ? NULL : (in + VK_HDR_SIZE);
    }
    return true;
}

bool vk_unix_is_valid(uint32_t unix_time)
{
    /* 2020-01-01 is 1577836800; anything earlier is "not wall time". */
    return unix_time >= 1577836800u;
}

void vk_unix_to_hm(uint32_t unix_time, int16_t tz_min, uint8_t *hour, uint8_t *minute)
{
    int64_t local = (int64_t)unix_time + (int64_t)tz_min * 60;
    if (local < 0) {
        local = 0;
    }
    uint32_t tod = (uint32_t)(local % 86400);
    if (hour) {
        *hour = (uint8_t)(tod / 3600);
    }
    if (minute) {
        *minute = (uint8_t)((tod % 3600) / 60);
    }
}

uint16_t vk_rgb888_to_565(uint8_t r, uint8_t g, uint8_t b)
{
    return (uint16_t)((((uint16_t)r & 0xF8u) << 8) | (((uint16_t)g & 0xFCu) << 3) | ((uint16_t)b >> 3));
}

static int osd_ok_char(char c)
{
    if (c >= 'a' && c <= 'z') {
        return 1;
    }
    if (c >= 'A' && c <= 'Z') {
        return 1;
    }
    if (c >= '0' && c <= '9') {
        return 1;
    }
    return c == '?' || c == '!' || c == '.' || c == '_' || c == '-';
}

uint8_t vk_osd_sanitize(char *dst, size_t dst_cap, const char *src)
{
    if (dst == NULL || dst_cap == 0) {
        return 0;
    }
    size_t max = dst_cap - 1;
    if (max > VK_OSD_TEXT_MAX) {
        max = VK_OSD_TEXT_MAX;
    }
    uint8_t n = 0;
    if (src) {
        for (; *src && n < max; src++) {
            char c = *src;
            if (!osd_ok_char(c)) {
                continue;
            }
            if (c >= 'a' && c <= 'z') {
                c = (char)(c - 'a' + 'A');
            }
            dst[n++] = c;
        }
    }
    dst[n] = 0;
    return n;
}

/* ------------------------------------------------------------------ CRC */

/*
 * CRC32 (IEEE 802.3, 反射多项式 0xEDB88320)。
 * 用实时计算而不是 256 项查表: 这块代码在手持端只用于整包校验 (一次),
 * 查表要占 1 KB flash, 不值得。块级校验走 CRC16, 那个才是频繁调用的。
 */
uint32_t vk_crc32_update(uint32_t crc, const void *data, size_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    for (size_t i = 0; i < len; i++) {
        crc ^= p[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc >> 1) ^ (0xEDB88320u & (uint32_t)(-(int32_t)(crc & 1u)));
        }
    }
    return crc;
}

uint32_t vk_crc32(const void *data, size_t len)
{
    return ~vk_crc32_update(0xFFFFFFFFu, data, len);
}

/*
 * CRC16-CCITT (多项式 0x1021, 初值 0xFFFF)。
 * 只做块级校验 (每块 4 KB), 需要快, 所以用半字节查表。
 */
uint16_t vk_crc16(const void *data, size_t len)
{
    static const uint16_t tbl[16] = {
        0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50A5, 0x60C6, 0x70E7,
        0x8108, 0x9129, 0xA14A, 0xB16B, 0xC18C, 0xD1AD, 0xE1CE, 0xF1EF,
    };
    const uint8_t *p = (const uint8_t *)data;
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc = (uint16_t)((crc << 4) ^ tbl[((crc >> 12) ^ (p[i] >> 4)) & 0x0F]);
        crc = (uint16_t)((crc << 4) ^ tbl[((crc >> 12) ^ (p[i] & 0x0F)) & 0x0F]);
    }
    return crc;
}
