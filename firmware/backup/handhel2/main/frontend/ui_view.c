/*
 * ui_view.c —— 160x80 小屏的 LVGL 控件树 (前台视图层)
 *
 * 设计原则:
 *   · 一个模型 (vk_ui_model_t, 来自 components/common) 驱动一棵固定控件树;
 *   · 不做 lv_obj_clean + 重建, 也不整屏重绘: 按字段比较后只改变化的控件,
 *     LVGL 自然只失效对应的脏矩形 (这就是"乱闪"的根治手段之一);
 *   · 纯函数式的模型 → 视图映射, 不读时间、不读按键、不碰后台状态。
 *
 * 版式沿用原 vk_ui 的像素布局 (状态点 8,6 / 电量 128,4 / 时钟 / 模式词 /
 * 底部状态条 20,74)。
 */
#include "ui_view.h"

#include "lvgl.h"

#include <stdio.h>
#include <string.h>

/* 宠物精灵是 common 里的同一份素材 (镜像副本, 仅数据)。 */
#include "vk_pup_sprite.inc"

static lv_color_t s_bg, s_time, s_muted, s_dim, s_frame, s_sage, s_clay, s_warm;
static lv_color_t s_talk, s_yes, s_no, s_seg_off;

static lv_obj_t *s_pip;
static lv_obj_t *s_bat_pct;
static lv_obj_t *s_bat_seg[4];
static lv_obj_t *s_bar;
static lv_obj_t *s_bolt;
static lv_obj_t *s_clock;
static lv_obj_t *s_mode;
static lv_obj_t *s_sub;
static lv_obj_t *s_osd;
static lv_obj_t *s_osd_bar;
static lv_obj_t *s_osd_dim;
static lv_obj_t *s_talk_track;
static lv_obj_t *s_talk_fill;
static lv_obj_t *s_pet;

static uint16_t s_pet_buf[VK_PUP_W * VK_PUP_H] __attribute__((aligned(4)));
static int s_pet_frame = -1;

static vk_ui_model_t s_prev;
static bool s_first = true;

/* ------------------------------------------------------------------ 构造工具 */

static lv_obj_t *mk_box(lv_obj_t *parent, int x, int y, int w, int h, lv_color_t c)
{
    lv_obj_t *o = lv_obj_create(parent);
    lv_obj_remove_style_all(o);
    lv_obj_set_pos(o, x, y);
    lv_obj_set_size(o, w, h);
    lv_obj_set_style_bg_color(o, c, 0);
    lv_obj_set_style_bg_opa(o, LV_OPA_COVER, 0);
    lv_obj_set_scrollable(o, false);
    lv_obj_set_clickable(o, false);
    return o;
}

static lv_obj_t *mk_frame(lv_obj_t *parent, int x, int y, int w, int h, lv_color_t c)
{
    lv_obj_t *o = lv_obj_create(parent);
    lv_obj_remove_style_all(o);
    lv_obj_set_pos(o, x, y);
    lv_obj_set_size(o, w, h);
    lv_obj_set_style_bg_opa(o, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(o, 1, 0);
    lv_obj_set_style_border_color(o, c, 0);
    lv_obj_set_style_border_opa(o, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(o, 0, 0);
    lv_obj_set_scrollable(o, false);
    lv_obj_set_clickable(o, false);
    return o;
}

static lv_obj_t *mk_label(lv_obj_t *parent, const lv_font_t *font, lv_color_t c)
{
    lv_obj_t *l = lv_label_create(parent);
    lv_obj_set_style_text_font(l, font, 0);
    lv_obj_set_style_text_color(l, c, 0);
    lv_label_set_text(l, "");
    return l;
}

static void vis(lv_obj_t *o, bool v)
{
    /* 只在状态真变化时调用 setter: 否则 LVGL 会对已隐藏的区域重复失效。 */
    if (lv_obj_is_hidden(o) == v) {
        lv_obj_set_hidden(o, !v);
    }
}

static void set_text(lv_obj_t *label, const char *txt)
{
    if (strcmp(lv_label_get_text(label), txt) != 0) {
        lv_label_set_text(label, txt);
    }
}

static void set_color(lv_obj_t *o, lv_color_t c)
{
    lv_obj_set_style_bg_color(o, c, 0);
}

/* ------------------------------------------------------------------ 初始化 */

void ui_view_init(void)
{
    s_bg = lv_color_hex(0x0B0C10);
    s_time = lv_color_hex(0xDCBC8C);
    s_muted = lv_color_hex(0x6E7480);
    s_dim = lv_color_hex(0x30343E);
    s_frame = lv_color_hex(0xA0A8B4);
    s_sage = lv_color_hex(0x60C484);
    s_clay = lv_color_hex(0xDC6058);
    s_warm = lv_color_hex(0xECB048);
    s_talk = lv_color_hex(0xE89878);
    s_yes = lv_color_hex(0x6EC88C);
    s_no = lv_color_hex(0xE8786C);
    s_seg_off = lv_color_hex(0x1C2028);

    lv_obj_t *scr = lv_screen_active();
    lv_obj_clean(scr);
    lv_obj_set_style_bg_color(scr, s_bg, 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
    lv_obj_set_scrollable(scr, false);

    /* 左上: 连接状态点 */
    s_pip = mk_box(scr, 8, 6, 6, 6, s_dim);
    lv_obj_set_style_radius(s_pip, LV_RADIUS_CIRCLE, 0);

    /* 右上: 电量百分比 + 电池图标 */
    /* 与电池图标垂直居中对齐: 图标 12px 高 (y=4..16, 中心 10),
     * 12 号字墨迹相对标签顶部下移约 3px, 所以标签放 y=3 时墨迹中心正好是 10。 */
    s_bat_pct = mk_label(scr, &lv_font_montserrat_12, s_frame);
    lv_obj_align(s_bat_pct, LV_ALIGN_TOP_RIGHT, -35, 3);

    mk_frame(scr, 128, 4, 26, 12, s_frame);
    mk_box(scr, 154, 7, 3, 6, s_frame);
    for (int i = 0; i < 4; i++) {
        s_bat_seg[i] = mk_box(scr, 131 + i * 5, 7, 4, 6, s_seg_off);
    }

    /* 底部状态条 */
    s_bar = mk_box(scr, 20, 74, 120, 2, s_dim);

    /* 充电闪电: 用内置符号字体, 位置对应旧 draw_bolt() 的电池内部 */
    s_bolt = mk_label(scr, &lv_font_montserrat_12, s_time);
    lv_label_set_text(s_bolt, LV_SYMBOL_CHARGE);
    lv_obj_set_pos(s_bolt, 137, 2);

    /* 中央: 时钟 / 模式词 / 副标题 / OSD / 对讲条 / 宠物 */
    /* 32 号字的行高约 38px, 字形墨迹只占其中上部:
     * y=22 时墨迹约在 29..50, 视觉中心 ≈39.5 (屏幕中心 40)。
     * 顶部 (y<18) 留给电量图标与百分比, 底部 (y>60) 留给副标题与状态条。 */
    s_clock = mk_label(scr, &lv_font_montserrat_32, s_time);
    lv_obj_align(s_clock, LV_ALIGN_TOP_MID, 0, 22);

    s_mode = mk_label(scr, &lv_font_montserrat_20, s_warm);
    lv_obj_align(s_mode, LV_ALIGN_TOP_MID, 0, 26);

    s_sub = mk_label(scr, &lv_font_montserrat_12, s_muted);
    lv_obj_align(s_sub, LV_ALIGN_TOP_MID, 0, 60);

    s_osd = mk_label(scr, &lv_font_montserrat_24, s_warm);
    lv_obj_align(s_osd, LV_ALIGN_TOP_MID, 0, 18);

    s_osd_bar = mk_box(scr, 36, 58, 88, 4, s_warm);
    s_osd_dim = mk_box(scr, 48, 64, 64, 2, s_dim);

    s_talk_track = mk_box(scr, 48, 62, 64, 3, s_dim);
    s_talk_fill = mk_box(scr, 48, 62, 40, 3, s_talk);

    s_pet = lv_canvas_create(scr);
    lv_canvas_set_buffer(s_pet, s_pet_buf, VK_PUP_W, VK_PUP_H, LV_COLOR_FORMAT_RGB565);
    lv_obj_set_pos(s_pet, (VK_LCD_W - VK_PUP_W) / 2, 10);
    lv_obj_set_hidden(s_pet, true);
}

/* ------------------------------------------------------------------ 分区更新 */

static void update_pip(const vk_ui_model_t *m)
{
    lv_color_t c = (m->mode == VK_UI_PAIR) ? s_warm : (m->linked ? s_sage : s_dim);
    set_color(s_pip, c);
    set_color(s_bar, c); /* 底栏与状态点同色 (旧 draw_status_bar 的行为) */
}

static void update_battery(const vk_ui_model_t *m)
{
    int pct = m->battery;
    if (pct < 0) {
        pct = 0;
    } else if (pct > 100) {
        pct = 100;
    }

    lv_color_t fill;
    if (m->chg_full) {
        fill = s_sage;
        pct = 100;
    } else if (m->charging) {
        fill = s_warm;
        if (pct < 1) {
            pct = 1; /* 充电时至少亮一格, 保证 blink 有东西可闪 */
        }
    } else {
        fill = (pct < 20) ? s_clay : (pct < 50 ? s_warm : s_sage);
    }

    char txt[8];
    snprintf(txt, sizeof(txt), "%d%%", pct);
    set_text(s_bat_pct, txt);
    lv_obj_set_style_text_color(s_bat_pct, m->chg_full ? s_sage : (m->charging ? s_warm : s_frame), 0);

    int segs;
    if (pct >= 75) {
        segs = 4;
    } else if (pct >= 50) {
        segs = 3;
    } else if (pct >= 25) {
        segs = 2;
    } else if (pct > 0) {
        segs = 1;
    } else {
        segs = 0;
    }
    if (m->chg_full) {
        segs = 4;
    }
    if (m->charging && m->blink && segs < 4) {
        segs++;
    }
    for (int i = 0; i < 4; i++) {
        set_color(s_bat_seg[i], i < segs ? fill : s_seg_off);
    }
    lv_obj_set_hidden(s_bolt, !(m->charging && !m->chg_full));
}

static void update_clock(const vk_ui_model_t *m)
{
    char txt[8];
    if (m->time_valid) {
        snprintf(txt, sizeof(txt), "%02u:%02u", (unsigned)m->hour, (unsigned)m->minute);
    } else {
        snprintf(txt, sizeof(txt), "--:--");
    }
    set_text(s_clock, txt);
    lv_obj_set_style_text_color(s_clock, m->time_valid ? s_time : s_muted, 0);
}

static void pet_show(uint8_t anim)
{
    int frame = (int)(anim % VK_PUP_FRAMES);
    if (frame != s_pet_frame) {
        s_pet_frame = frame;
        lv_draw_buf_t *db = lv_canvas_get_draw_buf(s_pet);
        uint16_t *px = (uint16_t *)db->data;
        uint32_t stride = db->header.stride / 2;
        const uint8_t *pix = vk_pup_pix[frame];
        uint16_t bg = lv_color_to_u16(s_bg);
        for (int y = 0; y < VK_PUP_H; y++) {
            for (int x = 0; x < VK_PUP_W; x++) {
                unsigned i = (unsigned)y * VK_PUP_W + (unsigned)x;
                uint8_t byte = pix[i / 2];
                uint8_t idx = (i & 1u) ? (byte & 0x0Fu) : (byte >> 4);
                /* 调色板本身就是 RGB565; LVGL 的 RGB565 缓冲区就是同一内存布局。 */
                px[y * stride + x] = (idx != 0 && idx < VK_PUP_NCOL) ? vk_pup_pal[idx] : bg;
            }
        }
        lv_obj_invalidate(s_pet);
    }
    vis(s_pet, true);
}

static void update_center(const vk_ui_model_t *m)
{
    vis(s_clock, false);
    vis(s_mode, false);
    vis(s_sub, false);
    vis(s_osd, false);
    vis(s_osd_bar, false);
    vis(s_osd_dim, false);
    vis(s_talk_track, false);
    vis(s_talk_fill, false);
    vis(s_pet, false);

    switch (m->mode) {
    case VK_UI_PAIR:
        set_text(s_mode, "pair");
        lv_obj_set_style_text_color(s_mode, s_warm, 0);
        vis(s_mode, true);
        break;
    case VK_UI_TALK:
        set_text(s_mode, "talk");
        lv_obj_set_style_text_color(s_mode, s_talk, 0);
        vis(s_mode, true);
        vis(s_talk_track, true);
        vis(s_talk_fill, true);
        break;
    case VK_UI_YES:
        set_text(s_mode, "yes");
        lv_obj_set_style_text_color(s_mode, s_yes, 0);
        vis(s_mode, true);
        break;
    case VK_UI_NO:
        set_text(s_mode, "no");
        lv_obj_set_style_text_color(s_mode, s_no, 0);
        vis(s_mode, true);
        break;
    case VK_UI_MEDIA:
        set_text(s_mode, "bt");
        lv_obj_set_style_text_color(s_mode, m->linked ? s_sage : s_warm, 0);
        vis(s_mode, true);
        set_text(s_sub, m->linked ? "phone" : "Zhiyan");
        vis(s_sub, true);
        break;
    case VK_UI_OSD: {
        const char *t = m->osd_text[0] ? m->osd_text : "?";
        lv_color_t c = m->osd_color ? lv_color_make((uint8_t)((m->osd_color >> 11) & 0x1F) << 3,
                                                   (uint8_t)((m->osd_color >> 5) & 0x3F) << 2,
                                                   (uint8_t)(m->osd_color & 0x1F) << 3)
                                   : s_warm;
        set_text(s_osd, t);
        lv_obj_set_style_text_font(s_osd, strlen(t) > 5 ? &lv_font_montserrat_20
                                                       : &lv_font_montserrat_24, 0);
        lv_obj_set_style_text_color(s_osd, c, 0);
        lv_obj_set_style_bg_color(s_osd_bar, c, 0);
        vis(s_osd, true);
        vis(s_osd_bar, true);
        vis(s_osd_dim, true);
        break;
    }
    case VK_UI_AWAY:
        if (m->time_valid) {
            vis(s_clock, true);
            set_text(s_sub, "away");
            vis(s_sub, true);
        } else {
            pet_show(m->anim);
        }
        break;
    case VK_UI_IDLE:
    default:
        if (m->time_valid) {
            vis(s_clock, true);
        } else {
            pet_show(m->anim);
        }
        break;
    }
}

/* ------------------------------------------------------------------ 模型入口 */

void ui_view_apply(const vk_ui_model_t *m)
{
    bool first = s_first;
    bool bat_changed = first || m->battery != s_prev.battery ||
                       m->charging != s_prev.charging || m->chg_full != s_prev.chg_full ||
                       m->blink != s_prev.blink;
    bool link_changed = first || m->linked != s_prev.linked || m->mode != s_prev.mode;
    bool time_changed = first || m->time_valid != s_prev.time_valid ||
                        m->hour != s_prev.hour || m->minute != s_prev.minute;
    /* 中央区域只关心真正影响它的字段 (电量/充电变化只走 update_battery)。 */
    bool center_changed = first || m->mode != s_prev.mode || m->linked != s_prev.linked ||
                          m->time_valid != s_prev.time_valid || m->anim != s_prev.anim ||
                          m->osd_color != s_prev.osd_color ||
                          strcmp(m->osd_text, s_prev.osd_text) != 0;

    if (link_changed) {
        update_pip(m);
    }
    if (bat_changed) {
        update_battery(m);
    }
    if (time_changed) {
        update_clock(m);
    }
    if (center_changed) {
        update_center(m);
    }

    s_prev = *m;
    s_first = false;
}
