/**
 * @file pc_touchpad.c
 * @brief Lite watch OS: the computer touchpad that rises over the watch face.
 *
 * Touch the bare watch face (tap, or a horizontal drag) and the frosted dial
 * image fades in as a full-screen touchpad driving the computer's cursor over
 * BLE HID. After PC_TOUCHPAD_IDLE_MS without a touch it fades back to the face.
 * While it is up every touch belongs to it (vertical drags move the cursor);
 * the notification / multitask pages stay reachable from the top / bottom edge
 * zones, which sit above this overlay.
 *
 * Gestures (BLE_HID_Mouse_Touch_* owns the click state machine):
 *   drag            move the cursor (accelerated)
 *   tap             left click
 *   tap, tap+hold   drag (left button held)
 *   long press      left button held (drag)
 */
#include <rtthread.h>
#include <string.h>
#include "lvgl.h"
#include "pc_link.h"
#include "ble_hid.h"
#include "ui_helper.h"
#include "ui_img_helper.h"
#include "lv_ext_resource_manager.h"

#define DBG_TAG "pc_touchpad"
#define DBG_LVL DBG_LOG
#include <rtdbg.h>

#define PC_TOUCHPAD_IDLE_MS 15000      /* founder 2026-12-05: 15 s without touch */
#define PC_TOUCHPAD_IDLE_NO_PC_MS 3000 /* "not connected" hint lingers shorter */
#define PC_TOUCHPAD_FADE_MS 220

extern const void *clock_main_blur_img_src(void);
extern void clock_main_status_bar_to_front(void);

static lv_obj_t *s_layer = NULL; /* full-screen overlay on the clock screen */
static lv_obj_t *s_bg = NULL;    /* frosted dial image */
static lv_obj_t *s_title = NULL; /* computer name / "not connected" */
static lv_obj_t *s_hint = NULL;
static lv_timer_t *s_idle_timer = NULL;
static uint32_t s_last_touch_ms;
static bool s_visible;

/* cursor tracking (fixed point, 1/16 px) */
static lv_coord_t s_last_x, s_last_y;
static int32_t s_rem_x, s_rem_y;
static bool s_touching;
static bool s_hid_ok; /* computer selected as HID target for this touch */

/* -------------------------------------------------------------------------- */
/* cursor                                                                     */
/* -------------------------------------------------------------------------- */

static int8_t clamp_i8(int32_t v)
{
    if (v > 127) return 127;
    if (v < -127) return -127;
    return (int8_t)v;
}

/* Gain grows with speed: slow = precise (1.5x), fast flick crosses a 4K screen
   in a couple of strokes (~5x). Sub-pixel remainders carry over so slow drags
   don't stall. */
static void cursor_move(lv_coord_t dx, lv_coord_t dy)
{
    int32_t speed = LV_ABS(dx) + LV_ABS(dy);
    int32_t gain16 = 24 + (speed > 28 ? 28 : speed) * 2; /* 1.5x .. 5x in 1/16 */
    s_rem_x += dx * gain16;
    s_rem_y += dy * gain16;
    int32_t ox = s_rem_x / 16, oy = s_rem_y / 16;
    s_rem_x -= ox * 16;
    s_rem_y -= oy * 16;
    while (ox != 0 || oy != 0)
    {
        int8_t sx = clamp_i8(ox), sy = clamp_i8(oy);
        BLE_HID_Mouse_Move(sx, sy);
        ox -= sx;
        oy -= sy;
    }
}

/* -------------------------------------------------------------------------- */
/* show / hide                                                                */
/* -------------------------------------------------------------------------- */

static void refresh_labels(void)
{
    if (!s_title || !lv_obj_is_valid(s_title))
        return;
    if (pc_link_connected())
    {
        const char *name = pc_link_name();
        lv_label_set_text(s_title, (name && name[0])
                                       ? name
                                       : LV_EXT_STR_GET_BY_KEY(pc_touchpad, "Touchpad"));
        /* Connected: keep the pad area clear, name sits low above the dots. */
        lv_obj_align(s_title, LV_ALIGN_BOTTOM_MID, 0, -84);
        lv_obj_add_flag(s_hint, LV_OBJ_FLAG_HIDDEN);
    }
    else
    {
        lv_label_set_text(s_title, LV_EXT_STR_GET_BY_KEY(pc_not_connected,
                                                         "Computer not connected"));
        /* Not connected: status reads first, the way out right under it. */
        lv_obj_align(s_title, LV_ALIGN_CENTER, 0, -20);
        lv_label_set_text(s_hint, LV_EXT_STR_GET_BY_KEY(pc_pair_hint,
                                                        "Control Center > Pair Computer"));
        lv_obj_clear_flag(s_hint, LV_OBJ_FLAG_HIDDEN);
    }
}

/* Fade item by item. Object-level lv_obj_set_style_opa() on this full-screen
   container forces LVGL 8.3 into an intermediate "simple layer" render of a 2x
   zoomed image + FreeType labels — a path this hardware's draw pipeline does not
   support (see hid_mouse.c kbd_exit_fade_apply): the first real show crashed the
   watch (2026-12-05). Each child keeps its own base opacity, scaled by v. */
static lv_opa_t s_fade_v; /* current fade level 0..255 */

static void fade_apply(int32_t v)
{
    if (v < 0) v = 0;
    if (v > LV_OPA_COVER) v = LV_OPA_COVER;
    s_fade_v = (lv_opa_t)v;
    lv_obj_set_style_bg_opa(s_layer, (lv_opa_t)v, 0);
    lv_obj_set_style_img_opa(s_bg, (lv_opa_t)v, 0);
    lv_obj_set_style_text_opa(s_title, (lv_opa_t)(v * LV_OPA_70 / 255), 0);
    lv_obj_set_style_text_opa(s_hint, (lv_opa_t)(v * LV_OPA_50 / 255), 0);
}

static void fade_exec_cb(void *obj, int32_t v)
{
    (void)obj;
    fade_apply(v);
}

static void fade_out_ready_cb(lv_anim_t *a)
{
    lv_obj_t *obj = (lv_obj_t *)a->var;
    if (obj && lv_obj_is_valid(obj) && !s_visible)
    {
        lv_obj_add_flag(obj, LV_OBJ_FLAG_HIDDEN);
        /* The frosted image is ~54 KB in the image cache (R38); drop it while the
           face is up instead of keeping it resident. */
        lv_img_cache_invalidate_src(lv_img_get_src(s_bg));
    }
}

static void fade(bool in)
{
    lv_anim_del(s_layer, fade_exec_cb);
    lv_anim_t a;
    lv_anim_init(&a);
    lv_anim_set_var(&a, s_layer);
    lv_anim_set_exec_cb(&a, fade_exec_cb);
    lv_anim_set_time(&a, PC_TOUCHPAD_FADE_MS);
    lv_anim_set_values(&a, s_fade_v, in ? LV_OPA_COVER : LV_OPA_TRANSP);
    if (!in)
        lv_anim_set_ready_cb(&a, fade_out_ready_cb);
    lv_anim_start(&a);
}

bool pc_touchpad_visible(void)
{
    return s_visible;
}

void pc_touchpad_show(void)
{
    if (!s_layer || !lv_obj_is_valid(s_layer))
        return;
    s_last_touch_ms = lv_tick_get();
    if (s_visible)
        return;
    s_visible = true;
    /* The face may have swapped its blur image since we were built. */
    const void *src = clock_main_blur_img_src();
    if (src && lv_img_get_src(s_bg) != src)
        lv_img_set_src(s_bg, src);
    refresh_labels();
    lv_obj_clear_flag(s_layer, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(s_layer);
    clock_main_status_bar_to_front(); /* edge zones stay on top: pages reachable */
    fade(true);
    if (s_idle_timer)
        lv_timer_resume(s_idle_timer);
    LOG_I("touchpad up (pc %s)", pc_link_connected() ? "connected" : "absent");
}

void pc_touchpad_hide(void)
{
    if (!s_visible)
        return;
    s_visible = false;
    if (s_touching)
    {
        BLE_HID_Mouse_Touch_Release(s_last_x, s_last_y);
        s_touching = false;
    }
    if (s_idle_timer)
        lv_timer_pause(s_idle_timer);
    if (s_layer && lv_obj_is_valid(s_layer))
        fade(false);
    LOG_I("touchpad down");
}

static void idle_timer_cb(lv_timer_t *t)
{
    (void)t;
    if (!s_visible || s_touching)
        return;
    uint32_t limit = pc_link_connected() ? PC_TOUCHPAD_IDLE_MS : PC_TOUCHPAD_IDLE_NO_PC_MS;
    if (lv_tick_elaps(s_last_touch_ms) >= limit)
        pc_touchpad_hide();
}

/* -------------------------------------------------------------------------- */
/* touch                                                                      */
/* -------------------------------------------------------------------------- */

void pc_touchpad_touch_begin(lv_coord_t x, lv_coord_t y)
{
    s_last_touch_ms = lv_tick_get();
    s_last_x = x;
    s_last_y = y;
    s_rem_x = s_rem_y = 0;
    s_hid_ok = pc_link_select_hid_target();
    s_touching = s_hid_ok;
    if (s_hid_ok)
        BLE_HID_Mouse_Touch_Press((uint16_t)x, (uint16_t)y);
}

void pc_touchpad_touch_move(lv_coord_t x, lv_coord_t y)
{
    s_last_touch_ms = lv_tick_get();
    lv_coord_t dx = x - s_last_x, dy = y - s_last_y;
    s_last_x = x;
    s_last_y = y;
    if (!s_hid_ok || (dx == 0 && dy == 0))
        return;
    BLE_HID_Mouse_Touch_Move((uint16_t)x, (uint16_t)y);
    cursor_move(dx, dy);
}

void pc_touchpad_touch_end(lv_coord_t x, lv_coord_t y)
{
    s_last_touch_ms = lv_tick_get();
    if (s_hid_ok && s_touching)
        BLE_HID_Mouse_Touch_Release((uint16_t)x, (uint16_t)y);
    s_touching = false;
    s_hid_ok = false;
}

static void layer_event_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    lv_indev_t *indev = lv_indev_get_act();
    if (!indev)
        return;
    lv_point_t pt;
    lv_indev_get_point(indev, &pt);
    if (code == LV_EVENT_PRESSED)
        pc_touchpad_touch_begin(pt.x, pt.y);
    else if (code == LV_EVENT_PRESSING)
        pc_touchpad_touch_move(pt.x, pt.y);
    else if (code == LV_EVENT_RELEASED || code == LV_EVENT_PRESS_LOST)
        pc_touchpad_touch_end(pt.x, pt.y);
}

/* -------------------------------------------------------------------------- */
/* lifecycle                                                                  */
/* -------------------------------------------------------------------------- */

void pc_touchpad_attach(lv_obj_t *face_container)
{
    lv_obj_t *scr = face_container ? lv_obj_get_parent(face_container) : NULL;
    if (!scr)
        return;
    if (s_layer && lv_obj_is_valid(s_layer))
        return;

    s_layer = lv_obj_create(scr);
    lv_obj_remove_style_all(s_layer);
    lv_obj_set_size(s_layer, LV_HOR_RES_MAX, LV_VER_RES_MAX);
    lv_obj_set_pos(s_layer, 0, 0);
    lv_obj_set_style_bg_color(s_layer, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_layer, LV_OPA_TRANSP, 0);
    lv_obj_clear_flag(s_layer, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_layer, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_flag(s_layer, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_event_cb(s_layer, layer_event_cb, LV_EVENT_ALL, NULL);

    /* Frosted dial (same image + 2x zoom as the status bar's gaus_dial_img). */
    s_bg = lv_img_create(s_layer);
    {
        const void *src = clock_main_blur_img_src();
        if (src)
            lv_img_set_src(s_bg, src);
    }
    lv_img_set_zoom(s_bg, 256 * 2);
    lv_obj_center(s_bg);
    lv_obj_clear_flag(s_bg, LV_OBJ_FLAG_CLICKABLE);

    s_title = lv_label_create(s_layer);
    lv_obj_set_style_text_font(s_title, LV_EXT_FONT_GET(get_system_font_size(0)), 0);
    lv_obj_set_style_text_color(s_title, lv_color_white(), 0);
    lv_obj_set_style_text_opa(s_title, LV_OPA_70, 0);
    lv_obj_set_width(s_title, 300);
    lv_obj_set_style_text_align(s_title, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(s_title, LV_LABEL_LONG_DOT);
    lv_obj_align(s_title, LV_ALIGN_BOTTOM_MID, 0, -64);

    s_hint = lv_label_create(s_layer);
    lv_obj_set_style_text_font(s_hint, LV_EXT_FONT_GET(get_system_font_size(-1)), 0);
    lv_obj_set_style_text_color(s_hint, lv_color_white(), 0);
    lv_obj_set_style_text_opa(s_hint, LV_OPA_50, 0);
    lv_obj_set_width(s_hint, 320);
    lv_obj_set_style_text_align(s_hint, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(s_hint, LV_LABEL_LONG_WRAP);
    lv_obj_align(s_hint, LV_ALIGN_CENTER, 0, 30);
    lv_obj_add_flag(s_hint, LV_OBJ_FLAG_HIDDEN);
    fade_apply(LV_OPA_TRANSP);

    if (s_idle_timer == NULL)
    {
        s_idle_timer = lv_timer_create(idle_timer_cb, 500, NULL);
        lv_timer_pause(s_idle_timer);
    }
    s_visible = false;
}

void pc_touchpad_detach(void)
{
    if (s_touching)
        BLE_HID_Mouse_Touch_Release(s_last_x, s_last_y);
    s_touching = false;
    s_visible = false;
    if (s_idle_timer)
    {
        lv_timer_del(s_idle_timer);
        s_idle_timer = NULL;
    }
    if (s_layer && lv_obj_is_valid(s_layer))
    {
        lv_anim_del(s_layer, fade_exec_cb);
        lv_obj_del(s_layer);
    }
    s_layer = s_bg = s_title = s_hint = NULL;
}
