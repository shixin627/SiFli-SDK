/**
 * @file pc_touchpad.c
 * @brief Lite watch OS: tap the watch face → the computer touchpad.
 *
 * With a computer connected, a finger down on the bare face enters the regular mouse
 * mode (hid_mouse: trackpad + scroll-wheel ring + bottom-bar multitask), the same
 * layer the full OS opens from its bottom park tile, with BLE HID pointed straight
 * at the computer. It drops back to the face after PC_TOUCHPAD_IDLE_MS without a
 * touch, on a pull-down from the top edge, or when the computer goes away.
 *
 * Without a computer the touch shows a short "not connected" hint over the frosted
 * dial instead (the trackpad would otherwise drive the phone).
 */
#include <rtthread.h>
#include <string.h>
#include "lvgl.h"
#include "pc_link.h"
#include "hid_mouse.h"
#include "lv_top_panel.h"
#include "ui_helper.h"
#include "ui_img_helper.h"
#include "lv_ext_resource_manager.h"

#define DBG_TAG "pc_touchpad"
#define DBG_LVL DBG_LOG
#include <rtdbg.h>

#define PC_TOUCHPAD_IDLE_MS 15000 /* founder 2026-12-05: 15 s without touch */
#define PC_HINT_IDLE_MS 3000      /* "not connected" hint */
#define PC_HINT_FADE_MS 220
#define PC_TIMER_PERIOD_MS 500

extern const void *clock_main_blur_img_src(void);
extern void clock_main_status_bar_to_front(void);
extern void clock_main_mouse_mode_enter(void);
extern void clock_main_face_swipe_catcher_foreground(void);
/* app_mainmenu.c: recompute _at_home. The face's 1 s tick that normally polls it
   is paused under the mouse layer, so without this _at_home stays true and
   bloc_motion_tracking drops every IMU frame at its is_at_home() early return —
   no air mouse at all (hold-and-tilt cursor, wrist drag, top-edge air mouse). */
extern void check_is_at_home(void);

static lv_timer_t *s_timer = NULL;
static bool s_mouse_on; /* we put the watch in mouse mode */

/* "not connected" hint overlay */
static lv_obj_t *s_layer = NULL;
static lv_obj_t *s_bg = NULL;
static lv_obj_t *s_title = NULL;
static lv_obj_t *s_hint = NULL;
static bool s_hint_on;
static uint32_t s_hint_tick;
static lv_opa_t s_fade_v;

/* -------------------------------------------------------------------------- */
/* hint overlay                                                               */
/* -------------------------------------------------------------------------- */

/* Fade item by item. Object-level lv_obj_set_style_opa() on this full-screen
   container forces LVGL 8.3 into an intermediate "simple layer" render of a 2x
   zoomed image + FreeType labels — a path this hardware's draw pipeline does not
   support (see hid_mouse.c kbd_exit_fade_apply): the first real show crashed the
   watch (2026-12-05). Each child keeps its own base opacity, scaled by v. */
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
    if (obj && lv_obj_is_valid(obj) && !s_hint_on)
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
    lv_anim_set_time(&a, PC_HINT_FADE_MS);
    lv_anim_set_values(&a, s_fade_v, in ? LV_OPA_COVER : LV_OPA_TRANSP);
    if (!in)
        lv_anim_set_ready_cb(&a, fade_out_ready_cb);
    lv_anim_start(&a);
}

static void hint_show(void)
{
    s_hint_tick = lv_tick_get();
    if (s_hint_on || !s_layer || !lv_obj_is_valid(s_layer))
        return;
    s_hint_on = true;
    /* The face may have swapped its blur image since we were built. */
    const void *src = clock_main_blur_img_src();
    if (src && lv_img_get_src(s_bg) != src)
        lv_img_set_src(s_bg, src);
    lv_obj_clear_flag(s_layer, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(s_layer);
    clock_main_status_bar_to_front(); /* edge zones stay on top: pages reachable */
    fade(true);
}

static void hint_hide(void)
{
    if (!s_hint_on)
        return;
    s_hint_on = false;
    if (s_layer && lv_obj_is_valid(s_layer))
        fade(false);
}

static void layer_event_cb(lv_event_t *e)
{
    if (lv_event_get_code(e) == LV_EVENT_SHORT_CLICKED)
        hint_hide();
}

/* -------------------------------------------------------------------------- */
/* mouse mode                                                                 */
/* -------------------------------------------------------------------------- */

static void mouse_enter(void)
{
    if (lv_top_panel_mouse_mode())
        return;
    /* Never the phone-relayed device registry: the trackpad drives the computer
       over BLE HID (lv_top_panel's activate points HID at it). */
    hid_mouse_clear_active_device();
    clock_main_mouse_mode_enter();
    pc_link_select_hid_target();
    s_mouse_on = true;
    check_is_at_home(); /* -> false: air mouse pipeline runs */
    LOG_I("touchpad up");
}

static void mouse_exit(void)
{
    if (!s_mouse_on)
        return;
    s_mouse_on = false;
    pc_tasks_overlay_close(false);
    hid_mouse_lite_appsw_cancel(); /* never leave Alt/Cmd held on the computer */
    if (lv_top_panel_mouse_mode())
        lv_top_panel_mouse_exit();
    clock_main_face_swipe_catcher_foreground();
    check_is_at_home();
    LOG_I("touchpad down");
}

static void timer_cb(lv_timer_t *t)
{
    (void)t;
    if (s_hint_on && lv_tick_elaps(s_hint_tick) >= PC_HINT_IDLE_MS)
        hint_hide();

    if (s_mouse_on)
    {
        if (!lv_top_panel_mouse_mode())
        {
            s_mouse_on = false; /* left by some other path */
            pc_tasks_overlay_close(false);
            hid_mouse_lite_appsw_cancel();
            check_is_at_home();
        }
        else if (!pc_link_connected() ||
                 lv_disp_get_inactive_time(NULL) >= PC_TOUCHPAD_IDLE_MS)
        {
            mouse_exit();
        }
        else
        {
            /* Device-bar refreshes in hid_mouse re-point HID at the bonded
               "active device" (the phone); keep it on the computer. */
            pc_link_select_hid_target();
        }
    }

    if (!s_hint_on && !s_mouse_on)
        lv_timer_pause(s_timer);
}

/* -------------------------------------------------------------------------- */
/* public                                                                     */
/* -------------------------------------------------------------------------- */

bool pc_touchpad_visible(void)
{
    return s_mouse_on || s_hint_on;
}

bool pc_touchpad_show(void)
{
    bool on = false;
    if (pc_link_connected())
    {
        hint_hide();
        mouse_enter();
        on = s_mouse_on;
    }
    else
    {
        hint_show();
    }
    if (s_timer)
        lv_timer_resume(s_timer);
    return on;
}

void pc_touchpad_hide(void)
{
    hint_hide();
    mouse_exit();
}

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
    lv_obj_clear_flag(s_layer, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_layer, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_flag(s_layer, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_event_cb(s_layer, layer_event_cb, LV_EVENT_SHORT_CLICKED, NULL);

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
    lv_obj_set_width(s_title, 300);
    lv_obj_set_style_text_align(s_title, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(s_title, LV_LABEL_LONG_DOT);
    lv_label_set_text(s_title, LV_EXT_STR_GET_BY_KEY(pc_not_connected,
                                                     "Computer not connected"));
    lv_obj_align(s_title, LV_ALIGN_CENTER, 0, -20);

    s_hint = lv_label_create(s_layer);
    lv_obj_set_style_text_font(s_hint, LV_EXT_FONT_GET(get_system_font_size(-1)), 0);
    lv_obj_set_style_text_color(s_hint, lv_color_white(), 0);
    lv_obj_set_width(s_hint, 320);
    lv_obj_set_style_text_align(s_hint, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(s_hint, LV_LABEL_LONG_WRAP);
    lv_label_set_text(s_hint, LV_EXT_STR_GET_BY_KEY(pc_pair_hint,
                                                    "Control Center > Pair Computer"));
    lv_obj_align(s_hint, LV_ALIGN_CENTER, 0, 30);

    fade_apply(LV_OPA_TRANSP);

    if (s_timer == NULL)
    {
        s_timer = lv_timer_create(timer_cb, PC_TIMER_PERIOD_MS, NULL);
        lv_timer_pause(s_timer);
    }
    s_hint_on = false;
}

void pc_touchpad_detach(void)
{
    /* The status bar (and the mouse layer with it) is torn down alongside. */
    pc_tasks_overlay_close(false);
    hid_mouse_lite_appsw_cancel();
    s_mouse_on = false;
    s_hint_on = false;
    if (s_timer)
    {
        lv_timer_del(s_timer);
        s_timer = NULL;
    }
    if (s_layer && lv_obj_is_valid(s_layer))
    {
        lv_anim_del(s_layer, fade_exec_cb);
        lv_obj_del(s_layer);
    }
    s_layer = s_bg = s_title = s_hint = NULL;
}
