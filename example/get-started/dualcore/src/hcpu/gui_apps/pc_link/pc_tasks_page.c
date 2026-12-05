/**
 * @file pc_tasks_page.c
 * @brief Lite watch OS: bottom page (1,2) = the computer's open windows.
 *
 * Pulling the watch face up opens the computer's multitask view (Task View /
 * Mission Control) and lists the same windows here as a curved, centre-snapping
 * list in the instruction-list style. Tapping a row brings that window to the
 * front on the computer; leaving the page closes the multitask view again.
 *
 * The same page also slides up over the trackpad when its bottom bar is pulled
 * up (pc_tasks_overlay_pull): it is re-parented onto lv_layer_top() for as long
 * as it is up, and closing it (pull it back down from the top of the list, or pick
 * a window) drops back to the trackpad, not the face.
 */
#include <rtthread.h>
#include <string.h>
#include "lvgl.h"
#include "pc_link.h"
#include "ui_helper.h"
#include "lv_ext_resource_manager.h"

#define DBG_TAG "pc_tasks"
#define DBG_LVL DBG_LOG
#include <rtdbg.h>

#define ROW_W 360
#define ROW_H 96
#define ROW_GAP 14
#define CURVE_R 330 /* how strongly rows bend toward the round edge */

extern void app_clock_status_bar_return_home(void);

static lv_obj_t *s_page = NULL;
static lv_obj_t *s_list = NULL;
static lv_obj_t *s_header = NULL;
static lv_obj_t *s_empty_hint = NULL;
static lv_obj_t *s_pair_btn = NULL;   /* no computer: white capsule, toggles pairing */
static lv_obj_t *s_pair_label = NULL;
static lv_timer_t *s_pair_timer = NULL; /* while pairing: notice connect / timeout */
static bool s_active;

/* over-the-trackpad mode */
#define OVL_OPEN_PX 90     /* pulled up at least this far = open on release */
#define OVL_CLOSE_PX 110   /* pulled down at least this far = close on release */
#define OVL_SLOP_PX 16
#define OVL_ANIM_MS 220
static lv_obj_t *s_home_parent = NULL; /* the tile the page normally lives on */
static bool s_ovl;       /* re-parented onto the top layer */
static bool s_ovl_open;  /* settled fully up */
static bool s_ovl_drag;  /* this press is pulling the list back down */
static bool s_ovl_drag_ok;
static lv_coord_t s_ovl_press_y;

static void ovl_close(bool anim);

/* Bend rows toward the round display edge and fade them away from the centre —
   the same look as the instruction list. Parabolic approximation of a circle. */
static void list_curve(lv_obj_t *list)
{
    lv_area_t la;
    lv_obj_get_coords(list, &la);
    lv_coord_t cy = la.y1 + lv_area_get_height(&la) / 2;
    uint32_t n = lv_obj_get_child_cnt(list);
    for (uint32_t i = 0; i < n; i++)
    {
        lv_obj_t *row = lv_obj_get_child(list, i);
        lv_area_t ra;
        lv_obj_get_coords(row, &ra);
        lv_coord_t d = LV_ABS((ra.y1 + lv_area_get_height(&ra) / 2) - cy);
        lv_coord_t shift = (lv_coord_t)((int32_t)d * d / (2 * CURVE_R));
        if (shift > ROW_W / 2)
            shift = ROW_W / 2;
        lv_obj_set_style_translate_x(row, shift, 0);
        int32_t opa = 255 - (int32_t)d * 150 / 233;
        if (opa < 70)
            opa = 70;
        /* Per-item opa: object-level style_opa needs an LVGL layer render that
           this hardware's draw pipeline does not support (pc_touchpad.c). */
        lv_obj_set_style_bg_opa(row, (lv_opa_t)(opa * LV_OPA_80 / 255), 0);
        lv_obj_set_style_text_opa(row, (lv_opa_t)opa, 0);
    }
}

static void list_scroll_cb(lv_event_t *e)
{
    list_curve(lv_event_get_target(e));
}

static void row_click_cb(lv_event_t *e)
{
    int index = (int)(intptr_t)lv_event_get_user_data(e);
    LOG_I("pick window %d", index);
    if (s_ovl)
    {
        if (s_ovl_drag)
            return; /* that press was a pull-down, not a pick */
        pc_link_pick_task(index);
        ovl_close(true); /* over the trackpad: back to the trackpad */
        return;
    }
    pc_link_pick_task(index);
    /* The window is now in front on the computer; drop back to the face. */
    app_clock_status_bar_return_home();
}

static lv_obj_t *row_create(lv_obj_t *parent, int index, const pc_task_t *t)
{
    lv_obj_t *row = lv_obj_create(parent);
    lv_obj_remove_style_all(row);
    lv_obj_set_size(row, ROW_W, ROW_H);
    lv_obj_set_style_radius(row, ROW_H / 2, 0);
    lv_obj_set_style_bg_color(row, lv_color_hex(0x2C2C2E), 0);
    lv_obj_set_style_bg_opa(row, LV_OPA_80, 0);
    lv_obj_set_style_bg_color(row, lv_color_hex(0x48484A), LV_STATE_PRESSED);
    lv_obj_set_style_pad_hor(row, 36, 0);
    lv_obj_clear_flag(row, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(row, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLL_CHAIN_VER |
                             LV_OBJ_FLAG_EVENT_BUBBLE);
    lv_obj_add_event_cb(row, row_click_cb, LV_EVENT_SHORT_CLICKED,
                        (void *)(intptr_t)index);

    lv_obj_t *title = lv_label_create(row);
    lv_obj_set_width(title, ROW_W - 72);
    lv_label_set_long_mode(title, LV_LABEL_LONG_DOT);
    lv_obj_set_style_text_font(title, LV_EXT_FONT_GET(get_system_font_size(0)), 0);
    lv_obj_set_style_text_color(title, lv_color_white(), 0);
    lv_label_set_text(title, t->title[0] ? t->title : t->app);

    if (t->app[0] && t->title[0])
    {
        lv_obj_align(title, LV_ALIGN_LEFT_MID, 0, -14);
        lv_obj_t *app = lv_label_create(row);
        lv_obj_set_width(app, ROW_W - 72);
        lv_label_set_long_mode(app, LV_LABEL_LONG_DOT);
        lv_obj_set_style_text_font(app, LV_EXT_FONT_GET(get_system_font_size(-1)), 0);
        lv_obj_set_style_text_color(app, lv_color_hex(0x8E8E93), 0);
        lv_label_set_text(app, t->app);
        lv_obj_align(app, LV_ALIGN_LEFT_MID, 0, 20);
    }
    else
    {
        lv_obj_align(title, LV_ALIGN_LEFT_MID, 0, 0);
    }
    return row;
}

static void page_refresh(void);

/* While pairing: once a second, notice the computer connecting (or the pairing
   timing out) and redraw. Deleted as soon as pairing is over. */
static void pair_timer_cb(lv_timer_t *t)
{
    if (pc_link_pairing())
        return;
    lv_timer_del(t);
    s_pair_timer = NULL;
    page_refresh();
}

static void pair_btn_cb(lv_event_t *e)
{
    (void)e;
    if (pc_link_pairing())
        pc_link_pair_stop();
    else
        pc_link_pair_start();
    page_refresh();
}

static void page_refresh(void)
{
    if (!s_list || !lv_obj_is_valid(s_list))
        return;
    lv_obj_clean(s_list);

    bool connected = pc_link_connected();
    int n = connected ? pc_link_task_count() : 0;
    {
        const char *name = pc_link_name();
        lv_label_set_text(s_header, connected && name && name[0] ? name : "");
    }

    if (n == 0)
    {
        lv_obj_add_flag(s_list, LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(s_empty_hint, LV_OBJ_FLAG_HIDDEN);
        if (!connected)
        {
            /* No computer: just the pairing capsule (founder 2026-12-05) — one
               tap starts pairing advertising right here, no trip through the
               control center; a second tap stops it. While pairing, one grey
               line says what to do on the computer. */
            bool pairing = pc_link_pairing();
            lv_obj_clear_flag(s_pair_btn, LV_OBJ_FLAG_HIDDEN);
            lv_label_set_text(s_pair_label,
                              pairing ? LV_EXT_STR_GET_BY_KEY(pc_pair_stop, "Stop Pairing")
                                      : LV_EXT_STR_GET_BY_KEY(pc_pair, "Pair Computer"));
            if (pairing)
            {
                lv_label_set_text(s_empty_hint, LV_EXT_STR_GET_BY_KEY(
                                                    pc_pairing,
                                                    "Pairing… add \"Skaiwalk Air\" in your "
                                                    "computer's Bluetooth settings"));
                lv_obj_set_style_text_color(s_empty_hint, lv_color_hex(0x8E8E93), 0);
                lv_obj_align(s_pair_btn, LV_ALIGN_CENTER, 0, -36);
                lv_obj_align_to(s_empty_hint, s_pair_btn, LV_ALIGN_OUT_BOTTOM_MID, 0, 18);
                if (!s_pair_timer)
                    s_pair_timer = lv_timer_create(pair_timer_cb, 1000, NULL);
            }
            else
            {
                lv_obj_add_flag(s_empty_hint, LV_OBJ_FLAG_HIDDEN);
                lv_obj_align(s_pair_btn, LV_ALIGN_CENTER, 0, 0);
            }
        }
        else
        {
            lv_obj_add_flag(s_pair_btn, LV_OBJ_FLAG_HIDDEN);
            /* Connected, nothing synced: the one line that tells the user what
               to do is enough (founder 2026-12-05: the "No windows synced yet"
               title sat on top of it). */
            lv_label_set_text(s_empty_hint, LV_EXT_STR_GET_BY_KEY(
                                                pc_tasks_hint,
                                                "Open the Skaiwalk desktop app on your computer"));
            lv_obj_set_style_text_color(s_empty_hint, lv_color_white(), 0);
            lv_obj_align(s_empty_hint, LV_ALIGN_CENTER, 0, 0);
        }
        return;
    }

    lv_obj_add_flag(s_empty_hint, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(s_pair_btn, LV_OBJ_FLAG_HIDDEN);
    lv_obj_clear_flag(s_list, LV_OBJ_FLAG_HIDDEN);
    for (int i = 0; i < n; i++)
        row_create(s_list, i, pc_link_task(i));
    lv_obj_update_layout(s_list);
    lv_obj_scroll_to_y(s_list, 0, LV_ANIM_OFF);
    list_curve(s_list);
}

static void tasks_changed_cb(void)
{
    /* At most PC_TASKS_MAX rows: cheap enough to keep built, so the page is
       already populated while it is being dragged in. */
    page_refresh();
}

/* -------------------------------------------------------------------------- */
/* over the trackpad                                                          */
/* -------------------------------------------------------------------------- */

static void ovl_y_exec_cb(void *obj, int32_t v)
{
    lv_obj_set_y((lv_obj_t *)obj, (lv_coord_t)v);
}

/* Put the page back on its tile, as if it had never left. */
static void ovl_restore(void)
{
    if (!s_ovl)
        return;
    s_ovl = s_ovl_open = s_ovl_drag = false;
    if (!s_page || !lv_obj_is_valid(s_page))
        return;
    lv_anim_del(s_page, ovl_y_exec_cb);
    lv_obj_clear_flag(s_page, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_bg_opa(s_page, LV_OPA_TRANSP, 0);
    if (s_home_parent && lv_obj_is_valid(s_home_parent))
    {
        lv_obj_set_parent(s_page, s_home_parent);
        lv_obj_set_y(s_page, 0);
    }
    else
    {
        /* Its tile went away while it was up: don't leave it on the top layer. */
        lv_obj_del(s_page);
        s_page = s_list = s_header = s_empty_hint = NULL;
        s_pair_btn = s_pair_label = NULL;
        if (s_pair_timer)
        {
            lv_timer_del(s_pair_timer);
            s_pair_timer = NULL;
        }
    }
}

static void ovl_hidden_ready_cb(lv_anim_t *a)
{
    (void)a;
    ovl_restore();
}

static void ovl_open_ready_cb(lv_anim_t *a)
{
    (void)a;
    s_ovl_open = true;
}

static void ovl_animate(lv_coord_t to, lv_anim_ready_cb_t ready)
{
    lv_anim_del(s_page, ovl_y_exec_cb);
    lv_anim_t a;
    lv_anim_init(&a);
    lv_anim_set_var(&a, s_page);
    lv_anim_set_exec_cb(&a, ovl_y_exec_cb);
    lv_anim_set_values(&a, lv_obj_get_y(s_page), to);
    lv_anim_set_time(&a, OVL_ANIM_MS);
    lv_anim_set_path_cb(&a, lv_anim_path_ease_out);
    lv_anim_set_ready_cb(&a, ready);
    lv_anim_start(&a);
}

/* Lift the page off its tile onto the top layer, parked just below the screen. */
static bool ovl_begin(void)
{
    if (s_ovl)
        return true;
    if (!s_page || !lv_obj_is_valid(s_page))
        return false;
    s_ovl = true;
    s_ovl_open = s_ovl_drag = false;
    lv_obj_set_parent(s_page, lv_layer_top());
    lv_obj_move_foreground(s_page);
    lv_obj_set_style_bg_color(s_page, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_page, LV_OPA_COVER, 0);
    lv_obj_add_flag(s_page, LV_OBJ_FLAG_CLICKABLE); /* own the empty space too */
    lv_obj_set_y(s_page, LV_VER_RES_MAX);
    page_refresh(); /* already up to date, but scrolled to the top again */
    return true;
}

static void ovl_close(bool anim)
{
    if (!s_ovl)
        return;
    pc_tasks_page_on_leave(); /* closes the computer's multitask view */
    if (anim && s_page && lv_obj_is_valid(s_page))
    {
        s_ovl_open = false;
        ovl_animate(LV_VER_RES_MAX, ovl_hidden_ready_cb);
    }
    else
    {
        ovl_restore();
    }
}

void pc_tasks_overlay_pull(int up_px, int released)
{
    if (s_ovl_open)
        return;
    if (!ovl_begin())
        return;
    if (up_px < 0)
        up_px = 0;
    if (up_px > LV_VER_RES_MAX)
        up_px = LV_VER_RES_MAX;
    if (!released)
    {
        lv_anim_del(s_page, ovl_y_exec_cb);
        lv_obj_set_y(s_page, LV_VER_RES_MAX - up_px);
        return;
    }
    if (up_px >= OVL_OPEN_PX)
    {
        LOG_I("tasks over trackpad: open");
        pc_tasks_page_on_enter(); /* same as the face's bottom page */
        ovl_animate(0, ovl_open_ready_cb);
    }
    else
    {
        ovl_animate(LV_VER_RES_MAX, ovl_hidden_ready_cb);
    }
}

void pc_tasks_overlay_close(bool anim)
{
    ovl_close(anim);
}

bool pc_tasks_overlay_open(void)
{
    return s_ovl;
}

/* Pull the open list back down from its top (or from the empty page) = close. */
static void ovl_press_cb(lv_event_t *e)
{
    if (!s_ovl_open)
        return;
    lv_event_code_t code = lv_event_get_code(e);
    lv_indev_t *indev = lv_indev_get_act();
    if (!indev)
        return;
    lv_point_t p;
    lv_indev_get_point(indev, &p);

    if (code == LV_EVENT_PRESSED)
    {
        s_ovl_press_y = p.y;
        s_ovl_drag = false;
        s_ovl_drag_ok = lv_obj_has_flag(s_list, LV_OBJ_FLAG_HIDDEN) ||
                        lv_obj_get_scroll_y(s_list) <= 0;
    }
    else if (code == LV_EVENT_PRESSING)
    {
        lv_coord_t dy = p.y - s_ovl_press_y;
        if (!s_ovl_drag && s_ovl_drag_ok && dy > OVL_SLOP_PX)
            s_ovl_drag = true;
        if (s_ovl_drag)
            lv_obj_set_y(s_page, dy > OVL_SLOP_PX ? dy - OVL_SLOP_PX : 0);
    }
    else if (code == LV_EVENT_RELEASED || code == LV_EVENT_PRESS_LOST)
    {
        if (!s_ovl_drag)
            return;
        if (lv_obj_get_y(s_page) >= OVL_CLOSE_PX)
        {
            LOG_I("tasks over trackpad: close");
            ovl_close(true);
        }
        else
        {
            ovl_animate(0, NULL);
        }
        /* s_ovl_drag stays set until the next press: it eats this press's click. */
    }
}

lv_obj_t *pc_tasks_page_create(lv_obj_t *tile)
{
    s_page = lv_obj_create(tile);
    lv_obj_remove_style_all(s_page);
    lv_obj_set_size(s_page, LV_HOR_RES_MAX, LV_VER_RES_MAX);
    lv_obj_clear_flag(s_page, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_page, LV_OBJ_FLAG_SCROLL_CHAIN_VER);

    s_header = lv_label_create(s_page);
    lv_obj_set_width(s_header, 260);
    lv_label_set_long_mode(s_header, LV_LABEL_LONG_DOT);
    lv_obj_set_style_text_align(s_header, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(s_header, LV_EXT_FONT_GET(get_system_font_size(-1)), 0);
    lv_obj_set_style_text_color(s_header, lv_color_hex(0x8E8E93), 0);
    lv_obj_align(s_header, LV_ALIGN_TOP_MID, 0, 34);
    lv_label_set_text(s_header, "");

    s_list = lv_obj_create(s_page);
    lv_obj_remove_style_all(s_list);
    lv_obj_set_size(s_list, LV_HOR_RES_MAX, LV_VER_RES_MAX - 70);
    lv_obj_align(s_list, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_set_flex_flow(s_list, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(s_list, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER,
                          LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_row(s_list, ROW_GAP, 0);
    lv_obj_set_style_pad_top(s_list, (LV_VER_RES_MAX - 70 - ROW_H) / 2, 0);
    lv_obj_set_style_pad_bottom(s_list, (LV_VER_RES_MAX - 70 - ROW_H) / 2, 0);
    lv_obj_set_scroll_dir(s_list, LV_DIR_VER);
    lv_obj_set_scroll_snap_y(s_list, LV_SCROLL_SNAP_CENTER);
    lv_obj_set_scrollbar_mode(s_list, LV_SCROLLBAR_MODE_OFF);
    /* At the top, a further downward drag chains to the tileview = back home. */
    lv_obj_add_flag(s_list, LV_OBJ_FLAG_SCROLL_CHAIN_VER);
    lv_obj_add_event_cb(s_list, list_scroll_cb, LV_EVENT_SCROLL, NULL);
    lv_obj_add_flag(s_list, LV_OBJ_FLAG_EVENT_BUBBLE);

    s_empty_hint = lv_label_create(s_page);
    lv_obj_set_width(s_empty_hint, 320);
    lv_label_set_long_mode(s_empty_hint, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_align(s_empty_hint, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(s_empty_hint, LV_EXT_FONT_GET(get_system_font_size(-1)), 0);
    lv_obj_set_style_text_color(s_empty_hint, lv_color_hex(0x8E8E93), 0);
    lv_obj_align(s_empty_hint, LV_ALIGN_CENTER, 0, 30);

    s_pair_btn = lv_obj_create(s_page);
    lv_obj_remove_style_all(s_pair_btn);
    lv_obj_set_size(s_pair_btn, LV_SIZE_CONTENT, 76);
    lv_obj_set_style_min_width(s_pair_btn, 220, 0);
    lv_obj_set_style_pad_hor(s_pair_btn, 40, 0);
    lv_obj_set_style_radius(s_pair_btn, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(s_pair_btn, lv_color_white(), 0);
    lv_obj_set_style_bg_opa(s_pair_btn, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(s_pair_btn, lv_color_hex(0xC7C7CC), LV_STATE_PRESSED);
    lv_obj_clear_flag(s_pair_btn, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_pair_btn, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_event_cb(s_pair_btn, pair_btn_cb, LV_EVENT_SHORT_CLICKED, NULL);
    s_pair_label = lv_label_create(s_pair_btn);
    lv_obj_set_style_text_font(s_pair_label, LV_EXT_FONT_GET(get_system_font_size(0)), 0);
    lv_obj_set_style_text_color(s_pair_label, lv_color_black(), 0);
    lv_obj_center(s_pair_label);

    lv_obj_add_event_cb(s_page, ovl_press_cb, LV_EVENT_ALL, NULL);
    s_home_parent = tile;
    s_ovl = s_ovl_open = false;

    pc_link_set_tasks_listener(tasks_changed_cb);
    s_active = false;
    page_refresh();
    return s_page;
}

/** Bottom page settled in view. */
void pc_tasks_page_on_enter(void)
{
    if (s_active)
        return;
    s_active = true;
    page_refresh();
    if (pc_link_connected())
    {
        pc_link_request_tasks();
        pc_link_multitask_enter();
    }
}

/** Bottom page left (settled anywhere else). */
void pc_tasks_page_on_leave(void)
{
    if (!s_active)
        return;
    s_active = false;
    pc_link_multitask_exit();
}
