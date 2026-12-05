/**
 * @file pc_tasks_page.c
 * @brief Lite watch OS: bottom page (1,2) = the computer's open windows.
 *
 * Pulling the watch face up opens the computer's multitask view (Task View /
 * Mission Control) and lists the same windows here as a curved, centre-snapping
 * list in the instruction-list style. Tapping a row brings that window to the
 * front on the computer; leaving the page closes the multitask view again.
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
static lv_obj_t *s_empty = NULL;
static lv_obj_t *s_empty_hint = NULL;
static bool s_active;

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
    lv_obj_add_flag(row, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLL_CHAIN_VER);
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
        lv_obj_clear_flag(s_empty, LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(s_empty_hint, LV_OBJ_FLAG_HIDDEN);
        if (!connected)
        {
            lv_label_set_text(s_empty, LV_EXT_STR_GET_BY_KEY(pc_not_connected,
                                                             "Computer not connected"));
            lv_label_set_text(s_empty_hint, LV_EXT_STR_GET_BY_KEY(
                                                pc_pair_hint, "Control Center > Pair Computer"));
        }
        else
        {
            lv_label_set_text(s_empty, LV_EXT_STR_GET_BY_KEY(pc_tasks_empty,
                                                             "No windows synced yet"));
            lv_label_set_text(s_empty_hint, LV_EXT_STR_GET_BY_KEY(
                                                pc_tasks_hint,
                                                "Open the Skaiwalk desktop app on your computer"));
        }
        return;
    }

    lv_obj_add_flag(s_empty, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(s_empty_hint, LV_OBJ_FLAG_HIDDEN);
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

    s_empty = lv_label_create(s_page);
    lv_obj_set_width(s_empty, 340);
    lv_obj_set_style_text_align(s_empty, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(s_empty, LV_EXT_FONT_GET(get_system_font_size(0)), 0);
    lv_obj_set_style_text_color(s_empty, lv_color_white(), 0);
    lv_obj_align(s_empty, LV_ALIGN_CENTER, 0, -24);

    s_empty_hint = lv_label_create(s_page);
    lv_obj_set_width(s_empty_hint, 320);
    lv_label_set_long_mode(s_empty_hint, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_align(s_empty_hint, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(s_empty_hint, LV_EXT_FONT_GET(get_system_font_size(-1)), 0);
    lv_obj_set_style_text_color(s_empty_hint, lv_color_hex(0x8E8E93), 0);
    lv_obj_align(s_empty_hint, LV_ALIGN_CENTER, 0, 30);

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
