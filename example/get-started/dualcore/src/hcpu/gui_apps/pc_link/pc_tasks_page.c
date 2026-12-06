/**
 * @file pc_tasks_page.c
 * @brief Lite watch OS: bottom page (1,2) = the computer's open windows.
 *
 * Pulling the watch face up opens the computer's multitask view (Task View /
 * Mission Control) and lists the same windows here as a wheel of bubbles on the
 * right edge, on a transparent page: the frosted dial fades in behind it as the
 * face slides away, the same as pulling down to the notifications (founder
 * 2026-12-06: the coloured full-page cards made the hand-off to the trackpad
 * jump). The current window's name sits at the top. Turning the wheel never
 * stops — after the last window comes the first again; tapping the centre
 * bubble brings that window to the front on the computer.
 *
 * The same page also slides up over the trackpad when its bottom bar is pulled
 * up (pc_tasks_overlay_pull): it is re-parented onto lv_layer_top() for as long
 * as it is up. There the page takes no touches, so everything left of the
 * right-edge band is still the trackpad — the cursor can click a window in the
 * computer's own multitask view while the wheel picks from the same list. The
 * header keeps naming the current window. It closes (back to the trackpad) on
 * a pick, on a second pull-up of the bottom bar, or when a trackpad click closed
 * the computer's view by itself. Swiping the face up onto this page while a
 * computer is connected lands here too (pc_tasks_overlay_open): the trackpad
 * comes up under the wheel so the cursor can click a window (founder 2026-12-06).
 */
#include <rtthread.h>
#include <string.h>
#include <math.h>
#include "lvgl.h"
#include "pc_link.h"
#include "ui_helper.h"
#include "lv_ext_resource_manager.h"
#include "arc_scroll.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define DBG_TAG "pc_tasks"
#define DBG_LVL DBG_LOG
#include <rtdbg.h>

/* Right-edge wheel: bubbles on a ring concentric with the round display. The
   centre bubble is the current window; neighbours shrink and fade toward the
   top and bottom of the ring. */
#define WHEEL_D 96            /* centre bubble diameter */
#define WHEEL_MIN_D 36        /* diameter at +-90 degrees */
#define WHEEL_LABEL_MIN_D 56  /* smaller than this: no letter */
#define WHEEL_STEP_DEG 50     /* ring angle between neighbours */
#define WHEEL_R (LV_HOR_RES / 2 - WHEEL_D / 2 - 6)
#define WHEEL_BAND 110        /* right-edge touch band, px in from the rim */

extern void app_clock_status_bar_return_home(void);

static lv_obj_t *s_page = NULL;
static lv_obj_t *s_wheel_host = NULL; /* arc_scroll's (never scrolled) list object */
static lv_obj_t *s_header = NULL;
static lv_obj_t *s_empty_hint = NULL;
static lv_obj_t *s_pair_btn = NULL;   /* no computer: white capsule, toggles pairing */
static lv_obj_t *s_pair_label = NULL;
static lv_timer_t *s_pair_timer = NULL; /* while pairing: notice connect / timeout */
static bool s_active;
static bool s_drawn_connected; /* pc_link_connected() at the last refresh */

static lv_obj_t *s_bubble[PC_TASKS_MAX];
static int s_n;              /* windows on the wheel */
static float s_wheel_pos;    /* wheel position in windows; shown modulo s_n */
static bool s_wheel_drag;    /* a finger is turning the wheel */
static arc_scroll_handle_t *s_arc = NULL;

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
static lv_timer_t *s_ovl_timer = NULL; /* open: notice a click closing the computer's view */

/* -------------------------------------------------------------------------- */
/* colours                                                                    */
/* -------------------------------------------------------------------------- */

/* Bubble palette: saturated dark tones (the instruction list's card colours).
   The same app always gets the same colour. */
static const uint32_t s_accents[] = {
    0x3556A6, 0x6B3FA0, 0x1E6B57, 0xB5601C, 0x1F7A85,
    0xA8481E, 0x4650B5, 0x2C7A55, 0xA9801B, 0x465A78,
};

static uint32_t task_accent(const pc_task_t *t)
{
    const char *k = t->app[0] ? t->app : t->title;
    uint32_t h = 2166136261u; /* FNV-1a */
    for (; *k; k++)
    {
        h ^= (uint8_t)*k;
        h *= 16777619u;
    }
    return s_accents[h % (sizeof(s_accents) / sizeof(s_accents[0]))];
}

/* First character of the app (or title), upper-cased if it is a latin letter. */
static void task_initial(const pc_task_t *t, char out[5])
{
    const char *s = t->app[0] ? t->app : t->title;
    uint8_t c = (uint8_t)s[0];
    int len = c < 0x80 ? 1 : (c >> 5) == 0x6 ? 2 : (c >> 4) == 0xE ? 3 : (c >> 3) == 0x1E ? 4 : 1;
    int i = 0;
    for (; i < len && s[i]; i++)
        out[i] = s[i];
    out[i] = '\0';
    if (len == 1 && out[0] >= 'a' && out[0] <= 'z')
        out[0] = (char)(out[0] - 'a' + 'A');
}

/* -------------------------------------------------------------------------- */
/* picking a window                                                           */
/* -------------------------------------------------------------------------- */

static void pick(int index)
{
    LOG_I("pick window %d", index);
    if (s_ovl)
    {
        if (s_ovl_drag)
            return; /* that press was a pull-down, not a pick */
        pc_link_pick_task(index);
        pc_tasks_overlay_close(true); /* over the trackpad: back to the trackpad */
        return;
    }
    pc_link_pick_task(index);
    /* The window is now in front on the computer; drop back to the face. */
    app_clock_status_bar_return_home();
}

/* -------------------------------------------------------------------------- */
/* right-edge wheel                                                           */
/* -------------------------------------------------------------------------- */

/* Offset of window i from the wheel centre, in windows, wrapped to the nearest
   copy around the ring: (-n/2, n/2]. */
static float wheel_offset(int i)
{
    float d = (float)i - s_wheel_pos;
    if (s_n < 2)
        return d;
    float n = (float)s_n;
    d = fmodf(d, n);
    if (d <= -n / 2)
        d += n;
    else if (d > n / 2)
        d -= n;
    return d;
}

static int wheel_index(float pos)
{
    if (s_n <= 0)
        return 0;
    int i = (int)floorf(pos + 0.5f) % s_n;
    return i < 0 ? i + s_n : i;
}

static void wheel_render(void)
{
    const lv_coord_t cx = LV_HOR_RES / 2, cy = LV_VER_RES / 2;
    for (int i = 0; i < s_n; i++)
    {
        lv_obj_t *b = s_bubble[i];
        if (!b || !lv_obj_is_valid(b))
            continue;
        float d = wheel_offset(i);
        float deg = d * WHEEL_STEP_DEG;
        if (deg < -90.0f || deg > 90.0f)
        {
            lv_obj_add_flag(b, LV_OBJ_FLAG_HIDDEN);
            continue;
        }
        float k = 1.0f - fabsf(deg) / 90.0f; /* 1 at the centre, 0 at the poles */
        float rad = deg * (float)M_PI / 180.0f;
        lv_coord_t dia = (lv_coord_t)(WHEEL_MIN_D + (WHEEL_D - WHEEL_MIN_D) * k);
        lv_coord_t x = cx + (lv_coord_t)(WHEEL_R * cosf(rad));
        lv_coord_t y = cy + (lv_coord_t)(WHEEL_R * sinf(rad));
        lv_obj_clear_flag(b, LV_OBJ_FLAG_HIDDEN);
        lv_obj_set_size(b, dia, dia);
        lv_obj_set_pos(b, x - dia / 2, y - dia / 2);
        lv_obj_set_style_bg_opa(b, (lv_opa_t)(90 + 165 * k), 0);
        lv_obj_set_style_border_opa(b, fabsf(d) < 0.5f ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
        lv_obj_t *l = lv_obj_get_child(b, 0);
        if (l)
        {
            if (dia < WHEEL_LABEL_MIN_D)
                lv_obj_add_flag(l, LV_OBJ_FLAG_HIDDEN);
            else
                lv_obj_clear_flag(l, LV_OBJ_FLAG_HIDDEN);
        }
    }
}

/* The header names the wheel's current window. */
static void header_update(void)
{
    if (!s_header || !lv_obj_is_valid(s_header) || s_n <= 0)
        return;
    const pc_task_t *t = pc_link_task(wheel_index(s_wheel_pos));
    if (!t)
        return;
    lv_label_set_text(s_header, t->app[0] ? t->app : t->title);
    lv_obj_clear_flag(s_header, LV_OBJ_FLAG_HIDDEN);
}

static void arc_drag_cb(lv_coord_t delta_px, void *ctx)
{
    (void)ctx;
    if (s_n < 1)
        return;
    s_wheel_drag = true;
    s_wheel_pos += (float)delta_px / 256.0f; /* 256 px per window, see arc config */
    wheel_render();
    header_update();
}

static lv_obj_t *arc_snap_cb(void *ctx)
{
    (void)ctx;
    s_wheel_pos = floorf(s_wheel_pos + 0.5f);
    wheel_render();
    header_update();
    s_wheel_drag = false;
    return NULL; /* nothing for arc_scroll to scroll into view */
}

/* Tap in the right band: the centre bubble opens its window, any other bubble
   turns the wheel to it. */
static lv_obj_t *arc_tap_cb(lv_point_t p, void *ctx)
{
    (void)ctx;
    for (int i = 0; i < s_n; i++)
    {
        lv_obj_t *b = s_bubble[i];
        if (!b || lv_obj_has_flag(b, LV_OBJ_FLAG_HIDDEN))
            continue;
        lv_area_t a;
        lv_obj_get_coords(b, &a);
        if (!_lv_area_is_point_on(&a, &p, 0))
            continue;
        float d = wheel_offset(i);
        if (fabsf(d) < 0.5f)
        {
            pick(i);
            return NULL;
        }
        s_wheel_pos = floorf(s_wheel_pos + d + 0.5f);
        wheel_render();
        header_update();
        return NULL;
    }
    return NULL;
}

static lv_obj_t *bubble_create(int index, const pc_task_t *t)
{
    lv_obj_t *b = lv_obj_create(s_page);
    lv_obj_remove_style_all(b);
    lv_obj_set_style_radius(b, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(b, lv_color_hex(task_accent(t)), 0);
    lv_obj_set_style_border_color(b, lv_color_white(), 0);
    lv_obj_set_style_border_width(b, 3, 0);
    lv_obj_clear_flag(b, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(b, LV_OBJ_FLAG_HIDDEN);

    char ch[5];
    task_initial(t, ch);
    lv_obj_t *l = lv_label_create(b);
    lv_obj_set_style_text_font(l, LV_EXT_FONT_GET(get_system_font_size(3)), 0);
    lv_obj_set_style_text_color(l, lv_color_white(), 0);
    lv_label_set_text(l, ch);
    lv_obj_center(l);
    (void)index;
    return b;
}

static void wheel_clear(void)
{
    for (int i = 0; i < PC_TASKS_MAX; i++)
    {
        if (s_bubble[i] && lv_obj_is_valid(s_bubble[i]))
            lv_obj_del(s_bubble[i]);
        s_bubble[i] = NULL;
    }
}

static void wheel_show(int n, int start)
{
    wheel_clear();
    s_n = n;
    for (int i = 0; i < n; i++)
        s_bubble[i] = bubble_create(i, pc_link_task(i));
    s_wheel_pos = (float)start;
    s_wheel_drag = false;
    wheel_render();
    header_update();
    if (s_arc)
        arc_scroll_bring_to_front(s_arc);
}

static void wheel_hide(void)
{
    wheel_clear();
    s_n = 0;
}

/* -------------------------------------------------------------------------- */
/* page                                                                       */
/* -------------------------------------------------------------------------- */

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

/* Rebuild from the latest list. `keep` = stay on the same window index if it is
   still there (a refresh while the page is open must not jump to the top). */
static void page_refresh_ex(bool keep)
{
    if (!s_page || !lv_obj_is_valid(s_page))
        return;
    int start = (keep && s_n > 0) ? wheel_index(s_wheel_pos) : 0;

    bool connected = pc_link_connected();
    s_drawn_connected = connected;
    int n = connected ? pc_link_task_count() : 0;
    if (n > PC_TASKS_MAX)
        n = PC_TASKS_MAX;
    {
        const char *name = pc_link_name();
        lv_label_set_text(s_header, connected && name && name[0] ? name : "");
        /* The pill has a fixed width: no text = no empty dark bar. */
        if (connected && name && name[0])
            lv_obj_clear_flag(s_header, LV_OBJ_FLAG_HIDDEN);
        else
            lv_obj_add_flag(s_header, LV_OBJ_FLAG_HIDDEN);
    }

    if (n == 0)
    {
        wheel_hide();
        if (s_arc)
            arc_scroll_set_enabled(s_arc, false);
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
            /* Connected, no window list (the desktop app is not running): nothing
               in the middle — this page lands on the trackpad, and the trackpad
               plus the computer's own multitask view still work without the app
               (founder 2026-12-06: no "open the desktop app" line there). */
            lv_obj_add_flag(s_pair_btn, LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(s_empty_hint, LV_OBJ_FLAG_HIDDEN);
        }
        return;
    }

    lv_obj_add_flag(s_empty_hint, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(s_pair_btn, LV_OBJ_FLAG_HIDDEN);
    if (start >= n)
        start = n - 1;
    wheel_show(n, start);
    if (s_arc)
        arc_scroll_set_enabled(s_arc, true);
    lv_obj_move_foreground(s_header);
}

static void page_refresh(void)
{
    page_refresh_ex(true);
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
    if (s_ovl_timer)
    {
        lv_timer_del(s_ovl_timer);
        s_ovl_timer = NULL;
    }
    if (!s_page || !lv_obj_is_valid(s_page))
        return;
    lv_anim_del(s_page, ovl_y_exec_cb);
    if (s_home_parent && lv_obj_is_valid(s_home_parent))
    {
        lv_obj_set_parent(s_page, s_home_parent);
        lv_obj_set_y(s_page, 0);
        page_refresh_ex(false); /* back on the first window for the next visit */
    }
    else
    {
        /* Its tile went away while it was up: don't leave it on the top layer. */
        lv_obj_del(s_page);
        s_page = s_wheel_host = s_header = s_empty_hint = NULL;
        s_pair_btn = s_pair_label = NULL;
        s_arc = NULL; /* freed with its overlay */
        memset(s_bubble, 0, sizeof(s_bubble));
        s_n = 0;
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

/* Open: a trackpad click into the computer's multitask view closes that view on
   the computer; follow it (no Esc: pc_link knows the view is already gone). */
static void ovl_timer_cb(lv_timer_t *t)
{
    (void)t;
    if (s_ovl_open && pc_link_multitask_dismissed())
    {
        LOG_I("tasks over trackpad: closed by a click on the computer");
        pc_tasks_overlay_close(true);
    }
}

static void ovl_open_ready_cb(lv_anim_t *a)
{
    (void)a;
    s_ovl_open = true;
    if (!s_ovl_timer)
        s_ovl_timer = lv_timer_create(ovl_timer_cb, 200, NULL);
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
    /* lv_obj_create() leaves the page CLICKABLE: it then took every centre drag
       and its pull-down handler slid the wheel with the finger. */
    lv_obj_clear_flag(s_page, LV_OBJ_FLAG_CLICKABLE);
    /* Transparent and not clickable: outside the wheel band every touch falls
       through the top layer to the trackpad underneath. */
    lv_obj_set_y(s_page, LV_VER_RES_MAX);
    page_refresh_ex(false); /* already up to date, but back on the first window */
    return true;
}

void pc_tasks_overlay_close(bool anim)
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

/* Straight up, no pull (the face's bottom page settled while a computer is
   connected): the touchpad is already under it, the page is already full-screen
   where the tile left it, so it just stays put. */
void pc_tasks_overlay_open(void)
{
    if (s_ovl_open || !ovl_begin())
        return;
    LOG_I("tasks over trackpad: open from the face");
    pc_tasks_page_on_enter();
    lv_anim_del(s_page, ovl_y_exec_cb);
    lv_obj_set_y(s_page, 0);
    ovl_open_ready_cb(NULL);
}

void pc_tasks_overlay_pull(int up_px, int released)
{
    if (s_ovl_open)
    {
        /* The bottom bar stays reachable under the wheel: pulling it up again
           puts the list away (the computer's view with it). */
        if (released && up_px >= OVL_OPEN_PX)
            pc_tasks_overlay_close(true);
        return;
    }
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

/* Pull-down-to-close for the full-page list. Over the trackpad the page is not
   clickable (wheel only), so this never fires there; kept for a clickable page. */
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
        s_ovl_drag_ok = true;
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
            pc_tasks_overlay_close(true);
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

    /* arc_scroll wants a list object; the wheel never scrolls it. */
    s_wheel_host = lv_obj_create(s_page);
    lv_obj_remove_style_all(s_wheel_host);
    lv_obj_set_size(s_wheel_host, LV_HOR_RES_MAX, LV_VER_RES_MAX);
    lv_obj_clear_flag(s_wheel_host, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_flag(s_wheel_host, LV_OBJ_FLAG_EVENT_BUBBLE);

    s_header = lv_label_create(s_page);
    lv_obj_set_width(s_header, 260);
    lv_label_set_long_mode(s_header, LV_LABEL_LONG_DOT);
    lv_obj_set_style_text_align(s_header, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(s_header, LV_EXT_FONT_GET(get_system_font_size(-1)), 0);
    lv_obj_set_style_text_color(s_header, lv_color_white(), 0);
    lv_obj_set_style_text_opa(s_header, LV_OPA_70, 0);
    lv_obj_align(s_header, LV_ALIGN_TOP_MID, 0, 34);
    lv_obj_clear_flag(s_header, LV_OBJ_FLAG_CLICKABLE);
    /* Dim pill: reads over the frosted dial and over the trackpad alike. */
    lv_obj_set_style_bg_color(s_header, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_header, LV_OPA_60, 0);
    lv_obj_set_style_radius(s_header, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_pad_ver(s_header, 6, 0);
    lv_label_set_text(s_header, "");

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

    /* Right-edge band: turning it turns the wheel (no ends), tapping a bubble
       goes to that window. 256 px per WHEEL_STEP_DEG = one window per bubble
       step, so the bubble under the finger stays under the finger. */
    {
        arc_scroll_config_t cfg;
        memset(&cfg, 0, sizeof(cfg));
        cfg.parent = s_page;
        cfg.list = s_wheel_host; /* required by arc_scroll_create; drag_cb mode never scrolls it */
        cfg.slot_height_px = 256;
        cfg.slot_angle_deg = WHEEL_STEP_DEG;
        cfg.band_thickness = WHEEL_BAND;
        cfg.lock_ancestors = true;
        cfg.tap_cb = arc_tap_cb;
        cfg.snap_cb = arc_snap_cb;
        cfg.drag_cb = arc_drag_cb;
        s_arc = arc_scroll_create(&cfg);
        if (s_arc)
            arc_scroll_set_enabled(s_arc, false);
    }

    lv_obj_add_event_cb(s_page, ovl_press_cb, LV_EVENT_ALL, NULL);
    s_home_parent = tile;
    s_ovl = s_ovl_open = false;

    /* At most PC_TASKS_MAX windows: cheap enough to rebuild on every new list,
       so the page is already populated while it is being dragged in. */
    pc_link_set_tasks_listener(page_refresh);
    s_active = false;
    page_refresh_ex(false);
    return s_page;
}

/** Face being dragged toward this page: a computer that came or went without a
    list arriving (no desktop app = no list = no refresh) would otherwise still
    show the old state while the page slides in. Cheap when nothing changed. */
void pc_tasks_page_sync(void)
{
    if (s_page && !s_ovl && pc_link_connected() != s_drawn_connected)
        page_refresh_ex(false);
}

/** Bottom page settled in view. */
void pc_tasks_page_on_enter(void)
{
    if (s_active)
        return;
    s_active = true;
    page_refresh_ex(false);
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
