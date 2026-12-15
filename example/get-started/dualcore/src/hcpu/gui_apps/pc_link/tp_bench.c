/**
 * tp_bench.c - touchpad -> computer cursor latency bench (lite OS, real watch).
 *
 * The watch firmware has no shell, so the computer drives it over BLE: with
 * TP_LATENCY_BENCH set to 1 a diagnostic GATT service (ble_pc_link_svc.c)
 * takes 'g' = go and 'x' = leave the touchpad, and its read returns
 * tp_bench_status(). On 'g' the bench (a wrapper around the touch indev's
 * read_cb) feeds the REAL input path (LVGL indev -> touchpad page -> BLE HID)
 * a synthetic finger:
 *   1. swipe up from the bottom edge = open the PC touchpad page;
 *   2. TPB_STROKES horizontal drags across the pad, alternating direction.
 * Each stroke logs (LOG_W, the level this build prints) its start/end and the
 * HID move-path counters + the computer link's connection interval, so a host
 * script can line the strokes up with the cursor it samples on the computer
 * (tools: project/hcpu/_tp_bench_host.py, project/hcpu/_tp_diag.ps1).
 *
 * 'u' = UI stress instead: TPB_UI_CYCLES times pull the notification page down
 * and push it back up, then tap the bare face once (must open the touchpad).
 * The status read carries heap / PSRAM image-heap levels, so a leak in the draw
 * path shows up as a falling "pa" (tools: project/hcpu/_ui_stress.ps1).
 *
 * 'w' = face widget check list: swipe the strip to the first check list card, tap
 * it (detail page), tap row 0 twice (tick, untick) and close the page; the status
 * read reports each step (tools: project/hcpu/_widget_check.ps1).
 *
 * Default 0: nothing here is compiled into a normal build.
 */
#include <rtthread.h>
#include "pc_link.h" /* TP_LATENCY_BENCH */

#if TP_LATENCY_BENCH
#include "lvgl.h"

#define DBG_TAG "tp.bench"
#define DBG_LVL DBG_LOG
#include <rtdbg.h>

#define TPB_SETTLE_MS     300  /* after 'g', before the swipe up */
#define TPB_OPEN_MS       400  /* swipe-up duration */
#define TPB_AFTER_OPEN_MS 1500
#define TPB_STROKES       10
#define TPB_STROKE_MS     800  /* finger moving */
#define TPB_GAP_MS        900  /* finger up between strokes */
#define TPB_X0            110
#define TPB_X1            356
#define TPB_Y             233

extern bool lv_top_panel_mouse_mode(void);
extern void ble_hid_mouse_move_stats(uint32_t *calls, uint32_t *sent, uint32_t *full);
extern uint16_t ble_app_link_interval(uint8_t conn_idx);
extern bool ble_app_link_param_info(uint8_t conn_idx, uint16_t *intv, uint16_t *lat,
                                    uint16_t *intv_max, uint8_t *updates);
extern bool accel_service_subscribed(void);
extern void ble_app_phone_link_info(uint8_t *idx, uint16_t *intv, uint16_t *lat, uint8_t *perf,
                                    uint32_t *tx_bytes, uint32_t *rx_bytes);
extern uint8_t peripheral_imu_demand_get(void);

typedef enum { TPB_WAIT, TPB_OPEN, TPB_AFTER_OPEN, TPB_STROKE, TPB_GAP, TPB_DONE } tpb_phase_t;

static void (*s_orig_read)(lv_indev_drv_t *, lv_indev_data_t *);
static tpb_phase_t s_phase = TPB_WAIT;
static uint32_t s_phase_t0;   /* lv_tick at phase start */
static uint32_t s_conn_t0;    /* lv_tick the computer link was first seen up */
static int s_stroke;
static uint32_t s_c0, s_s0, s_f0; /* move counters at stroke start */
static volatile bool s_go;    /* BLE task -> GUI: start a run */
static volatile bool s_leave; /* BLE task -> GUI: leave the touchpad */
static volatile uint8_t s_runs; /* runs finished */
static uint32_t s_last_mv, s_last_tx, s_last_full; /* last stroke */

/* ---- 'u': notification page pull-down stress + face tap ---- */
#define TPB_UI_CYCLES   60
#define TPB_UI_DRAG_MS  300
#define TPB_UI_REST_MS  700
#define TPB_UI_BOTTOM   462 /* pushed up from the edge: a card would take a drag on itself */
#define TPB_UI_TAP_MS   90
#define TPB_UI_TAP_WAIT 1500

typedef enum { UI_OFF, UI_DOWN, UI_DOWN_REST, UI_UP, UI_UP_REST, UI_TAP, UI_TAP_REST } ui_phase_t;

extern struct rt_memheap app_image_psram_memheap;
extern int app_cache_has_deferred(void);
extern bool clock_main_page_is_home(void);

static volatile bool s_ui_go;
static ui_phase_t s_ui = UI_OFF;
static uint32_t s_ui_t0;
static uint16_t s_ui_cycle, s_ui_opened, s_ui_closed;
static int8_t s_ui_tap = -1;       /* -1 not run, 0 touchpad stayed shut, 1 opened */
static uint32_t s_psram_min = UINT32_MAX;
static int s_defer_max;

static void ui_phase(ui_phase_t p)
{
    s_ui = p;
    s_ui_t0 = lv_tick_get();
}

/* A lift is reported at (0,0), exactly like the FT3168 driver does: code that reads
   the point on RELEASED must fail here too, not only under a real finger. */
static void ui_finger(lv_indev_data_t *data, int y, bool down)
{
    data->point.x = down ? TPB_Y : 0;
    data->point.y = (lv_coord_t)(down ? y : 0);
    data->state = down ? LV_INDEV_STATE_PRESSED : LV_INDEV_STATE_RELEASED;
}

/* Returns true when the stress owns this read (data filled). */
static bool ui_stress_read(lv_indev_data_t *data)
{
    int deferred = app_cache_has_deferred();
    if (deferred > s_defer_max)
        s_defer_max = deferred;
    if (app_image_psram_memheap.available_size < s_psram_min)
        s_psram_min = app_image_psram_memheap.available_size;

    if (s_ui_go)
    {
        s_ui_go = false;
        s_ui_cycle = s_ui_opened = s_ui_closed = 0;
        s_ui_tap = -1;
        ui_phase(UI_DOWN);
    }
    if (s_ui == UI_OFF)
        return false;

    lv_disp_trig_activity(NULL);
    uint32_t el = lv_tick_get() - s_ui_t0;
    int step = (int)(300 * LV_MIN(el, TPB_UI_DRAG_MS) / TPB_UI_DRAG_MS);
    switch (s_ui)
    {
    case UI_DOWN:
        ui_finger(data, 120 + step, el < TPB_UI_DRAG_MS);
        if (el >= TPB_UI_DRAG_MS)
            ui_phase(UI_DOWN_REST);
        break;
    case UI_DOWN_REST:
        ui_finger(data, 420, false);
        if (el >= TPB_UI_REST_MS)
        {
            s_ui_opened += !clock_main_page_is_home();
            ui_phase(UI_UP);
        }
        break;
    case UI_UP:
        ui_finger(data, TPB_UI_BOTTOM - step, el < TPB_UI_DRAG_MS);
        if (el >= TPB_UI_DRAG_MS)
            ui_phase(UI_UP_REST);
        break;
    case UI_UP_REST:
        ui_finger(data, TPB_UI_BOTTOM - 300, false);
        if (el >= TPB_UI_REST_MS)
        {
            s_ui_closed += clock_main_page_is_home();
            ui_phase(++s_ui_cycle < TPB_UI_CYCLES ? UI_DOWN : UI_TAP);
        }
        break;
    case UI_TAP:
        ui_finger(data, 200, el < TPB_UI_TAP_MS);
        if (el >= TPB_UI_TAP_MS)
            ui_phase(UI_TAP_REST);
        break;
    default: /* UI_TAP_REST */
        ui_finger(data, 200, false);
        if (el >= TPB_UI_TAP_WAIT)
        {
            s_ui_tap = lv_top_panel_mouse_mode();
            ui_phase(UI_OFF);
        }
        break;
    }
    return true;
}

/* ---- 'w': face widget check list ---- */
#include "face_widget.h"

#define WG_SWIPE_MS   250
#define WG_TAP_MS     90
#define WG_REST_MS    700
#define WG_DETAIL_MS  2500 /* the phone answers {"detail"} with the full list */
#define WG_MAX_SWIPES 6

typedef enum
{
    WG_OFF,
    WG_SWIPE,
    WG_SWIPE_REST,
    WG_OPEN,
    WG_OPEN_REST,
    WG_TICK,
    WG_TICK_REST,
    WG_UNTICK,
    WG_UNTICK_REST,
    WG_CLOSE,
    WG_CLOSE_REST,
    WG_DONE,
    WG_FAIL,
} wg_phase_t;

static volatile bool s_wg_go;
static wg_phase_t s_wg = WG_OFF;
static uint32_t s_wg_t0;
static int s_wg_swipes;
static lv_point_t s_wg_pt;
/* Results: page reached, detail opened, rows, row 0 before / after tick / after untick,
   toggles sent by the tick + untick, page closed, where it failed (phase). */
static int s_wg_page = -1, s_wg_open = -1, s_wg_rows = -1, s_wg_d0 = -1, s_wg_d1 = -1, s_wg_d2 = -1;
static int s_wg_sent = -1, s_wg_closed = -1, s_wg_fail = 0;
static int s_wg_toggles0;

static void wg_phase(wg_phase_t p)
{
    s_wg = p;
    s_wg_t0 = lv_tick_get();
}

static void wg_fail(void)
{
    s_wg_fail = (int)s_wg;
    LOG_W("TPB widget check failed in phase %d", s_wg_fail);
    wg_phase(WG_FAIL);
}

/* Finger at (x, y); a lift reports (0,0) like the FT3168 driver. */
static void wg_finger(lv_indev_data_t *data, lv_coord_t x, lv_coord_t y, bool down)
{
    data->point.x = down ? x : 0;
    data->point.y = down ? y : 0;
    data->state = down ? LV_INDEV_STATE_PRESSED : LV_INDEV_STATE_RELEASED;
}

/* A tap at s_wg_pt for WG_TAP_MS, then lift; true while the finger is (still) down. */
static bool wg_tap(lv_indev_data_t *data, uint32_t el)
{
    wg_finger(data, s_wg_pt.x, s_wg_pt.y, el < WG_TAP_MS);
    return el < WG_TAP_MS;
}

static bool widget_check_read(lv_indev_data_t *data)
{
    if (s_wg_go)
    {
        s_wg_go = false;
        s_wg_swipes = 0;
        s_wg_page = s_wg_open = s_wg_rows = s_wg_d0 = s_wg_d1 = s_wg_d2 = -1;
        s_wg_sent = s_wg_closed = -1;
        s_wg_fail = 0;
        wg_phase(WG_SWIPE);
        if (face_widget_bench_check_page() < 0 || !face_widget_bench_strip_point(&s_wg_pt))
            wg_fail(); /* no check list card on the strip, or the face is not showing */
    }
    if (s_wg == WG_OFF || s_wg == WG_DONE || s_wg == WG_FAIL)
        return false;

    lv_disp_trig_activity(NULL);
    uint32_t el = lv_tick_get() - s_wg_t0;
    switch (s_wg)
    {
    case WG_SWIPE:
        if (face_widget_bench_page() == face_widget_bench_check_page())
        {
            s_wg_page = face_widget_bench_page();
            wg_phase(WG_OPEN);
            wg_finger(data, 0, 0, false);
            break;
        }
        if (s_wg_swipes >= WG_MAX_SWIPES)
        {
            wg_fail();
            break;
        }
        {
            /* Leftward drag across the strip: next card. */
            int off = (int)(200 * LV_MIN(el, WG_SWIPE_MS) / WG_SWIPE_MS);
            wg_finger(data, (lv_coord_t)(s_wg_pt.x + 100 - off), s_wg_pt.y, el < WG_SWIPE_MS);
        }
        if (el >= WG_SWIPE_MS)
        {
            s_wg_swipes++;
            wg_phase(WG_SWIPE_REST);
        }
        break;
    case WG_SWIPE_REST:
        wg_finger(data, 0, 0, false);
        if (el >= WG_REST_MS)
            wg_phase(WG_SWIPE);
        break;
    case WG_OPEN:
        if (!wg_tap(data, el))
            wg_phase(WG_OPEN_REST);
        break;
    case WG_OPEN_REST:
        wg_finger(data, 0, 0, false);
        if (el >= WG_DETAIL_MS)
        {
            s_wg_open = face_widget_bench_detail_open();
            s_wg_rows = face_widget_bench_detail_rows();
            s_wg_d0 = face_widget_bench_row_done(0);
            s_wg_toggles0 = face_widget_bench_toggles();
            if (s_wg_open != 1 || s_wg_rows < 1 || !face_widget_bench_row_point(0, &s_wg_pt))
                wg_fail();
            else
                wg_phase(WG_TICK);
        }
        break;
    case WG_TICK:
        if (!wg_tap(data, el))
            wg_phase(WG_TICK_REST);
        break;
    case WG_TICK_REST:
        wg_finger(data, 0, 0, false);
        if (el >= WG_REST_MS)
        {
            s_wg_d1 = face_widget_bench_row_done(0);
            (void)face_widget_bench_row_point(0, &s_wg_pt);
            wg_phase(WG_UNTICK);
        }
        break;
    case WG_UNTICK:
        if (!wg_tap(data, el))
            wg_phase(WG_UNTICK_REST);
        break;
    case WG_UNTICK_REST:
        wg_finger(data, 0, 0, false);
        if (el >= WG_REST_MS)
        {
            s_wg_d2 = face_widget_bench_row_done(0);
            s_wg_sent = face_widget_bench_toggles() - s_wg_toggles0;
            if (!face_widget_bench_close_point(&s_wg_pt))
                wg_fail();
            else
                wg_phase(WG_CLOSE);
        }
        break;
    case WG_CLOSE:
        if (!wg_tap(data, el))
            wg_phase(WG_CLOSE_REST);
        break;
    default: /* WG_CLOSE_REST */
        wg_finger(data, 0, 0, false);
        if (el >= WG_REST_MS)
        {
            s_wg_closed = !face_widget_bench_detail_open();
            LOG_W("TPB widget check page=%d open=%d rows=%d done %d->%d->%d sent=%d closed=%d",
                  s_wg_page, s_wg_open, s_wg_rows, s_wg_d0, s_wg_d1, s_wg_d2, s_wg_sent, s_wg_closed);
            wg_phase(WG_DONE);
        }
        break;
    }
    return true;
}

static void phase(tpb_phase_t p)
{
    s_phase = p;
    s_phase_t0 = lv_tick_get();
}

static void log_link(const char *what)
{
    uint8_t idx = pc_link_conn_idx();
    uint16_t iv = ble_app_link_interval(idx);
    LOG_W("TPB %s link=%d intv=%d.%02dms mouse_mode=%d", what, idx, iv * 125 / 100,
          iv * 125 % 100, lv_top_panel_mouse_mode());
}

/* Returns true when the bench owns this read (data filled). */
static bool bench_read(lv_indev_data_t *data)
{
    uint32_t now = lv_tick_get();
    uint32_t el = now - s_phase_t0;

    switch (s_phase)
    {
    case TPB_WAIT:
        /* Keep the screen on: once it sleeps the GUI thread - and this
           read_cb - stops, and a 'g' from the computer would go unanswered. */
        lv_disp_trig_activity(NULL);
        if (!s_go || !pc_link_connected())
        {
            s_conn_t0 = 0;
            return false;
        }
        if (s_conn_t0 == 0)
            s_conn_t0 = now ? now : 1;
        if (now - s_conn_t0 < TPB_SETTLE_MS)
            return false;
        s_go = false;
        log_link("open");
        phase(TPB_OPEN);
        el = 0;
        /* fall through */
    case TPB_OPEN:
        if (el < TPB_OPEN_MS)
        {
            data->point.x = TPB_Y;
            data->point.y = (lv_coord_t)(440 - (int)(410 * el / TPB_OPEN_MS));
            data->state = LV_INDEV_STATE_PRESSED;
            return true;
        }
        phase(TPB_AFTER_OPEN);
        data->point.x = TPB_Y;
        data->point.y = 30;
        data->state = LV_INDEV_STATE_RELEASED;
        return true;

    case TPB_AFTER_OPEN:
        if (el < TPB_AFTER_OPEN_MS)
        {
            data->state = LV_INDEV_STATE_RELEASED;
            return true;
        }
        log_link("ready");
        s_stroke = 0;
        phase(TPB_GAP);
        s_phase_t0 -= TPB_GAP_MS; /* start the first stroke right away */
        data->state = LV_INDEV_STATE_RELEASED;
        return true;

    case TPB_GAP:
        if (el < TPB_GAP_MS)
        {
            data->state = LV_INDEV_STATE_RELEASED;
            return true;
        }
        if (s_stroke >= TPB_STROKES)
        {
            log_link("done");
            s_runs++;
            phase(TPB_WAIT); /* ready for the next 'g' */
            return false;
        }
        ble_hid_mouse_move_stats(&s_c0, &s_s0, &s_f0);
        LOG_W("TPB stroke %d start dir=%d", s_stroke, (s_stroke & 1) ? -1 : 1);
        phase(TPB_STROKE);
        el = 0;
        /* fall through */
    case TPB_STROKE:
        if (el < TPB_STROKE_MS)
        {
            int span = TPB_X1 - TPB_X0;
            int off = (int)(span * el / TPB_STROKE_MS);
            data->point.x = (lv_coord_t)((s_stroke & 1) ? TPB_X1 - off : TPB_X0 + off);
            data->point.y = TPB_Y;
            data->state = LV_INDEV_STATE_PRESSED;
            return true;
        }
        {
            uint32_t c, s, f;
            ble_hid_mouse_move_stats(&c, &s, &f);
            uint8_t idx = pc_link_conn_idx();
            uint16_t iv = ble_app_link_interval(idx);
            s_last_mv = c - s_c0;
            s_last_tx = s - s_s0;
            s_last_full = f - s_f0;
            LOG_W("TPB stroke %d end moves=%lu sent=%lu txfull=%lu intv=%d.%02dms", s_stroke,
                  (unsigned long)(c - s_c0), (unsigned long)(s - s_s0),
                  (unsigned long)(f - s_f0), iv * 125 / 100, iv * 125 % 100);
        }
        s_stroke++;
        phase(TPB_GAP);
        data->point.x = (s_stroke & 1) ? TPB_X1 : TPB_X0;
        data->point.y = TPB_Y;
        data->state = LV_INDEV_STATE_RELEASED;
        return true;

    case TPB_DONE:
    default:
        return false;
    }
}

static void bench_read_cb(lv_indev_drv_t *drv, lv_indev_data_t *data)
{
    /* Always run the real driver so its state stays current. */
    s_orig_read(drv, data);
    data->continue_reading = false;
    if (s_leave)
    {
        s_leave = false;
        if (lv_top_panel_mouse_mode())
            pc_touchpad_bench_leave();
    }
    if (!widget_check_read(data) && !ui_stress_read(data))
        (void)bench_read(data);
}

void tp_bench_cmd(uint8_t cmd)
{
    if (cmd == 'g')
        s_go = true;
    else if (cmd == 'x')
        s_leave = true;
    else if (cmd == 'u')
        s_ui_go = true;
    else if (cmd == 'w')
        s_wg_go = true;
    LOG_W("TPB cmd %c", cmd);
}

int tp_bench_status(char *buf, int cap)
{
    uint8_t idx = pc_link_conn_idx();
    uint16_t iv = 0, lat = 0, mx = 0;
    uint8_t upd = 0;
    if (idx != 0xFF)
        (void)ble_app_link_param_info(idx, &iv, &lat, &mx, &upd);
    uint32_t c, s, f;
    ble_hid_mouse_move_stats(&c, &s, &f);
    uint8_t p_idx, p_perf;
    uint16_t p_iv, p_lat;
    uint32_t p_tx, p_rx;
    ble_app_phone_link_info(&p_idx, &p_iv, &p_lat, &p_perf, &p_tx, &p_rx);
    int n = rt_snprintf(buf, cap,
                       "{\"pc\":%d,\"iv\":%d,\"lat\":%d,\"max\":%d,\"upd\":%d,\"mm\":%d,"
                       "\"imu\":%d,\"dem\":%d,\"ph\":%d,\"st\":%d,\"runs\":%d,"
                       "\"mv\":%lu,\"tx\":%lu,\"full\":%lu,\"lmv\":%lu,\"ltx\":%lu,\"lfull\":%lu}",
                       idx == 0xFF ? -1 : idx, iv, lat, mx, upd, lv_top_panel_mouse_mode(),
                       accel_service_subscribed(), peripheral_imu_demand_get(), (int)s_phase,
                       s_stroke, s_runs, (unsigned long)c, (unsigned long)s, (unsigned long)f,
                       (unsigned long)s_last_mv, (unsigned long)s_last_tx,
                       (unsigned long)s_last_full);
    if (n > 0 && n < cap)
    {
        n--; /* overwrite the closing brace */
        n += rt_snprintf(buf + n, cap - n,
                         ",\"p\":%d,\"piv\":%d,\"plat\":%d,\"perf\":%d,\"ptx\":%lu,\"prx\":%lu}",
                         p_idx == 0xFF ? -1 : p_idx, p_iv, p_lat, p_perf, (unsigned long)p_tx,
                         (unsigned long)p_rx);
    }
    if (n > 0 && n < cap)
    {
        rt_uint32_t total, used, max_used;
        rt_memory_info(&total, &used, &max_used);
        n--; /* overwrite the closing brace */
        n += rt_snprintf(buf + n, cap - n,
                         ",\"hu\":%lu,\"hm\":%lu,\"pa\":%lu,\"pm\":%lu,\"df\":%d,"
                         "\"ui\":%d,\"uc\":%d,\"uo\":%d,\"ux\":%d,\"tap\":%d}",
                         (unsigned long)used, (unsigned long)max_used,
                         (unsigned long)app_image_psram_memheap.available_size,
                         (unsigned long)s_psram_min, s_defer_max, (int)s_ui, s_ui_cycle,
                         s_ui_opened, s_ui_closed, s_ui_tap);
    }
    if (n > 0 && n < cap)
    {
        n--; /* overwrite the closing brace */
        n += rt_snprintf(buf + n, cap - n,
                         ",\"wg\":%d,\"wp\":%d,\"wo\":%d,\"wr\":%d,\"w0\":%d,\"w1\":%d,\"w2\":%d,"
                         "\"ws\":%d,\"wc\":%d,\"wf\":%d}",
                         (int)s_wg, s_wg_page, s_wg_open, s_wg_rows, s_wg_d0, s_wg_d1, s_wg_d2,
                         s_wg_sent, s_wg_closed, s_wg_fail);
    }
    return n;
}

/* GUI thread, after the display/indev exist (build_home_view). */
void tp_bench_install(void)
{
    if (s_orig_read)
        return;
    for (lv_indev_t *in = lv_indev_get_next(NULL); in; in = lv_indev_get_next(in))
    {
        if (in->driver->type == LV_INDEV_TYPE_POINTER && in->driver->read_cb)
        {
            s_orig_read = in->driver->read_cb;
            in->driver->read_cb = bench_read_cb;
            LOG_W("TPB installed: waiting for a computer link");
            return;
        }
    }
    LOG_W("TPB: no pointer indev");
}
#endif /* TP_LATENCY_BENCH */
