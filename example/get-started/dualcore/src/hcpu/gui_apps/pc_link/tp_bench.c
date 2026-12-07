/**
 * tp_bench.c - touchpad -> computer cursor latency bench (lite OS, real watch).
 *
 * The watch firmware has no shell, so the bench drives itself: with
 * TP_LATENCY_BENCH set to 1 it wraps the touch indev's read_cb and, once a
 * computer has been connected for a few seconds, feeds the REAL input path
 * (LVGL indev -> touchpad page -> BLE HID) a synthetic finger:
 *   1. swipe up from the bottom edge = open the PC touchpad page;
 *   2. TPB_STROKES horizontal drags across the pad, alternating direction.
 * Each stroke logs (LOG_W, the level this build prints) its start/end and the
 * HID move-path counters + the computer link's connection interval, so a host
 * script can line the strokes up with the cursor it samples on the computer
 * (tools: project/hcpu/_tp_bench_host.py).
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

#define TPB_SETTLE_MS     4000 /* computer connected this long before starting */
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

typedef enum { TPB_WAIT, TPB_OPEN, TPB_AFTER_OPEN, TPB_STROKE, TPB_GAP, TPB_DONE } tpb_phase_t;

static void (*s_orig_read)(lv_indev_drv_t *, lv_indev_data_t *);
static tpb_phase_t s_phase = TPB_WAIT;
static uint32_t s_phase_t0;   /* lv_tick at phase start */
static uint32_t s_conn_t0;    /* lv_tick the computer link was first seen up */
static int s_stroke;
static uint32_t s_c0, s_s0, s_f0; /* move counters at stroke start */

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
        /* Keep the screen on while waiting: once it sleeps the GUI thread -
           and this read_cb - stops, and nobody is there to wake it. */
        lv_disp_trig_activity(NULL);
        if (!pc_link_connected())
        {
            s_conn_t0 = 0;
            return false;
        }
        if (s_conn_t0 == 0)
            s_conn_t0 = now ? now : 1;
        if (now - s_conn_t0 < TPB_SETTLE_MS)
            return false;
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
            phase(TPB_DONE);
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
    (void)bench_read(data);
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
