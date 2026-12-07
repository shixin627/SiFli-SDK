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
    (void)bench_read(data);
}

void tp_bench_cmd(uint8_t cmd)
{
    if (cmd == 'g')
        s_go = true;
    else if (cmd == 'x')
        s_leave = true;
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
