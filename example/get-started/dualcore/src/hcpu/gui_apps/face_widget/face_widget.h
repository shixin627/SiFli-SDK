/*
 * face_widget — the widget strip under the earth face's skyline (lite OS, ADR-0023).
 *
 * The phone fetches the data (calendar, GitHub...), trims it and decides the order;
 * the watch only draws a few fixed templates and pages them with a horizontal swipe.
 * Payload: KEY_WIDGETS 0x37 (communicate_parse_skailink.h); templates, actions and the
 * v2 single-card ops: ADR-0024.
 */
#ifndef FACE_WIDGET_H
#define FACE_WIDGET_H

#include <stdbool.h>
#include <stdint.h>
#include "lvgl.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---- any thread ---- */
/** BLE side: copy a 0x37 payload and hand it to the GUI thread. */
void face_widget_post_json(const uint8_t *json, uint16_t len);
/** SET_PHONE_OS capability bit 2: the phone serves widgets (enables refresh requests). */
void face_widget_phone_caps(bool supported);

/* ---- GUI thread ---- */
/** ui_handler: parse the newest posted payload, persist it and redraw. */
void face_widget_apply_pending(void);

/** The face that shows the strip builds it inside its background; detach when the
    face is destroyed (the objects go with the face, this only drops the pointers). */
void face_widget_attach(lv_obj_t *face_bg);
void face_widget_detach(void);
/** Face became visible (resume): ask the phone for fresh data if ours is old. */
void face_widget_on_resume(void);
/** Once a minute while the face is visible: event countdowns and stale dimming. */
void face_widget_minute_tick(void);

/* Gestures, driven by the face swipe catcher (app_clock_main.c). */
/** True when a press at `p` lands on a visible strip (decide on PRESSED). */
bool face_widget_hit(const lv_point_t *p);
void face_widget_drag_begin(void);
void face_widget_drag_update(lv_coord_t dx);
/** Finger lifted: settle on the last drag_update position / speed (the release
    point itself is unreliable on this panel). */
void face_widget_drag_end(void);
/** A tap that landed on the strip (never opens the touchpad). */
void face_widget_tap(void);
/** A long press on the strip: the card's action menu (timer reset + its "act" list). */
void face_widget_long_press(void);

/* Real-watch bench probes (TP_LATENCY_BENCH builds only, tp_bench.c 'w'). */
int face_widget_bench_page(void);
int face_widget_bench_check_page(void);
bool face_widget_bench_detail_open(void);
int face_widget_bench_detail_rows(void);
int face_widget_bench_row_done(int r);
bool face_widget_bench_row_point(int r, lv_point_t *p);
bool face_widget_bench_close_point(lv_point_t *p);
bool face_widget_bench_strip_point(lv_point_t *p);
int face_widget_bench_toggles(void);

#ifdef __cplusplus
}
#endif

#endif /* FACE_WIDGET_H */
