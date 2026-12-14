/**
 * @file pc_link.h
 * @brief Lite watch OS: the computer connected over BLE HID next to the phone.
 *
 * The watch keeps its phone link (notifications / media / time / settings sync)
 * and additionally accepts a second BLE link from a computer, which sees the
 * watch as a HID mouse + keyboard. This module owns:
 *   - which connection is the computer (the HID subscriber that is not the phone),
 *   - pairing a computer (control center button),
 *   - the multitask gesture (Win+Tab / Mission Control) sent when the bottom page
 *     opens and closes,
 *   - the computer's window list and picking one. HID cannot carry data, so the
 *     desktop app writes the list over the watch's PC-link GATT service on the
 *     same BLE link (hcpu/ble_pc_link_svc.c, ADR-0022 §5) — no phone in between.
 *
 * UI lives in pc_touchpad.c (watch-face overlay) and pc_tasks_page.c (bottom page).
 */
#ifndef PC_LINK_H
#define PC_LINK_H

#include <stdbool.h>
#include <stdint.h>
#include "lvgl.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PC_TASKS_MAX 16
#define PC_TASK_TITLE_LEN 64
#define PC_TASK_APP_LEN 32

typedef struct
{
    char title[PC_TASK_TITLE_LEN];
    char app[PC_TASK_APP_LEN];
} pc_task_t;

typedef enum
{
    PC_OS_WINDOWS = 0,
    PC_OS_MAC,
} pc_os_t;

/* ---- link ---------------------------------------------------------------- */
/** conn_idx of the computer link, 0xFF when no computer is connected. */
uint8_t pc_link_conn_idx(void);
bool pc_link_connected(void);
/** Any thread: the OS on the other end of @p conn_idx — picks the multitask /
 *  app-switch shortcuts (Win+Tab, Alt+Tab vs Ctrl+Up, Cmd+Tab). */
void pc_link_set_peer_os(uint8_t conn_idx, pc_os_t os);
/** Point HID reports at the computer (direct BLE HID, no phone relay).
 *  Returns false when no computer is connected. */
bool pc_link_select_hid_target(void);
/** Ask the computer for a pointer-grade link (15 ms interval) and hold it fast for
 *  the next PC_PTR_IDLE_MS (pc_link.c); after that the worker relaxes it to the
 *  idle parameters. Rate-limited; no-op when no computer is connected. */
void pc_link_request_pointer_link(void);

/* One line (two rows) describing the computer link's connection parameters, for
   the Development page. */
void pc_link_param_text(char *buf, size_t cap);

/* The touchpad is driving the computer right now (mouse mode with a computer
   linked): bulk traffic to the phone should wait. Any thread. */
bool pc_link_pointer_busy(void);
/** Control center "pair computer": fast connectable advertising as a mouse. */
void pc_link_pair_start(void);
/** Stop pairing advertising (back to the normal slow advertising). */
void pc_link_pair_stop(void);
/** Pairing in progress (false again once a computer connects or it times out).
 *  GUI thread. */
bool pc_link_pairing(void);

/* ---- multitask (bottom page) --------------------------------------------- */
/** Open the computer's multitask view (Windows Task View / macOS Mission
 *  Control). Runs on the pc_link worker thread; never blocks the GUI. */
void pc_link_multitask_enter(void);
/** Close it again — unless a window was picked meanwhile (the desktop already
 *  closed the view when it activated that window). */
void pc_link_multitask_exit(void);

/** Trackpad bottom bar dragged sideways: the computer's app switcher
    (Alt+Tab / Cmd+Tab held). begin opens it with the 2nd app selected (false =
    no computer); step(+1/-1) moves the selection; end switches to it. */
bool pc_link_app_switch_begin(void);
void pc_link_app_switch_step(int dir);
void pc_link_app_switch_end(void);

/* ---- window list ---------------------------------------------------------- */
int pc_link_task_count(void);
const pc_task_t *pc_link_task(int index);
/** Computer name as the desktop reported it ("" when unknown). */
const char *pc_link_name(void);
/** Ask the desktop app for a fresh list ({"req":1}). */
void pc_link_request_tasks(void);
/** User tapped row `index` ({"pick":i}): the desktop focuses that window. */
void pc_link_pick_task(int index);
/** Any thread: the desktop app's raw list JSON {"name","os","t":[[title,app]]}.
    Copied and handed to the GUI thread (LVGL_MSG_TYPE_PC_TASKS_RAW). */
void pc_link_post_tasks_json(const uint8_t *json, uint16_t len);
/** Any thread: the computer's now-playing {"np":{"t":title,"a":artist,"p":0|1}}
    ({"np":{}} = nothing playing). Its own single slot, drained with the list
    (a song change never drops a pending window list); the trackpad's media
    header shows it (hid_mouse_pc_media_set). */
void pc_link_post_now_playing_json(const uint8_t *json, uint16_t len);
/** GUI thread (hid_mouse.c): the computer's now-playing for the media header. */
void hid_mouse_pc_media_set(const char *title, const char *artist, bool playing);
/** GUI thread (hid_mouse.c): the computer's system volume 0..100 ({"np":{"v"}}). */
void hid_mouse_pc_volume_set(int percent);
/** GUI thread: set the computer's system volume ({"vol":N} to the desktop app).
    False when the app is not listening. */
bool pc_link_send_volume(int percent);
/** GUI thread (ui_handler): parse the newest posted list and notify the listener. */
void pc_link_apply_pending_tasks(void);
/** One listener (the bottom page) redrawn whenever the list changes. */
void pc_link_set_tasks_listener(void (*cb)(void));

/* ---- transport (hcpu/ble_pc_link_svc.c; PC sim: pc_link_stubs.c) -------- */
/** One JSON message to the desktop app; false when no app is subscribed. */
bool ble_pc_link_send(const char *json);
/** Audio thread: one dictation audio packet (audio characteristic). */
bool ble_pc_link_send_audio(const uint8_t *data, uint16_t len);
/** Largest notification payload the desktop app's link carries. */
uint16_t ble_pc_link_max_payload(void);
/** The desktop app is subscribed, audio included (it can take dictation). */
bool ble_pc_link_app_ready(void);

/* ---- dictation (pc_dictation.c) ------------------------------------------ */
/** BLE task: a {"dt":…} message from the desktop app. */
void pc_dictation_post_json(const uint8_t *json, uint16_t len);
/** The touchpad's hold-to-talk mic button (hid_mouse builds the mouse layer). */
void pc_dictation_btn_create(lv_obj_t *parent);
void pc_dictation_btn_destroy(void);
/** 40 ms poll: show the button when nothing covers the touchpad and the desktop
    app can take dictation. */
void pc_dictation_btn_sync(bool touchpad_clear);
/** Recording, transcribing or showing a result: the touchpad must stay up. */
bool pc_dictation_busy(void);
/** GUI thread: {"dtest":1|0|2|3} from the desktop app — the same hold / release /
    type it / cancel the button and pills do, so the whole path can be driven
    from the computer without a finger (diagnostics). */
void pc_dictation_test_json(const char *json);

/* ---- UI (pc_touchpad.c / pc_tasks_page.c) -------------------------------- */
/** Build the (hidden) "not connected" hint inside the watch-face screen. */
void pc_touchpad_attach(lv_obj_t *face_container);
void pc_touchpad_detach(void);
/** Short tap on the bare face: computer connected → mouse-mode trackpad driving
    it (returns true); otherwise a short "not connected"
    hint (returns false). */
bool pc_touchpad_show(void);
void pc_touchpad_hide(void);

/** Bottom page (1,2) content. */
lv_obj_t *pc_tasks_page_create(lv_obj_t *tile);
void pc_tasks_page_on_enter(void);
void pc_tasks_page_on_leave(void);
/** The face is being dragged toward the bottom page: redraw if the computer came or went. */
void pc_tasks_page_sync(void);
/** Trackpad bottom bar pulled up: the same list slides up over the trackpad,
    following the finger. released=1 decides open vs snap back. */
void pc_tasks_overlay_pull(int up_px, int released);
/** Close the over-the-trackpad list (anim=false: at once). */
void pc_tasks_overlay_close(bool anim);
/** Open it over the trackpad at once (face swiped up onto the bottom page). */
void pc_tasks_overlay_open(void);
/** Left mouse button went down on the computer (ble_hid.c). */
void pc_link_pointer_pressed(void);
/** The computer's multitask view closed itself (a click picked a window). */
bool pc_link_multitask_dismissed(void);
/** The computer's multitask view is open (entered, not yet left or picked). */
bool pc_link_multitask_open(void);

/* Touchpad -> computer cursor latency bench (tp_bench.c). 1 = a bench build: a
   diagnostic GATT service (ble_pc_link_svc.c) lets the computer read the watch's
   link / mouse / IMU state and start a synthetic finger ('g') or leave the
   touchpad ('x'). Never in a shipped build. */
#ifndef TP_LATENCY_BENCH
#define TP_LATENCY_BENCH 0
#endif
#if TP_LATENCY_BENCH
void tp_bench_install(void);
/* BLE task: one command byte from the diagnostic service. */
void tp_bench_cmd(uint8_t cmd);
/* BLE task: the state as a short JSON object. */
int tp_bench_status(char *buf, int cap);
/* pc_touchpad.c: leave the touchpad the way the idle timeout does. */
void pc_touchpad_bench_leave(void);
#endif

#ifdef __cplusplus
}
#endif

#endif /* PC_LINK_H */
