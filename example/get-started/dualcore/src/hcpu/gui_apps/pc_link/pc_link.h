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
 *   - the computer's window list (SKAI_LINK 0x32, relayed by the phone from the
 *     desktop agent; HID cannot carry data) and picking one (0x33).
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
/** Point HID reports at the computer (direct BLE HID, no phone relay).
 *  Returns false when no computer is connected. */
bool pc_link_select_hid_target(void);
/** Control center "pair computer": fast connectable advertising as a mouse. */
void pc_link_pair_start(void);

/* ---- multitask (bottom page) --------------------------------------------- */
/** Open the computer's multitask view (Windows Task View / macOS Mission
 *  Control). Runs on the pc_link worker thread; never blocks the GUI. */
void pc_link_multitask_enter(void);
/** Close it again — unless a window was picked meanwhile (the desktop already
 *  closed the view when it activated that window). */
void pc_link_multitask_exit(void);

/* ---- window list ---------------------------------------------------------- */
int pc_link_task_count(void);
const pc_task_t *pc_link_task(int index);
/** Computer name as the desktop reported it ("" when unknown). */
const char *pc_link_name(void);
pc_os_t pc_link_os(void);
/** Ask the phone/desktop for a fresh list (0x34). */
void pc_link_request_tasks(void);
/** User tapped row `index` (0x33). */
void pc_link_pick_task(int index);
/** GUI thread: called by pc_tasks_apply_pending() with the raw 0x32 JSON. */
void pc_link_set_tasks_json(const char *json);
/** One listener (the bottom page) redrawn whenever the list changes. */
void pc_link_set_tasks_listener(void (*cb)(void));

/* ---- UI (pc_touchpad.c / pc_tasks_page.c) -------------------------------- */
/** Build the hidden touchpad overlay inside the watch-face container. */
void pc_touchpad_attach(lv_obj_t *face_container);
void pc_touchpad_detach(void);
bool pc_touchpad_visible(void);
/** Raise the overlay (touch on the bare face). */
void pc_touchpad_show(void);
void pc_touchpad_hide(void);
/** Face-catcher hand-off: the press that raised the overlay keeps driving it. */
void pc_touchpad_touch_begin(lv_coord_t x, lv_coord_t y);
void pc_touchpad_touch_move(lv_coord_t x, lv_coord_t y);
void pc_touchpad_touch_end(lv_coord_t x, lv_coord_t y);

/** Bottom page (1,2) content. */
lv_obj_t *pc_tasks_page_create(lv_obj_t *tile);
void pc_tasks_page_on_enter(void);
void pc_tasks_page_on_leave(void);

#ifdef __cplusplus
}
#endif

#endif /* PC_LINK_H */
