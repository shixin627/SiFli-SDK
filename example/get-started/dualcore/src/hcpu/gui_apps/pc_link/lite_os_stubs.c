/**
 * @file lite_os_stubs.c
 * @brief Lite watch OS: no-op stand-ins for the apps that are not built.
 *
 * Built only in the lite OS (this directory depends on APP_WATCH_LITE_OS).
 * gui_apps/SConscript skips the app directories listed in `lite_skip`, but
 * shared modules (bloc_*, communicate, skai SDK, the watch face) still
 * call into a few of their entry points. Each stub here keeps the original
 * signature and does the "app is closed" thing — no state, no UI.
 */
#include <rtthread.h>
#include <stdbool.h>
#include <stdint.h>
#include "lvgl.h"
#include "skai/skai_js.h"

/* photo/app_photo.c — default blur image used behind the dial and chat panel. */
char *GAUS_DEFAULT_PICTURE = "/assets/gaus_images/gaus_default_picture.bin";

/* exercise (the PC simulator already stubs it in pc_link_stubs.c) */
#ifndef BSP_USING_PC_SIMULATOR
void app_exercise_background_hr_cb(int hr) { (void)hr; }
#endif

/* timer (PC simulator fixture sim_timer only) */
#ifdef BSP_USING_PC_SIMULATOR
bool app_timer_quick_start(uint32_t seconds) { (void)seconds; return false; }
#endif

/* weather */
void notify_weather_screen_update(void) {}
const lv_img_dsc_t *weather_icon_get(char *weather) { (void)weather; return NULL; }

/* photo */
void photo_app_do_refresh_list(void) {}
void photo_app_refresh_list(void) {}

/* skaiapp (SKAI_LINK 0x13 / 0x14 pushes are dropped) */
void skaiapp_on_push_chunk(const uint8_t *pValue, uint16_t length)
{
    (void)pValue;
    (void)length;
}
void skaiapp_on_remove(const uint8_t *pValue, uint16_t length)
{
    (void)pValue;
    (void)length;
}

/* skaijs */
void skaijs_set_source(const char *src, const skai_js_policy_t *policy)
{
    (void)src;
    (void)policy;
}

/* tv_remote (SKAI_LINK 0x23) */
void tv_remote_handle_state(const char *name, const char *platform,
                            const char *state, const char *detail)
{
    (void)name;
    (void)platform;
    (void)state;
    (void)detail;
}

/* GestureRecognition/gesture_recognition_task.c — lite has no TFLite gesture
   model (TensorFlow Lite Micro is not linked). The saved threshold pref still
   round-trips through watch_global_data unchanged. */
#if !defined(BSP_USING_GESTURE_RECOGNITION) && !defined(BSP_USING_PC_SIMULATOR)
static int s_gesture_recognition_threshold = 17;
void set_gesture_recognition_threshold(int threshold) { s_gesture_recognition_threshold = threshold; }
int get_gesture_recognition_threshold(void) { return s_gesture_recognition_threshold; }
#endif

/* app_layout/lv_chat_page.c — the AI chat room. Only the session pager and the
   AI chat app open it, and neither is in lite, so the room never exists:
   "not open", and conversation pushes from the phone are dropped. */
bool chat_page_is_open(void) { return false; }
bool chat_page_is_overlay_open(void) { return false; }
void chat_page_close(void) {}
void chat_page_release_content(void) {}
void chat_page_apply_pending_state(void) {}
void chat_page_start_voice_input(void) {}
void chat_page_set_transcript(const char *text) { (void)text; }
void skai_chat_on_conv_state(const uint8_t *json, uint16_t length)
{
    (void)json;
    (void)length;
}

#ifndef BSP_USING_ALARM_CLIENT
/* client/alarm_client.c — lite has no alarm clock, so nothing is ever ringing
   (the wrist-raise path asks this before waking the screen). */
int32_t bloc_alarm_get_ringing_idx(void) { return -1; }
#endif
