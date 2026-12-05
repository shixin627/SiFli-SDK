/**
 * @file lite_os_stubs.c
 * @brief Lite watch OS: no-op stand-ins for the apps that are not built.
 *
 * gui_apps/SConscript skips the app directories listed in `lite_skip`, but
 * shared modules (bloc_*, communicate, skai SDK, the instruction list) still
 * call into a few of their entry points. Each stub here keeps the original
 * signature and does the "app is closed" thing — no state, no UI.
 */
#include <rtconfig.h>

#ifdef APP_WATCH_LITE_OS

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

/* timer (instruction list quick timer) */
bool app_timer_quick_start(uint32_t seconds) { (void)seconds; return false; }
void app_timer_quick_cancel(void) {}
bool app_timer_take_pending_reminder(void) { return false; }
uint32_t app_timer_remaining(bool *paused)
{
    if (paused)
        *paused = false;
    return 0;
}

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

#endif /* APP_WATCH_LITE_OS */
