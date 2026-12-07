/**
 * @file instruction_list_stubs.c
 * @brief Lite watch OS: the action list and the session list are not built.
 *
 * app_layout/SConscript drops instruction_list.c, lv_instruction_list_layout.c
 * and lv_session_pager.c from the lite OS. The watch face, the HID mouse core,
 * the BLE parsers and the voice path still call into them; every entry point
 * here keeps the original signature and answers "there is no list": nothing is
 * open, nothing is visible, phone/desktop pushes are dropped.
 *
 * Built only in the lite OS (this directory depends on APP_WATCH_LITE_OS).
 */
#include <rtthread.h>
#include <stdbool.h>
#include <stdint.h>
#include "lvgl.h"
#include "instruction_list.h"

/* ---- data from the phone / desktop: dropped ------------------------------ */

bool instruction_list_submit_phone(const instruction_list_delivery_t *delivery)
{
    (void)delivery;
    return false;
}
void apply_pending_instruction_batch(void) {}
void apply_instruction_list_reset_on_lvgl_thread(void) {}
void instruction_list_link_changed(bool connected) { (void)connected; }
void add_or_update_custom_instruction(const char *id, const char *title,
                                      const char *trigger_type,
                                      uint32_t interval_sec, bool enabled,
                                      uint32_t version, const char *open_app)
{
    (void)id;
    (void)title;
    (void)trigger_type;
    (void)interval_sec;
    (void)enabled;
    (void)version;
    (void)open_app;
}
void clear_custom_instructions(void) {}
void refresh_custom_instructions(void) {}
void update_instruction_image(const char *id, const char *path)
{
    (void)id;
    (void)path;
}
void set_instruction_category(const char *id, char cat)
{
    (void)id;
    (void)cat;
}
bool set_instruction_sub(const char *id, const char *sub)
{
    (void)id;
    (void)sub;
    return false;
}
void set_instruction_type_icon(const char *id, const char *ico)
{
    (void)id;
    (void)ico;
}
void instruction_list_on_bot_avatar_file(const char *path) { (void)path; }
bool instruction_list_refresh_device_options(const char *device,
                                             const char *const *options, uint8_t count)
{
    (void)device;
    (void)options;
    (void)count;
    return false;
}
void session_pager_apply_pending(void) {}
void skai_sessions_on_conv_list(const uint8_t *json, uint16_t length)
{
    (void)json;
    (void)length;
}
/* false = a conversation state belongs to the chat room (lv_chat_page.c). */
bool skai_sessions_owns_conv(void) { return false; }
void skai_sessions_on_conv_state(const uint8_t *json, uint16_t length)
{
    (void)json;
    (void)length;
}
uint8_t return_total_list_count(void) { return 0; }

/* ---- page lifecycle ------------------------------------------------------- */

void load_instruction_list(void) {}
rt_int32_t instruction_list_resume(void) { return RT_EOK; }
rt_int32_t instruction_list_pause(void) { return RT_EOK; }
rt_int32_t instruction_list_deinit(void) { return RT_EOK; }
void instruction_list_release_ui(void) {}
void instruction_list_set_session_page_mode(bool on) { (void)on; }
bool get_app_list_tileview_page(void) { return false; }
void back_to_instruction_list_btn(void) {}

/* ---- visibility queries: nothing is ever open ------------------------------ */

bool instruction_list_is_visible(void) { return false; }
bool instruction_list_floating_bar_visible(void) { return false; }
bool get_is_open_instruction_list_ai(void) { return false; }
bool get_instruction_list_ai_tapped(void) { return false; }
bool instruction_list_lift_input_view_open(void) { return false; }
bool instruction_list_remote_target_has_focus(void) { return false; }
bool session_pager_is_open(void) { return false; }
uint16_t get_gesture_starting_value(void) { return 0; }

/* ---- open / close requests: nothing to open, nothing to close -------------- */

void instruction_list_open_browse(void) {}
bool instruction_list_open_lift_input_view(const char *device_id)
{
    (void)device_id;
    return false;
}
bool instruction_list_prepare_single_device(const char *device_id)
{
    (void)device_id;
    return false;
}
void instruction_list_refeed_single_device(void) {}
void instruction_list_hide_now(void) {}
void instruction_list_bar_set_visible(bool visible) { (void)visible; }
void instruction_list_refresh_home_bar(void) {}
void instruction_list_bar_device_dismiss(void) {}
void instruction_list_skaibar_dismiss_notify_only(void) {}
void instruction_list_drawer_slide_in(void) {}
void instruction_list_drawer_push_up(void) {}
void instruction_list_drawer_enforce_bar_hidden(void) {}
void instruction_list_set_remote_target_focus(bool focused) { (void)focused; }
void instruction_list_set_text_filter(const char *text) { (void)text; }
void instruction_list_reveal_overlay_set_enabled(bool enabled) { (void)enabled; }
void instruction_list_reveal_drag_begin_ex(bool from_left, char filter)
{
    (void)from_left;
    (void)filter;
}
void instruction_list_reveal_drag_update(lv_coord_t dx) { (void)dx; }
void instruction_list_reveal_drag_end(lv_coord_t dx, lv_coord_t vx)
{
    (void)dx;
    (void)vx;
}
void session_list_reset_scroll(void) {}
void set_arc_stripe_external_offset(int16_t offset_degrees) { (void)offset_degrees; }

/* ---- AI input box (voice) ------------------------------------------------- */

void animate_open_ai_widget(void) {}
void close_ai_widget(void) {}
void instruction_list_cancel_ai_widget(void) {}
void instruction_list_close_ai_on_leave(void) {}
void open_selected_widget(bool need_widget_img_anima) { (void)need_widget_img_anima; }
void set_is_open_instruction_list_ai(bool open) { (void)open; }
void set_instruction_list_ai_tapped(void) {}
void set_send_to_ai_again(bool value) { (void)value; }
void handle_ai_voice_btn_vad(bool speaking) { (void)speaking; }
void on_ai_reply_started(void) {}
void instruction_list_set_voice_transcript(const char *text) { (void)text; }
void instruction_list_lift_input_set_text(const char *text) { (void)text; }
void session_pager_set_transcript(const char *text) { (void)text; }
void instruction_ai_show_skai_widget(void) {}
void show_send_icon(void) {}

/* ---- PC simulator fixtures (modules/tests/fake_ui_data.c) ----------------- */

#ifdef BSP_USING_PC_SIMULATOR
const char *instruction_list_sim_bot_sub(void) { return ""; }
void instruction_list_sim_select(uint8_t idx) { (void)idx; }
void instruction_list_sim_set_long_bot(const char *text) { (void)text; }
void instruction_list_sim_slide(int tx) { (void)tx; }
#endif
