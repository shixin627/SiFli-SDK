/* Auto-generated stubs for PC simulator (do not edit by hand, mostly).
 * Covers symbols normally provided by ARM-only modules
 * (BLE stack, voice/skai/gesture apps, IPC peripherals, etc.).
 * Each function logs once and returns a sensible default.
 *
 * Manual hand-edit zone: ble_dev_mgr_* (8 entries) are removed below — real
 * fake implementations live in modules/tests/fake_ui_data.c so the device-
 * list UI shows something on PC. Symbols also removed from _syms_clean.txt
 * so the next _genstub.py run does not re-add them.
 *
 * T1 part 3 (ARM seam): hid_mouse.c is no longer in gui_apps pc_skip, so its
 * 10 own functions (append_text_to_mouse_input, open_v2t_mic, watch_system_
 * mouse_pause/resume, ...) are now provided by the real TU and were removed
 * from here (were LNK2005 duplicates). The 5 ARM-only symbols hid_mouse
 * *calls* (BLE_HID_Mouse_Touch_*, air_mouse_movement_lock_reset,
 * set_voice_recognition_notified_from_mouse) are stubbed in the manual zone
 * below. TODO: add these to _syms_clean.txt handling so _genstub.py neither
 * re-adds the 10 nor dueling-defines the 5. */

#include <rtthread.h>
#include <rtdevice.h>
#include <stdbool.h>
#include <stdint.h>

#include "lvgl/lvgl.h"
#include "lv_ex_data.h"
#include "ble_device_manager.h"
#include "gui_app_pm.h"
#include "bloc_v2t.h"
#include "ble_hid.h"
#include "communicate_protocol.h"
#include "app_speech.h"
#include <string.h>
#include <stdlib.h>
static char pc_voice_text[2048];
static void pc_vad_noop(void) {}

/* bd_addr_t comes from BLE stack header that's not on PC; provide a stub. */
typedef struct { uint8_t addr[6]; } bd_addr_t;

/* ble_hid.h */ void HID_CONSUMER_GoBack(void) {  }
/* watch_demo.c */ void ai_tap_cb(void) {  }
/* app_mainmenu.c */ void ai_widget_start(void) {  }
/* app_exercise.c */ void app_exercise_background_hr_cb(int hr) {  }
/* bloc_v2t.h */ bool app_voice_get_recording_status(void) { return false; }
/* bloc_v2t.h */ bool app_voice_get_voice2text_status(void) { return false; }
/* app_system_interface.c */ void append_skai_widget_ai_reply(const char *text) {  }
/* bloc_peripheral.h */ void audio_subscribe(void) {  }
/* bloc_peripheral.h */ void audio_unsubscribe(void) {  }
/* watch_demo.c */ void back_on_skai_widget(void) {  }
/* watch_demo.c */ void back_tap_cb(void) {  }
/* watch_system_interact.h */ void ble_app_advertising_start(bool mouse_mode, bool pairing_mode) {  }
/* ble_device_manager.h: 8 ble_dev_mgr_* functions moved to
 * modules/tests/fake_ui_data.c to back the UI device list. Only the timer
 * helper (declared in main.c, not a database accessor) stays here. */
/* main.c */ void ble_dev_mgr_start_main_phone_check_timer(uint32_t interval_ms) {  }
/* app_qrcode.c */ uint8_t ble_get_public_address(bd_addr_t * addr) { return 0; }
/* ble_hid.h */ void ble_hid_set_conn_idx(uint8_t conn_idx) {  }
/* bloc_v2t.h */ bool check_if_user_speaking_to_ai(void) { return false; }
/* Recording adapter: real speech UI, fixed text, no microphone. */
void clearVoice2Text(void) { pc_voice_text[0] = 0; app_speech_set_content((const uint8_t *)pc_voice_text); }
/* lv_message_list_layout.c */ void clear_media_widget(void) {  }
/* lv_instruction_list_layout.c */ void clear_skai_widget_ai_reply(void) {  }
/* communicate_task.h */ bool commu_send_active_device(const char *device_id) { (void)device_id; return false; }
/* communicate_task.h */ bool commu_send_active_device_force(const char *device_id) { (void)device_id; return false; }
/* communicate_task.h */ bool commu_send_battery_level(uint8_t level) { return false; }
/* communicate_task.h */ bool commu_send_battery_voltage(uint16_t millivolts) { (void)millivolts; return false; }
/* communicate_task.h */ bool commu_send_battery_snapshot(void) { return false; }
/* communicate_task.h */ bool commu_send_bluetooth_log(const char *log) { (void)log; return false; }
/* communicate_task.h */ bool commu_send_charge_status(void) { return false; }
/* communicate_task.h */ bool commu_send_sleep_data(void) { return false; }
/* communicate_task.h */ bool commu_send_chat_with_ai(const char *json) { return false; }
/* communicate_task.h */ bool commu_send_dial_change(void) { return false; }
/* communicate_task.h */ bool commu_send_dismiss_notification(const char *id) { return false; }
/* communicate_task.h */ bool commu_send_end_sync_file(void) { return false; }
/* communicate_task.h */ bool commu_send_file_compare_result(uint8_t result) { return false; }
/* communicate_task.h */ bool commu_send_find_mobile(void) { return false; }
/* communicate_task.h */ bool commu_send_get_instruction_img(const char *id) { return false; }
/* communicate_task.h */ bool commu_send_heart_curve_sample(uint32_t timestamp, uint8_t bpm) { return false; }
/* communicate_task.h */ bool commu_send_heart_data(int hr) { return false; }
/* communicate_task.h */ bool commu_send_hour_format(void) { return false; }
/* communicate_task.h */ bool commu_send_hr_window(uint32_t ts, uint8_t bpm, uint8_t conf, uint16_t count, const int8_t *win, uint16_t acc_count, uint8_t acc_shift, const int8_t *acc) { (void)ts; (void)bpm; (void)conf; (void)count; (void)win; (void)acc_count; (void)acc_shift; (void)acc; return false; }
/* communicate_task.h */ bool commu_send_language(void) { return false; }
/* communicate_task.h */ bool commu_send_linear_acce_buffer(const uint8_t *acce, uint16_t length) { return false; }
/* communicate_task.h */ bool commu_send_gsensor_gyro_buffer(const uint8_t *buf, uint16_t length) { return false; }
/* communicate_task.h */ bool commu_send_media_control(void) { return false; }
/* communicate_task.h */ bool commu_send_oled_display_time(uint8_t time) { return false; }
/* communicate_task.h */ bool commu_send_phone_control_cmd(void) { return false; }
unsigned pc_legacy_reply_sends;
/* Legacy recording port: an accepting transport must not bypass reply confirmation. */
bool commu_send_remote_input(const char *json) { (void)json; pc_legacy_reply_sends++; return getenv("SKAI_REPLY_TDD") != NULL; }
/* communicate_task.h */ bool commu_send_sport_data(void) { return false; }
/* communicate_task.h */ bool commu_send_start_sync_file(uint32_t total_size) { return false; }
/* communicate_task.h */ bool commu_send_sync_file(const uint8_t *chunk, uint16_t length) { return false; }
/* communicate_task.h */ bool commu_send_update_instruction(const char *json) { return false; }
/* communicate_task.h */ bool commu_send_volume_percentage(uint8_t volume) { return false; }
/* communicate_task.h */ bool commu_send_weather_request(void) { return false; }
/* main.c */ void generate_random_public_address(uint8_t device_id) {  }
/* bloc_v2t.c */ uint8_t get_ai_coding(void) { return 0; }
/* main.c */ bool get_bluetooth_broadcasting_status(void) { return false; }
/* bloc_v2t.h */ char * get_combined_voice2text(void) { return pc_voice_text; }
/* gesture_recognition_task.h */ int get_gesture_recognition_threshold(void) { return 0; }
/* app_gesture.c */ bool get_imu_data_collection_status(void) { return false; }
/* main.c */ uint8_t get_main_phonepeer_conn_idx(void) { return 0; }
/* lv_instruction_list_layout.c */ bool get_skai_input_text_is_null(void) { return false; }
/* bloc_v2t.h */ uint8_t get_speech_coding(void) { return 0; }
/* lv_instruction_list_layout.c */ bool get_voice_recognition_started(void) { return false; }
/* gui_app_pm.h */ bool gui_is_active(void) { return false; }
/* gui_app_pm.h */ void gui_pm_fsm(gui_pm_action_t action) {  }
/* app_media.c */ void handle_media_play_state(bool media_state) {  }
/* app_media.c */ void handle_media_title(char *media_title_text) {  }
/* app_media.c */ void handle_media_widget_play_state(bool media_state) {  }
/* app_media.c */ void handle_media_widget_title(char *media_title_text) {  }
/* Recorded transcript adapter; keeps the real UI routing observable. */
void handle_v2t_result(VOICE_RECOGNITION_PAYLOAD *msgData) {
    if (!msgData || !msgData->p_msg_value || !msgData->length || msgData->length >= sizeof(pc_voice_text)) return;
    memcpy(pc_voice_text, msgData->p_msg_value, msgData->length); pc_voice_text[msgData->length] = 0;
    app_speech_set_content((const uint8_t *)pc_voice_text);
}
/* app_gesture.c */ void imu_lock_sw_event_callback(lv_event_t *e) {  }
/* app_gesture.c */ void imu_raw_data_collection_sw_event_callback(lv_event_t *e) {  }
/* app_gesture.c */ void imu_mouse_data_collection_sw_event_callback(lv_event_t *e) {  }
/* app_incoming_call.h */ void incoming_call_close_if_active(const char *id) {  }
/* app_incoming_call.h */ void incoming_call_set_caller(const char *title, const char *id, uint8_t type) {  }
/* app_incoming_call.h */ void incoming_call_on_action_result(bool ok) {  }
/* main_functions.h */ void init_gesture_recognition_release_model(void) {  }
/* bloc_v2t.h */ bool isTextEmpty(void) { return !pc_voice_text[0]; }
/* communicate_update_image.h */ bool is_ble_dfu_thread_running(void) { return false; }
/* log_file_backend.c */ int log_file_backend_is_enabled(void) { return 0; }
/* log_file_backend.c */ int log_file_backend_set_enabled(int enable) { return 0; }
/* log_file_backend.c */ void skai_trail(uint8_t evt, uint16_t arg, const char *tag) { (void)evt; (void)arg; (void)tag; }
/* log_file_backend.c */ void log_file_push_gesture_miss(void) {}
/* PC sim: return a minimal lv_obj on `parent` so callers that immediately
 * lv_obj_align/lv_obj_set_size on the result don't NULL-deref. */
/* lv_message_list_layout.c */ lv_obj_t * lv_media_widget_builder(lv_obj_t * parent) { return parent ? lv_obj_create(parent) : NULL; }
/* lv_instruction_list_layout.c */ lv_obj_t * lv_skai_widget_builder(lv_obj_t * parent) { return parent ? lv_obj_create(parent) : NULL; }
/* ui_helper.h */ void lvgl_set_global_keypad_enter_cmd(void) {  }
/* ui_helper.h */ void lvgl_set_global_keypad_esc_cmd(void) {  }
/* lv_message_list_layout.c */ void media_widget_start(void) {  }
/* lv_instruction_list_layout.c */ void media_widget_stop(void) {  }
/* lv_instruction_list_layout.c */ void media_widget_tap_event_cb(void) {  }
/* lv_instruction_list_layout.c */ void media_widget_trigger_drag_by_py(int p_y) {  }
/* lv_instruction_list_layout.c */ void open_skai_widget_ai(bool open) {  }
/* app_gesture.c */ bool pause_sleep_cause_of_imu_reson(void) { return false; }
/* ble_hid.h */ void play_next_through_hid(void) {  }
/* ble_hid.h */ void play_pause_through_hid(void) {  }
/* ble_hid.h */ void play_prev_through_hid(void) {  }
/* app_clock_status_bar.c */ void refresh_connected_device_label(void) {  }
/* app_mainmenu.c */ void reset_ai_coding(void) {  }
/* app_system_interface.c */ void reset_skai_widget_input_text(void) {  }
/* bloc_v2t.h */ void reset_speech_coding(void) {  }
/* bloc_v2t.h */ void reset_user_speaking_to_ai(void) {  }
/* lv_instruction_list_layout.c */ void send_to_ai(void) {  }
/* app_media.c */ void set_app_vol_bar_value(uint8_t volume) {  }
/* gesture_recognition_task.h */ void set_gesture_recognition_threshold(int threshold) {  }
/* lv_instruction_list_layout.c */ void set_skai_widget_awaiting_ai(void) {  }
/* lv_instruction_list_layout.c */ void set_skai_widget_input_text(const char *text) {  }
/* lv_instruction_list_layout.c */ void set_skai_widget_opa(uint8_t opa) {  }
/* app_skai.c */ void set_skai_widget_processing_text(const char *text) {  }
/* app_media.c */ void set_widget_vol_bar_value(uint8_t volume) {  }
/* lv_instruction_list_layout.c */ bool skai_widget_has_ai_reply(void) { return false; }
/* communicate_protocol.h */ void skaiwatch_ble_set_performance(ble_perf_level_t level) {  }
/* app_mainmenu.c */ rt_int32_t speech_on_pause(void) { return 0; }
/* app_mainmenu.c */ rt_int32_t speech_on_resume(void) { return 0; }
/* bloc_v2t.h */ void start_voice_recognition(uint8_t intent) {  }
/* bloc_v2t.h */ void stop_voice_recognition(uint8_t intent) {  }
/* bloc_v2t.h */ void voice_pipeline_lock(void) {  }
/* bloc_v2t.h */ void voice_pipeline_unlock(void) {  }
/* bloc_v2t.h */ void voice_set_pending_v2t_intent(uint8_t intent) {  }
/* bloc_v2t.h */ void set_voice_recognition_started(bool started) {  }
/* communicate_task.h */ bool commu_send_skaibar_selected(uint8_t idx) { return false; }
/* communicate_task.h */ bool commu_send_skaibar_committed(uint8_t idx) { return false; }
/* communicate_task.h */ bool commu_send_option_commit(uint8_t idx) { (void)idx; return false; }
/* communicate_task.h */ bool commu_send_option_focus(uint8_t idx) { (void)idx; return false; }
/* communicate_task.h */ bool commu_send_mouse_move(int dx, int dy) { (void)dx; (void)dy; return false; }
/* communicate_task.h */ bool commu_send_mouse_button(uint8_t btn, uint8_t act) { (void)btn; (void)act; return false; }
/* communicate_task.h */ bool commu_send_mouse_scroll(int dx, int dy) { (void)dx; (void)dy; return false; }
/* communicate_task.h */ bool commu_send_mouse_back(void) { return false; }
/* communicate_task.h */ void commu_web_control_enable(bool enabled) { (void)enabled; }
/* communicate_task.h */ void commu_web_control_route(bool web_route) { (void)web_route; }
/* communicate_task.h */ void commu_web_control_active(bool active) { (void)active; }
/* communicate_task.h */ void commu_web_control_touch(bool down) { (void)down; }
/* communicate_task.h */ void commu_web_control_motion(float yaw, float pitch) { (void)yaw; (void)pitch; }
/* communicate_task.h */ void commu_web_control_disconnect(void) {}
/* communicate_task.h */ bool commu_send_gesture_click_mode(bool on) { (void)on; return false; }
/* communicate_task.h */ bool commu_send_media_relay(const char *cmd) { (void)cmd; return false; }
/* gui_app_pm.h */ void sys_poweron_fsm(sys_pwron_evt_t evt) {  }
/* gesture_model_loader.h */ int unload_release_model(void) { return 0; }
/* ble_hid.h */ void volume_down_through_hid(void) {  }
/* ble_hid.h */ void volume_up_through_hid(void) {  }

/* Manually-stubbed symbols not found by genstub: */
#include "lvgl/lvgl.h"
#include "bloc_v2t.h"

/* disp_refr_governor.c (layer-2 indev throttle) queries the hardware touch
   indev accessor from lv_touch.c. The PC sim uses lv_touch_sim instead, so
   that symbol isn't linked here — return NULL (the governor null-checks it,
   so layer-2 just no-ops in the sim). */
lv_indev_t *touch_get_indev_handler(void) { return NULL; }

/* gesture indicator on layer-top: real impl now lives in lvsf_gesture.c
 * (re-enabled by switching APP_TRANS_ANIMATION_NONE → OVERWRITE).
 * Don't stub here. */

/* IMU collection state globals — gesture/exercise app provides them on ARM */
bool imu_data_collection = false;
bool imu_raw_data_collection = false;
bool imu_mouse_data_collection = false;

/* LVGL image referenced by interact app (mobile icon). Empty descriptor. */
const lv_img_dsc_t mobile = {0};

/* Watchdog driver init — no WDT on PC */
int rt_wdt_init(void) { return 0; }

/* Voice provider struct — bloc_v2t module excluded; expose empty instance */
VoiceProvider voice_provider = {NULL, pc_vad_noop, pc_vad_noop};

/* bloc_v2t.h — referenced by watch_system_interact MSH_CMD handlers (now
 * pulled in by FINSH on PC sim), but bloc_v2t.c is excluded above. */
void setVoice2Text(char *text) {
    if (!text || strlen(text) >= sizeof(pc_voice_text)) return;
    strcpy(pc_voice_text, text);
    app_speech_set_content((const uint8_t *)pc_voice_text);
}

/* BLE RSSI checker — real impl in main.c (HCPU firmware) which is excluded on
 * PC sim; watch_system_interact.c calls these in wakeup/sleep paths so we need
 * empty stubs to satisfy the linker. */
#include <stdint.h>
void start_ble_rssi_checker(uint32_t period_ms) { (void)period_ms; }
void stop_ble_rssi_checker(void) { }
void app_voice_set_voice2text_intent(uint8_t intent) { (void)intent; }

/* T1 part 3 (ARM seam): the 5 ARM-only symbols hid_mouse.c CALLS — BLE HID
 * touch reports (ble_hid.c), air-mouse movement lock (bloc_motion_tracking.c),
 * and the v2t-notified flag (bloc_v2t.c) — all excluded on PC sim. Empty
 * stubs so the now-PC-compiled hid_mouse UI links. */
void BLE_HID_Mouse_Touch_Press(uint16_t x, uint16_t y) { (void)x; (void)y; }
void BLE_HID_Mouse_Touch_Move(uint16_t x, uint16_t y) { (void)x; (void)y; }
bool BLE_HID_Mouse_Touch_Release(uint16_t x, uint16_t y) { (void)x; (void)y; return false; }
void air_mouse_movement_lock_reset(void) { }
/* 長按手寫 arm / 側立圓盤 / 手寫積分器 (bloc_motion_tracking.c 的 AIR_MOUSE gate 區,
   PC sim 不編) — 都吃 live gyro 只在真機跑;UI-only sim no-op。2026-07-20 觸發對調後
   hid_mouse 的 extern 面 = cancel/active/wrist_moving + bloc_handwrite_begin/end/set_pen。 */
void mouse_dial_cancel(void) { }
bool mouse_dial_active(void) { return false; }
bool mouse_dial_wrist_moving(void) { return false; }
bool mouse_wrist_accum_triggered(void) { return false; }
void bloc_handwrite_begin(int canvas_w, int canvas_h) { (void)canvas_w; (void)canvas_h; }
void bloc_handwrite_end(void) { }
void bloc_handwrite_set_pen(bool down) { (void)down; }
void bloc_handwrite_feed_point(int x, int y) { (void)x; (void)y; }
void bloc_handwrite_next_char(void) { }
void bloc_handwrite_next_pick(int idx) { (void)idx; }
void bloc_handwrite_cancel(void) { }
void bloc_handwrite_clear(void) { }
void bloc_handwrite_backspace(void) { }
/* communicate/ 整個目錄不編進 PC sim,所以 0x03 批次那份 id 反查表也沒有。
   (lv_instruction_list_layout.c 的 single_device_try_open_session 2026-09 起會叫它,
   link 才曝出來。)sim 沒有手機批次 → 一律回 NULL = 沿用 title,與真機的 miss 路徑同。 */
const char *device_actions_id_for_title(const char *device_id, const char *title)
{
    (void)device_id;
    (void)title;
    return NULL;
}
void bloc_motion_drag_set(bool on) { (void)on; }
void bloc_press_free_move_set(bool on) { (void)on; }
void bloc_wrist_accum_reset(void) { }
/* 觸控板 vs 飛鼠先到先贏互鎖 (2026-07-24)。sim 無 gyro→飛鼠永遠不會 claim,
   owned 恆 false = 觸控板照常送游標。 */
void bloc_touch_cursor_claim(void) { }
void bloc_touch_finger_active(void) { }
void bloc_cursor_owner_reset(void) { }
bool mouse_air_cursor_owned(void) { return false; }
/* 拖曳/長按的 BLE HID 觸控輔助 (ble_hid.c, excluded on PC sim) — 2026-07-16/17 dial/
   拖曳輪加的 extern,一直缺 stub;compile 段修通後 link 才曝出來,一併補齊。 */
void ble_hid_mouse_cancel_touch(void) { }
void ble_hid_mouse_disable_longpress(void) { }
bool ble_hid_mouse_drag_edge_pan(uint16_t x, uint16_t y) { (void)x; (void)y; return false; }
void ble_hid_mouse_drag_edge_pan_stop(void) { }
/* 媒體 raw 轉送的 GUI 消化端 (communicate_parse_skailink.c, excluded on PC sim) —
   ui_handler 的 LVGL_MSG_TYPE_MEDIA_STATE_RAW case 引用。 */
void media_state_apply_pending(void) { }
/* 手寫候選字 0x1c 的 GUI 消化端(同上,communicate_parse_skailink.c excluded)。 */
void handwrite_cand_apply_pending(void) { }
void set_voice_recognition_notified_from_mouse(bool status) { (void)status; }
/* device-page trackpad → phone relay switch (ble_hid.c, excluded on PC sim).
   Called by device_pager.c (set) and hid_mouse.c (get, back routing). */
void ble_hid_mouse_set_app_route(bool on) { (void)on; }
bool ble_hid_mouse_app_route(void) { return false; }
void ble_hid_mouse_set_web_route(bool on) { (void)on; }
bool ble_hid_mouse_relay_route(void) { return false; }

/* ---- 2026-06-25: symbols added by recent WIP whose owning TUs are excluded
   from the PC sim (BLE communicate send-path, audio mic HAL, instruction-op
   queue, pending-instruction batch). No-op stubs keep the linker happy; the
   sim verifies UI layout, not these data paths. Signatures mirror
   communicate_task.h / the mic + instruction-op decls. */
/* communicate_task.h */ bool commu_send_heart_curve_skip(uint32_t timestamp, uint8_t reason) { (void)timestamp; (void)reason; return false; }
/* communicate_task.h */ bool commu_send_wear_diag(uint32_t ts, uint8_t evt, uint8_t status, uint16_t dc_q4, uint16_t pi_e6, uint16_t pi_range_e6, uint16_t imu_var_e4) { (void)ts; (void)evt; (void)status; (void)dc_q4; (void)pi_e6; (void)pi_range_e6; (void)imu_var_e4; return false; }
/* communicate_task.h */ bool commu_send_conv_close(void) { return false; }
/* communicate_task.h */ bool commu_send_conv_open(const char *title, const char *id, uint8_t index) { (void)title; (void)id; (void)index; return false; }
/* communicate_task.h */ bool commu_send_conv_send(const char *text) { (void)text; return false; }
/* communicate_task.h */ bool commu_send_skaibar_dismiss(void) { return false; }
/* communicate_task.h */ bool commu_send_skaibar_view(char cat) { (void)cat; return false; }
/* communicate_task.h */ bool commu_send_skaibar_open_device(bool force_open) { (void)force_open; return false; }
/* communicate_task.h */ bool commu_send_skaibar_open_device_ex(bool force_open, bool input_only) { (void)force_open; (void)input_only; return false; }
/* communicate_task.h */ bool commu_send_lift_input_commit(const char *dest) { (void)dest; return false; }
/* communicate_task.h */ bool commu_send_lift_input_caret(int pos, const char *text) { (void)pos; (void)text; return false; }
/* communicate_task.h */ bool commu_send_lift_input_cancel_segment(void) { return false; }
/* communicate_task.h */ bool commu_send_voice_station_commit(const char *dest, const char *text) { (void)dest; (void)text; return false; }
/* communicate_task.h */ bool commu_send_voice_station_preview(const char *text) { (void)text; return false; }
/* communicate_task.h */ bool commu_send_lift_input_delete(void) { return false; }
/* communicate_task.h */ bool commu_send_lift_input_delete_range(int from, int to) { (void)from; (void)to; return false; }
/* communicate_task.h */ bool commu_send_device_info(void) { return false; }
/* communicate_task.h */ bool commu_send_hr_cont(uint32_t base_ts, uint8_t interval_s, uint8_t count, const uint8_t *bpm, const uint8_t *qscore, const uint8_t *qlevel) { (void)base_ts; (void)interval_s; (void)count; (void)bpm; (void)qscore; (void)qlevel; return false; }
/* communicate_task.h */ bool commu_send_sleep_diag(uint32_t ts, uint16_t score, uint8_t hr, uint8_t hr_std, uint8_t stage, uint8_t veto, uint8_t rhr, uint8_t worn, uint8_t rest, uint8_t fresh, uint16_t total, uint16_t deep, uint16_t rem, uint16_t light, uint16_t pi_e3, uint16_t frame_pct, uint16_t rate_info) { (void)ts; (void)score; (void)hr; (void)hr_std; (void)stage; (void)veto; (void)rhr; (void)worn; (void)rest; (void)fresh; (void)total; (void)deep; (void)rem; (void)light; (void)pi_e3; (void)frame_pct; (void)rate_info; return false; }
/* communicate_task.h */ bool commu_send_skaiapp_ack(const char *id, int code) { (void)id; (void)code; return false; }
/* communicate_task.h */ bool commu_send_skaiapp_voice(const char *app_id, const char *memo_id) { (void)app_id; (void)memo_id; return false; }
/* communicate_task.h */ bool commu_send_skaiapp_action(const char *app_id, const char *action_id) { (void)app_id; (void)action_id; return false; }
/* communicate_task.h */ bool commu_send_skaiapp_run(const char *app_id, const char *ev, const char *r, const char *line) { (void)app_id; (void)ev; (void)r; (void)line; return false; }
/* communicate_task.h */ bool commu_send_device_drag(int permille, const char *to_device_id, int to_tab) { (void)permille; (void)to_device_id; (void)to_tab; return false; }
/* communicate_task.h */ bool commu_send_phone_tab_pick(int index) { (void)index; return false; }
/* hid_mouse (watch-only) */ bool get_switch_freehand_mode(void) { return false; }
/* communicate_task.h */ bool commu_send_conv_avatar_req(const char *av) { (void)av; return false; }
/* mic/audio HAL — excluded on PC */ uint16_t mic_get_rms_level(void) { return 0; }
/* mic/audio HAL — excluded on PC */ bool mic_get_vad_active(void) { return false; }
/* communicate_task.h */ bool commu_send_conv_list_req(const char *device) { (void)device; return false; }
/* communicate_task.h */ bool commu_send_conv_new_ex(const char *device, const char *text) { (void)device; (void)text; return false; }
/* communicate_task.h */ bool commu_send_media_volume(int percent) { (void)percent; return false; }
/* communicate_task.h */ bool commu_send_tv_key(const char *verb) { (void)verb; return false; }
/* communicate_task.h */ bool commu_send_hr_burst(uint32_t ts, uint32_t dur_ms, uint32_t samples, uint16_t reads, uint16_t readfail, uint16_t frame_pct, uint16_t rate_info, uint8_t extends, uint8_t best, uint8_t reason, uint8_t power_veto) { (void)ts; (void)dur_ms; (void)samples; (void)reads; (void)readfail; (void)frame_pct; (void)rate_info; (void)extends; (void)best; (void)reason; (void)power_veto; return false; }
/* communicate_task.h */ bool commu_send_hr_window_raw(uint32_t ts, int64_t fit_a_q16, int64_t fit_b_q16, uint8_t shift, uint16_t first_index, uint16_t count, const int16_t *win) { (void)ts; (void)fit_a_q16; (void)fit_b_q16; (void)shift; (void)first_index; (void)count; (void)win; return false; }
/* communicate_parse_skailink.c — owning TU excluded on PC */ void tv_state_apply_pending(void) { }
/* communicate_parse_skailink.c — owning TU excluded on PC */ void voice_ai_result_apply_pending(void) { }
/* communicate_parse_skailink.c — owning TU excluded on PC */ void phone_tabs_apply_pending(void) { }
/* communicate_parse_skailink.c — owning TU excluded on PC. Sim `pc_fake 1` hands a fake
   window list over the same GUI-thread path as the real 0x32 (msh thread → lvgl msg). */
#include "ui_handler.h"
static const char *s_sim_pc_tasks;
void pc_tasks_sim_inject(const char *json)
{
    s_sim_pc_tasks = json;
    lvgl_msg_t msg;
    msg.type = LVGL_MSG_TYPE_PC_TASKS_RAW;
    lvgl_send_msg(msg);
}
void pc_tasks_apply_pending(void)
{
    extern void pc_link_set_tasks_json(const char *json);
    const char *j = s_sim_pc_tasks;
    s_sim_pc_tasks = NULL;
    if (j)
        pc_link_set_tasks_json(j);
}
/* communicate_task.h */ bool commu_send_pc_task_pick(const char *device_id, int index) { (void)device_id; (void)index; return false; }
/* communicate_task.h */ bool commu_send_pc_tasks_req(void) { return false; }
/* ble_hid.h */ void BLE_HID_Keyboard_Combo(uint8_t modifier, uint8_t key) { (void)modifier; (void)key; }
/* ble_hid.h */ void BLE_HID_Keyboard_Key(uint8_t usage, bool down) { (void)usage; (void)down; }
/* ble_hid.h */ void BLE_HID_Mouse_Move(int8_t dx, int8_t dy) { (void)dx; (void)dy; }

/* Radio/DFU adapter: notification parsing itself runs unchanged on PC. */
void mark_ota_started(void) { }
void stop_ble_dfu_thread(void) { }
void verify_and_upgrade_dfu_image(void) { }
void set_ble_dfu_thread_run(int run) { (void)run; }
void handle_ble_dfu_data(uint8_t *buf, uint16_t len) { (void)buf; (void)len; }
bool commu_send_file_sync_result(uint8_t result) { (void)result; return false; }
bool commu_send_watch_system_sync(void) { return false; }

bool commu_send_instruction_list_resync(uint32_t id, uint32_t scope) { (void)id; (void)scope; return false; }
bool commu_send_notification_reply(const char *json, uint16_t length) { (void)json; (void)length; return false; }
