/**
*****************************************************************************************
*     Copyright(c) 2017, Realtek Semiconductor Corporation. All rights reserved.
*****************************************************************************************
   * @file      communicate_task.h
   * @brief     Routines to create App task and handle events & messages
   * @author    howie
   * @date      2019-12-26
   * @version   v1.0
   **************************************************************************************
   * @attention
   * <h2><center>&copy; COPYRIGHT 2017 Realtek Semiconductor Corporation</center></h2>
   **************************************************************************************
  */
#ifndef _COMMUNICATE_TASK_H_
#define _COMMUNICATE_TASK_H_

#include <stdbool.h>
#include <stdint.h>

/*============================================================================*
 *                              Direct Send API
 *  Each function builds the packet and sends it via BLE notify directly.
 *  Returns true on success, false if disconnected or send failed.
 *============================================================================*/

/* ADR-0008 E7: watch→phone uplink — the watch's active-target device selection
   (sent on tileview page change). JSON {"device_id":"..."} over 0x20/0x05. */
bool commu_send_active_device(const char *device_id);
void commu_active_device_forget(void); /* link down → phone dropped the target; next send must not be de-duped */
bool commu_send_active_device_force(const char *device_id); /* mouse page: always send (phone ignores same id) */

/* Opt-in developer web control (0x20/0x2f); no effect on ordinary mouse reports. */
void commu_web_control_enable(bool enabled);
void commu_web_control_route(bool web_route);
void commu_web_control_active(bool active);
void commu_send_pointer_busy(bool on);
bool commu_send_widget_req(uint32_t seq);   /* KEY_WIDGET_EVENT {"req":1,"seq":N} */
bool commu_send_widget_tap(const char *id); /* KEY_WIDGET_EVENT {"tap":"<id>"} */
bool commu_send_widget_json(const char *json); /* KEY_WIDGET_EVENT {"act":..,"w":..} (v2) */
void commu_web_control_touch(bool down);
void commu_web_control_motion(float yaw_right_dps, float pitch_down_dps);
void commu_web_control_disconnect(void);

bool commu_send_bond_success(void);
bool commu_send_bond_fail(void);
bool commu_send_login_success(void);
bool commu_send_login_fail(void);

/* Settings */
bool commu_send_alarm_settings(void);
bool commu_send_hour_format(void);
bool commu_send_distance_unit(void);
bool commu_send_oled_display_time(uint8_t time);
bool commu_send_language(void);
bool commu_send_dial_change(void);

/* Health */
bool commu_send_sport_data(void);
bool commu_send_heart_data(int hr);
/* Background daily HR-curve point: a timestamped ambient HR sample (taken
   ~every 15 min by the LCPU sampler). Phone accumulates these into a daily
   heart-rate curve. Distinct from commu_send_heart_data (live single value). */
bool commu_send_heart_curve_sample(uint32_t timestamp, uint8_t bpm,
                                   uint8_t worn);
/* Why an HR point was NOT recorded for a 5-min bucket (timestamp + reason code).
   Mirrors commu_send_heart_curve_sample; phone draws it as a coloured gap on
   the HR curve. Reason codes frozen in ADR-0011 D2. */
bool commu_send_heart_curve_skip(uint32_t timestamp, uint8_t reason);
/* Wear-detect diagnostic record (KEY_WEAR_DIAG 0x12, 16B LE — was 14B before
   2026-08-31, when base_q4 was appended). Cable-less units have no serial
   console; the phone appends these to a daily CSV for offline night-time
   threshold analysis. evt codes 1..8 frozen (watch_sys_service.h). */
bool commu_send_wear_diag(uint32_t ts, uint8_t evt, uint8_t status,
                          uint16_t dc_q4, uint16_t pi_e6,
                          uint16_t pi_range_e6, uint16_t imu_var_e4,
                          uint16_t base_q4);
/* Per-minute sleep-fusion diagnostic (KEY_SLEEP_DIAG 0x13, 14B LE). Phone
   appends to a daily CSV for offline SQI + missed-night analysis. Temporary. */
bool commu_send_sleep_diag(uint32_t ts, uint16_t score, uint8_t hr,
                           uint8_t hr_std, uint8_t stage, uint8_t veto,
                           uint8_t rhr, uint8_t worn, uint8_t rest,
                           uint8_t fresh, uint16_t total, uint16_t deep,
                           uint16_t rem, uint16_t light, uint16_t pi_e3,
                           uint16_t frame_pct, uint16_t rate_info,
                           uint16_t own_info, uint8_t rep_pct,
                           uint16_t accel_act);
/* One 10.24 s window of detrended raw PPG (KEY_HR_WINDOW_DUMP 0x16), captured
   when hr_autocorr produced an implausible estimate. At most one per burst.
   Exists because the offline synthetic suite cannot reproduce the field
   failures — the failing window itself has to come back. Temporary.
   acc[] is the paired wrist movement over the same window, decimated 4:1 and
   scaled down by acc_shift powers of two (@ref hr_autocorr_last_accel); pass
   acc_count 0 to omit it. Appended after the samples, so version skew in either
   direction degrades to "no accel" rather than to a misparse. */
/* One finished burst: how long it ran, how much data reached our ring, and what
   came out (@ref KEY_HR_BURST_SUMMARY). */
bool commu_send_hr_burst(uint32_t ts, uint32_t dur_ms, uint32_t samples,
                         uint16_t reads, uint16_t readfail, uint16_t frame_pct,
                         uint16_t rate_info, uint8_t extends, uint8_t best,
                         uint8_t reason, uint8_t power_veto);

/* One chunk of the SAME window at full precision, invertible back to raw
   sensor counts (@ref KEY_HR_WINDOW_RAW). count <= 128; the caller sends two
   chunks per window and repeats the fit in both. */
bool commu_send_hr_window_raw(uint32_t ts, int64_t fit_a_q16, int64_t fit_b_q16,
                              uint8_t shift, uint16_t first_index,
                              uint16_t count, const int16_t *win);

bool commu_send_hr_window(uint32_t ts, uint8_t bpm, uint8_t conf,
                          uint16_t count, const int8_t *win,
                          uint16_t acc_count, uint8_t acc_shift, const int8_t *acc);
/* One minute of raw 1 Hz continuous-HR samples (KEY_HR_CONT_DIAG 0x15). Only
   emitted while the Settings "continuous HR" diagnostic toggle is on; it exists
   to test whether the nightly 2x survives when the HBA algorithm is never
   cold-restarted. Temporary — remove with the experiment. */
bool commu_send_hr_cont(uint32_t base_ts, uint8_t interval_s, uint8_t count,
                        const uint8_t *bpm, const uint8_t *qscore,
                        const uint8_t *qlevel, const uint8_t *accst,
                        const uint8_t *accel, const uint16_t *pi_e3);
/* Push current SkaiWatchSys.sleep_state to the phone via KEY_RETURN_SLEEP_DATA.
   Called on every stage transition received from LCPU. The dart-side
   parser must mirror the layout of watch_sys_sleep_state_t. */
bool commu_send_sleep_data(void);

/* Control */
bool commu_send_phone_control_cmd(void);
bool commu_send_find_mobile(void);
bool commu_send_media_control(void);
bool commu_send_volume_percentage(uint8_t volume);

/* Notification */
bool commu_send_charge_status(void);
bool commu_send_weather_request(void);
bool commu_send_remote_input(const char *json);
bool commu_send_dismiss_notification(const char *id);
/* watch->phone incoming-call action, keyed by the forwarded notification id
   (may be "" when the caller id is unknown -- the phone then acts on whatever
   call is currently ringing). The phone answers / rejects on our behalf and
   reports back with KEY_CALL_ACTION_RESULT. This is the fallback for the
   Android case where the watch is not bonded as an HFP hands-free device, so
   the local AT ATA / CHUP has nothing to talk to. */
bool commu_send_call_accept(const char *id);
bool commu_send_call_refuse(const char *id);
bool commu_send_user_speaking_state(uint8_t status);
bool commu_send_chat_with_ai(const char *json);
bool commu_send_battery_level(uint8_t level);
/* Raw battery voltage in millivolts, sent as uint16 big-endian alongside the
 * standard BAS level notify so the phone-side dev tooling can log the analog
 * value at receive time. */
bool commu_send_battery_voltage(uint16_t millivolts);
/* Unconditional level + charge-status + voltage burst. Bypasses the
 * change-only gate in bloc_notify_battery_level, which is what makes the
 * ordinary path invisible to a phone that attached mid-plateau. Called on
 * KEY_REQUEST_BATTERY and once per CCCD-subscribe (the "reborn intro"). */
bool commu_send_battery_snapshot(void);
bool commu_send_update_instruction(const char *json);
bool commu_send_get_instruction_img(const char *id);
bool commu_send_skaibar_selected(uint8_t idx);
bool commu_send_skaibar_committed(uint8_t idx);
/* device-list option uplink, SKAI_LINK group, by 0-based index */
bool commu_send_option_commit(uint8_t idx);   /* option TAPPED   -> KEY_ACTION_SELECT (0x06) */
bool commu_send_option_focus(uint8_t idx);    /* option SCROLLED -> KEY_ACTION_FOCUS  (0x07) */

/* device-page trackpad relay uplink, SKAI_LINK group. Only the right-side device
   page's hosted mouse routes here (the standalone APP_ID_MOUSE app keeps BLE HID);
   the phone actuates these on the active target device. */
bool commu_send_mouse_move(int dx, int dy);            /* -> KEY_MOUSE_MOVE   (0x08) */
bool commu_send_mouse_button(uint8_t btn, uint8_t act);/* -> KEY_MOUSE_BUTTON (0x09) btn 0=L 1=R; act 0=up 1=down 2=click */
bool commu_send_mouse_scroll(int dx, int dy);          /* -> KEY_MOUSE_SCROLL (0x0A) wheel=dy pan=dx */
bool commu_send_mouse_back(void);                      /* -> KEY_MOUSE_BACK   (0x0B) */
bool commu_send_gesture_click_mode(bool on);           /* -> KEY_GESTURE_CLICK (0x27) */
/* Trackpad-hold radial dial uplink (standalone mouse app). phase ∈ start|update|end;
   dir -1..7 (0=up CW, -1=centre dead-zone); mag 0..1000. Full contract at KEY_DIAL_DIR. */
bool commu_send_dial_dir(const char *phase, int dir, int mag); /* -> KEY_DIAL_DIR (0x1a) */
bool commu_send_device_drag(int permille, const char *to_device_id, int to_tab); /* -> KEY_DEVICE_DRAG (0x26) */
bool commu_send_phone_tab_pick(int index); /* -> KEY_PHONE_TAB_PICK (0x2d) */
/* 側立手寫 ink 串流:caller 自組 JSON({"ph":"start|d|m|h|u|end",...},變長點批次)。
   Full contract at KEY_HANDWRITE. */
bool commu_send_handwrite(const char *json); /* -> KEY_HANDWRITE (0x1b) */
/* Media transport relay to the active target device (mouse app media centre).
   cmd ∈ playPause|next|previous|volumeUp|volumeDown — air-mouse mediaControl verbs.
   Distinct from commu_send_media_control() above, which drives the phone's own media. */
bool commu_send_media_relay(const char *cmd);          /* -> KEY_MEDIA_CONTROL (0x18) */
bool commu_send_media_volume(int percent);            /* -> KEY_MEDIA_CONTROL (0x18) {"cmd":"setVolume","value":0-100} 音量條:絕對值 */
bool commu_send_skaibar_dismiss(void);                 /* -> KEY_SKAIBAR_DISMISS (0x0C) cancel-close, no commit */
bool commu_send_skaibar_view(char cat);                /* -> KEY_SKAIBAR_VIEW_CHANGE (0x0D) view opened: '@'/'/'/0=bar */
bool commu_send_skaibar_open_device(bool force_open);  /* -> KEY_SKAIBAR_OPEN_DEVICE (0x0E) {"forceOpen":bool} mouse app: open single controlled device's skaibar; force_open=false is the legacy lift-gesture direct voice-input flow (desktop may defer to a focused external text input) */
bool commu_send_skaibar_open_device_ex(bool force_open, bool input_only); /* -> KEY_SKAIBAR_OPEN_DEVICE (0x0E) {"forceOpen":bool,"inputOnly":bool} 立起輸入面板:input_only=true 讓電腦只留輸入框、記住聚焦欄位當 icon_send 目的地 */
bool commu_send_lift_input_commit(const char *dest); /* -> KEY_LIFT_INPUT_COMMIT (0x1d) {"dest":"field"|"skaibar"} 立起面板送出去處(文字由手機端持有) */
bool commu_send_lift_input_caret(int pos, const char *text); /* -> KEY_LIFT_INPUT_CARET (0x1e) {"pos":N,"text":"..."} 插入點(字元索引)+手錶當下顯示的文字,供手機重新對齊 */
bool commu_send_voice_station_commit(const char *dest, const char *text); /* -> KEY_LIFT_INPUT_COMMIT (0x1d) {"dest":...,"text":"..."} 滑鼠 app 語音站:文字真相在手錶本地,故一併帶上 */
bool commu_send_voice_station_preview(const char *text); /* -> KEY_LIFT_INPUT_CARET (0x1e) {"preview":"..."} 語音站:把手錶當下的文字推給電腦顯示 */
bool commu_send_lift_input_cancel_segment(void); /* -> KEY_LIFT_INPUT_CARET (0x1e) {"cancel":true} 丟掉這次按住錄到的那一段(長按講話中途改成框選) */
bool commu_send_voice_ai(int id, const char *op, const char *text); /* -> KEY_VOICE_AI (0x2a) 語音 AI logo 潤色/修改請求 */
bool commu_send_lift_input_delete(void); /* -> KEY_LIFT_INPUT_DELETE (0x1f) {} 刪掉插入點前一個字(長按由手錶 timer 重送) */
bool commu_send_lift_input_delete_range(int from, int to); /* -> KEY_LIFT_INPUT_DELETE (0x1f) {"from":N,"to":M} 刪掉框選的那一段(字元索引,半開區間) */

/* @-conversation chat-room uplink, SKAI_LINK group (P5 "run @ chat on the watch"). */
bool commu_send_conv_open(const char *title, const char *id, uint8_t index); /* -> KEY_CONV_OPEN  (0x0F) open the tapped @-contact's chat room */
bool commu_send_conv_send(const char *text);                                 /* -> KEY_CONV_SEND  (0x10) send one turn (mic→V2T transcript) */
bool commu_send_conv_close(void);                                            /* -> KEY_CONV_CLOSE (0x11) leave the chat room (back) */
bool commu_send_conv_list_req(const char *device);                           /* -> KEY_CONV_LIST_REQ (0x21) (re)push sessions; NULL/"" = every desktop */
bool commu_send_conv_new(const char *device);                                /* -> KEY_CONV_NEW  (0x24) create a session on that desktop (answered by KEY_CONV_LIST) */
bool commu_send_conv_avatar_req(const char *av);                             /* -> KEY_CONV_AVATAR_REQ (0x25) 要一張還沒有的 Bot 頭像(內容雜湊當鍵) */
bool commu_send_conv_new_ex(const char *device, const char *text);           /* -> KEY_CONV_NEW  (0x24) {"device":..,"text":".."} 帶第一句去建 —— Hermes 只在有訊息後才落地,空的建立等於沒發生 */

/* TV remote (APP_ID_TV_REMOTE) -> KEY_TV_CONTROL (0x22) {"cmd":"<verb>"}.
   Brand-neutral verbs only — power/up/down/left/right/ok/back/home/volumeUp/
   volumeDown/mute/playPause, plus discover/pair. The phone owns discovery,
   pairing and the per-vendor driver; see communicate_parse_skailink.h 0x22. */
bool commu_send_tv_key(const char *verb);

/* SkaiApp AI-generated mini-apps (SkaiLink ADR-0037). */
bool commu_send_skaiapp_ack(const char *id, int code);                       /* -> KEY_SKAIAPP_ACK (0x15) install/remove result */
bool commu_send_skaiapp_voice(const char *app_id, const char *memo_id);      /* -> KEY_SKAIAPP_VOICE (0x16) 🎤 voice-fill a memo */
bool commu_send_skaiapp_action(const char *app_id, const char *action_id);   /* -> KEY_SKAIAPP_ACTION (0x28) run one of the user's phone Actions */
bool commu_send_skaiapp_run(const char *app_id, const char *ev, const char *r, const char *line); /* -> KEY_SKAIAPP_RUN (0x29) JS app install/run/log report */

/* Sensor */
bool commu_send_linear_acce_buffer(const uint8_t *acce, uint16_t length);
bool commu_send_gsensor_gyro_buffer(const uint8_t *buf, uint16_t length); /* -> KEY_GSENSOR_SAMPLE_GYRO (0x55) */

/* File sync */
bool commu_send_start_sync_file(uint32_t total_size);
bool commu_send_sync_file(const uint8_t *chunk, uint16_t length);
bool commu_send_end_sync_file(void);
bool commu_send_file_compare_result(uint8_t result);
bool commu_send_file_sync_result(uint8_t result); /* watch -> phone: 1 = file written OK, 0 = failed */

/* Other */
bool commu_send_bluetooth_log(const char *log);
bool commu_send_watch_system_sync(void);
bool commu_send_ota_status(uint8_t status);
bool commu_send_instruction_list_resync(uint32_t id, uint32_t scope);
bool commu_send_notification_reply(const char *json, uint16_t length);
bool commu_send_device_info(void);
bool commu_send_model_versions(void);

#endif

