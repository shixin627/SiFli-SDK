#ifndef __WATCH_UI_HANDLER_H__
#define __WATCH_UI_HANDLER_H__

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdint.h>
#include <stdbool.h>
#include "board.h"
#include "lvgl.h"
#include "bloc_control.h"
#include "bloc_notification.h"
#include "common_widget.h"
#include "ui_helper.h"

#define APP_ID_QRCODE "qrcode"
#define APP_ID_MAIN "Main"
#define APP_ID_CALCULATOR "calculator"
#ifndef APP_WATCH_LITE_OS /* lite OS:計時器、天氣、鬧鐘 app 都不編,入口一併拿掉 */
#define APP_ID_TIMER "timer"
#endif
#define APP_ID_EXERCISE "exercise"
#define APP_ID_FLASHLIGHT "flashlight"
/* In-watch @-conversation chat room, opened from the left page as a real gui_app (lv_chat_page.c)
   so the framework pauses Main while the room is up instead of stacking it on lv_layer_top. */
#define APP_ID_CHAT "chat"
#define APP_ID_MOUSE "mouse"
/* TV remote — brand-neutral key surface; the phone owns discovery + the vendor
   driver (see SKAI_LINK KEY_TV_CONTROL 0x22 / KEY_TV_STATE 0x23). */
#define APP_ID_TV_REMOTE "tv_remote"
#define APP_ID_INTERACT "interact"
#define APP_ID_MESSAGE "message"
#define APP_ID_RECORDER "recorder"
#define APP_ID_SETTING "setting"
#define APP_ID_SPEECH "speech"
#ifndef APP_WATCH_LITE_OS
#define APP_ID_WEATHER "weather"
#endif
#define APP_ID_PHOTO "photo"
#ifndef APP_WATCH_LITE_OS /* lite OS:沒有音樂 app,只留通知欄的媒體卡片 */
#define APP_ID_MEDIA "media"
#endif
#define APP_ID_INCOMING_CALL "incoming_call"
#ifndef APP_WATCH_LITE_OS /* lite OS:充電改由錶盤上方 header 顯示,不註冊充電 app */
#define APP_ID_BATTERY "battery"
#endif
#define APP_ID_CAMERA "camera"
// #define APP_ID_SLEEP "sleep"   /* Sleep UI app removed; sleep data still uploaded via commu_send_sleep_data() */
// ----- Todo
#ifndef APP_WATCH_LITE_OS
#define APP_ID_ALARM "alarm"
#endif
/* SkaiApp host — AI-generated declarative mini-apps (SkaiLink ADR-0037) */
#define APP_ID_SKAIAPP "skaiapp"
#ifdef PKG_USING_QUICKJS
    /* Sandboxed JS app host (ADR-0019 Phase 3). Separate from SkaiApp: the
       declarative host renders a package, this one runs an interpreter. */
    #define APP_ID_SKAIJS "skaijs"
#endif
// ----- Dev
#ifndef APP_WATCH_LITE_OS /* lite OS:沒有手勢辨識執行緒,手勢 app 沒有作用 */
#define APP_ID_GESTURE "gesture"
#endif
#define APP_ID_GAME_DINOSAUR "game_dinosaur"
#if !kReleaseMode
#define APP_ID_FILE_BROWSER "file_browser"
#endif

    typedef enum
    {
        app_id_mainmenu,
        app_id_ai,
        app_id_recorder,
        app_id_flashlight,
        app_id_mouse,
        app_id_media,
        app_id_weather,
        app_id_exercise,
        app_id_alarm,
        app_id_setting,
        app_id_calculator,
        app_id_timer,
        app_id_gesture,
        app_id_notification,
        app_id_speech,
        app_id_interact,
        app_id_thirty,
        app_id_game_dinosaur,
        app_id_photo,
        app_id_sleep,
        app_id_skaiapp,
        app_id_tv_remote,
    } watch_app_id_t;

    enum
    {
        LVGL_MSG_TYPE_UNKNOWN = 0,
        /***** Media event ******/
        LVGL_MSG_TYPE_MEDIA_TITLE,
        /* KE_EVT2→GUI 媒體轉送(2026-07-18 STKOF 治本):raw payload 在單槽,GUI 端
           media_title_apply_pending()/media_state_apply_pending() 消化。 */
        LVGL_MSG_TYPE_MEDIA_TITLE_RAW,
        LVGL_MSG_TYPE_MEDIA_STATE_RAW,
        /* 手寫候選字(0x1c)下行:同上單槽 raw,GUI 端 handwrite_cand_apply_pending()。 */
        LVGL_MSG_TYPE_HANDWRITE_CAND_RAW,
        /* TV 綁定狀態(0x23)下行:同上單槽 raw,GUI 端 tv_state_apply_pending()。 */
        LVGL_MSG_TYPE_TV_STATE_RAW,
        /* 手機分頁清單(0x2c)下行:同上單槽 raw,GUI 端 phone_tabs_apply_pending()。 */
        LVGL_MSG_TYPE_PHONE_TABS_RAW,
        /* 電腦視窗清單(桌面 app 經 PC-link GATT 寫入):單槽 raw,GUI 端 pc_link_apply_pending_tasks()。 */
        LVGL_MSG_TYPE_PC_TASKS_RAW,
        /* 語音 AI logo 結果(0x2b)下行:同上單槽 raw,GUI 端 voice_ai_result_apply_pending()。 */
        LVGL_MSG_TYPE_VOICE_AI_RESULT_RAW,
        /* 語音 AI logo 按住時的修改指示逐字稿:單槽,GUI 端 voice_ai_logo_apply_instruction()。 */
        LVGL_MSG_TYPE_VOICE_AI_INSTRUCTION,
        LVGL_MSG_TYPE_MEDIA_IMG,
        LVGL_MSG_TYPE_MEDIA_HEADER_IMG,
        LVGL_MSG_TYPE_MEDIA_VOLUME,
        /***** IMU event ******/
        LVGL_MSG_TYPE_IMU_ACC,
        LVGL_MSG_TYPE_IMU_GYRO,
        LVGL_MSG_TYPE_IMU_ATTITUDE,

        /***** HR event ******/
        LVGL_MSG_TYPE_HR,
        /***** Battery event ******/
        LVGL_MSG_TYPE_BATTERY_VOLTAGE,
        LVGL_MSG_TYPE_BATTERY_LEVEL,
        LVGL_MSG_TYPE_CHARGE_STATUS,
        /***** Notification event ******/
        LVGL_MSG_TYPE_NOTIFICATION,
        /* calendar */
        LVGL_MSG_TYPE_CALNEDAR,
        LVGL_MSG_TYPE_REFRESH_CALENDAR_WIDGET,
        /* weather */
        LVGL_MSG_TYPE_REFRESH_WEATHER_WIDGET,
        /***** message ******/
        LVGL_MSG_TYPE_MESSAGE,
        LVGL_MSG_TYPE_MESSAGE_STREAM,
        LVGL_MSG_TYPE_INPUT_MESSAGE,
        /***** Watchface ******/
        LVGL_MSG_TYPE_WATCHFACE,
        /***** Mic ******/
        LVGL_MSG_TYPE_MIC,
        LVGL_MSG_TYPE_VAD_STATUS,
        /***** [test] Remote control pageview ******/
        LVGL_MSG_TYPE_PAGEVIEW_ACTION,
        /***** [test] Remote control launcher ******/
        LVGL_MSG_TYPE_LAUNCHER_ACTION,
        /***** virtual gesture event ******/
        LVGL_MSG_TYPE_LONGPRESS_EVENT,
        /* 雙擊(2026-09-07):兩個 tap 相距 150~600ms。這是「額外」的事件 —— 兩下各自
           仍照 tap 走,沒人掛 handle_double_tap_event 就什麼都不發生。 */
        LVGL_MSG_TYPE_DOUBLE_TAP_EVENT,
        LVGL_MSG_TYPE_UNGRAB_EVENT,
        LVGL_MSG_TYPE_BACK_EVENT,
        /***** Indicator ******/
        LVGL_MSG_TYPE_TAP_INDICATOR,
        LVGL_MSG_TYPE_UNGRAB_INDICATOR,
        LVGL_MSG_TYPE_UNKNOWN_INDICATOR,
        LVGL_MSG_TYPE_RELEASE_INDICATOR,
        LVGL_MSG_TYPE_BAD_SIGNAL_INDICATOR,
        LVGL_MSG_TYPE_SPEECH_INDICATOR,
        LVGL_MSG_TYPE_WAITING_INDICATOR,
        LVGL_MSG_TYPE_HIDDEN_INDICATOR,
        LVGL_MSG_TYPE_SPEECH_SHOW_BG,
        LVGL_MSG_TYPE_UPDATE_PROCESS_TOOLKIT,
        /***** Control ******/
        LVGL_MSG_TYPE_GYRO_SCROLL_LIST,
        /***** Mouse mode ******/
        LVGL_MSG_TYPE_MOUSE_OPEN_V2T,
        LVGL_MSG_TYPE_MOUSE_OPEN_SKAIBAR, /* 立起姿態→帶出立起輸入面板 (等同點底部 bar) */
        /* (LVGL_MSG_TYPE_MOUSE_CLOSE_LIFT_MIC 於 2026-07-31 移除:founder「放下不要直接
           退出」,手腕放下不再關面板,已無觸發源。) */
        LVGL_MSG_TYPE_MOUSE_OPEN_KEYBOARD,
        LVGL_MSG_TYPE_MOUSE_INPUT_TEXT,
        /***** Loading ******/
        LVGL_MSG_TYPE_LOADING,
        /***** Time text ******/
        LVGL_MSG_TYPE_TIME_TEXT,
        /***** Bluetooth connection ******/
        LVGL_MSG_TYPE_BLUETOOTH_CONNECTION,
        /****Set app list opa****/
        LVGL_MSG_TYPE_APP_LIST_OPA,
        /****Set app list scroll bar****/
        LVGL_MSG_TYPE_APP_LIST_SCROLL_BAR_OFFSET,
        /****SEND MESSAGE****/
        LVGL_MSG_TYPE_SEND_MESSAGE,
        /****SWITCH SELECTED****/
        LVGL_MSG_TYPE_SWITCH_SELECTED,
        /****MOVE QUICK BTN****/
        LVGL_MSG_TYPE_CONTROL_QUICK_BTN,
        /****MEDIA COUTROL****/
        LVGL_MSG_TYPE_MEDIA_CONTROL,
        LVGL_MSG_TYPE_VOLUME_CONTROL,
        /****WIDGETS COUTROL****/
        LVGL_MSG_TYPE_WIDGETS_CONTROL,
        LVGL_MSG_TYPE_HAND_UP,
        LVGL_MSG_TYPE_NAV_BAR_CONTROL,
        /****WIDGET LIST****/
        LVGL_MSG_TYPE_WIDGET_LIST_SELECT,
        /****OPEN STANDBY PAGE****/
        LVGL_MSG_TYPE_OPEN_STANDBY_PAGE,
        /****CLOSE STANDBY PAGE****/
        LVGL_MSG_TYPE_CLOSE_STANDBY_PAGE,
        /****OTA****/
        LVGL_MSG_TYPE_OTA_UPDATE,
        /****SCROLL MESSAGE PAGE****/
        LVGL_MSG_TYPE_OPEN_MESSAGE_PAGE,
        /****CLEAR NOTIFICATION INDICATIOR*/
        LVGL_MSG_TYPE_CLEAR_NOTIFICATION_BAR_INDICATOR,
        // --- file sync ---
        LVGL_MSG_TYPE_SYNC_STATUS,
        LVGL_MSG_TYPE_SYNC_PROGRESS,
        // --- toast ---
        LVGL_MSG_TYPE_TOAST,
        // motion control
        LVGL_MSG_TYPE_GRAVITY_INDICATOR,
        // --- refresh trigger activity ---
        LVGL_MSG_TYPE_TRIGGER_ACTIVITY,
        /****LVGL_MSG_AI****/
        LVGL_MSG_TYPE_AI_TAP_HINT,
        LVGL_MSG_TYPE_RESET_AI_WIDGET,
        /****header****/
        LVGL_MSG_TYPE_DIAL_HEADER_TIMER,
        /* Defer instruction-list rebuild to LVGL thread.
           BLE notify handlers run on KE_EVT2 (4KB stack) and the rebuild
           is too stack-heavy (FreeType + 10+ lv_obj_create) to run there. */
        LVGL_MSG_TYPE_REFRESH_INSTRUCTION_LIST,
        /* Apply a phone-pushed instruction batch (0x6B) on the LVGL thread.
           KE_EVT2 only heap-copies the JSON and posts this; the LVGL side
           parses + clears + applies + refreshes, so list_items[] has a single
           owner (fixes the KE_EVT2-vs-LVGL data race / wild-pointer crash). */
        LVGL_MSG_TYPE_APPLY_INSTRUCTION_BATCH,
        /* Defer instruction-list reset (scroll-to-end + dot reposition) to
           the LVGL thread. bloc_notification's interact_with_notification
           calls myLancher[...].reset_list() from KE_EVT2 when a phone
           notification arrives — that fires lv_obj_scroll_to_view which
           cascades through scroll events / scroll_list, blowing the 4KB
           BLE stack. */
        LVGL_MSG_TYPE_RESET_INSTRUCTION_LIST,
        /* Defer device_pager refresh to the LVGL thread (ADR-0008 E7).
           communicate_parse_skailink runs on KE_EVT2 (4KB BLE stack);
           device_pager_refresh() does load_devices_from_registry +
           lv_obj layout — same too-stack-heavy + not-thread-safe hazard as the
           instruction-list rebuild above. */
        LVGL_MSG_TYPE_REFRESH_DEVICE_PAGER,
        /* 重生自我介紹:手機(重新)訂閱 RX CCCD 後,main.c 的 one-shot timer 發此
           msg,LVGL thread 代為 commu_send_device_info()。software timer callback
           直接送 BLE 會在 rt_mutex_take assert(timer context 不可拿 mutex —
           2026-07-25 boot-loop 實證),必須 defer 到真 thread。 */
        LVGL_MSG_TYPE_SEND_DEVICE_INFO,
        /* Language switch: rebuild all persistent off-home views (instruction
           list, device pager, notification list, status-bar device-change bar)
           so their labels pick up the new locale. Sent from bloc_setting.c
           notify_language(). */
        LVGL_MSG_TYPE_REFRESH_LANGUAGE,
        /* Defer the @-conversation chat-room render to the LVGL thread:
           skai_chat_on_conv_state parses the BLE conv-state on KE_EVT2 (4KB BLE
           stack) into a pending buffer, then triggers this to rebuild the bubbles. */
        LVGL_MSG_TYPE_REFRESH_CHAT,
        /* Defer the watch-face session pager's rebuild to the LVGL thread. Same split as
           REFRESH_CHAT: skai_sessions_on_conv_list / _on_conv_state parse the BLE payload
           on KE_EVT2's 4KB stack into pending buffers, then trigger this to rebuild the
           pages / the open page's bubbles. */
        LVGL_MSG_TYPE_REFRESH_SESSIONS,
        /* Defer photo-album list refresh to the LVGL thread: bloc_filesystem's
           received_file_handler runs on the BLE parse thread (KE_EVT2, 4KB
           stack) when a phone-pushed photo finishes writing — rebuilding the
           list (image decode + lv_obj_create per thumbnail) is too
           stack-heavy and not thread-safe to run there. Same pattern as
           LVGL_MSG_TYPE_REFRESH_DEVICE_PAGER. */
        LVGL_MSG_TYPE_REFRESH_PHOTO_LIST,
        /* 錶盤長按 + 水平左右搖兩下 → 開滑鼠 app。搖晃判定在 motion thread
           (bloc_motion_tracking 的 watchface_shake_process),gui_app_run 只能在
           LVGL thread 呼叫,故走 msg 轉一手。 */
        LVGL_MSG_TYPE_WATCHFACE_SHAKE_OPEN_MOUSE,
        LVGL_MSG_TYPE_NOTIFICATION_REPLY,
        /* 錶盤 widget 列(0x37)下行(lite OS):單槽 raw,GUI 端 face_widget_apply_pending()。 */
        LVGL_MSG_TYPE_FACE_WIDGET_RAW,
    };

    typedef struct
    {
        float x;
        float y;
        float z;
    } SpaceVector;

    typedef struct
    {
        char *title;
        char *img_path;
    } MediaInfo;

    typedef struct
    {
        uint8_t app_id;
        bool is_gesture_activation;
        const char *app_name;
        void *param;
    } AppIntentUI;

    typedef struct
    {
        uint16_t gesture_position_x;
        uint16_t gesture_position_y;
    } gesture_position_t;

    typedef struct
    {
        uint8_t swich_quick_btn;
        uint16_t new_point;
    } QuickBtn;

    typedef struct
    {
        uint8_t type; // Message type
        // Flexible size Message data
        union
        {
            struct
            {
                uint8_t x;
                uint8_t y;
                uint8_t state;
            } touch;
            struct
            {
                uint8_t key;
                uint8_t state;
            } key;
            bool media_play_state;
            MediaInfo media_data;
            uint8_t media_volume;
            uint8_t amoled_brightness;
            SpaceVector imu_acc;
            SpaceVector imu_gyro;
            SpaceVector imu_attitude;
            uint16_t battery_voltage;
            uint8_t battery_level;
            bool charge_status;
            int hr;
            notification_t *notification;
            uint8_t watchface;
            uint8_t calendar_day;
            uint8_t opa;
            bool mic_state;
            uint8_t action;
            uint8_t gesture;
            struct
            {
                bool vibrate;
                lv_obj_t *obj_to_view;
            } scroll_action;
            bool scroll_up;
            QuickBtn quick_btn_action;
            gesture_position_t widgets_control;
            gesture_position_t media_control;
            uint8_t volume_control;
            int8_t movement;
            bool loading;
            bool switch_selected;
            AppIntentUI app_intent;
            char *message;
            bool bluetooth_connection;
            uint8_t ota_update;
            char *app_message;
            bool sync_state;
            int scroll_offset;
            bool ai_widget_bg_show;
        } data;
    } lvgl_msg_t;
    // create a struct containing the each message type's handle functions
    typedef struct
    {
        void (*handle_touch)(void *param);
        void (*handle_key)(void *param);
        void (*handle_bar_media_play_state)(void *param);
        void (*handle_bar_media_title)(void *param);
        void (*handle_app_media_play_state)(void *param);
        void (*handle_dial_media_play_state)(void *param);
        void (*handle_app_media_title)(void *param);
        void (*handle_app_media_img)(void *param);
        void (*handle_dial_media_title)(void *param);
        void (*handle_dial_media_img)(void *param);
        void (*handle_dial_media_header_title)(void *param);
        void (*handle_dial_media_header_img)(void *param);
        void (*handle_media_volume)(void *param);
        void (*handle_media_control)(gesture_position_t control);
        void (*handle_volume_control)(uint8_t control);
        void (*handle_widgets_control)(gesture_position_t control);
        void (*handle_hand_up)(bool action);
        void (*handle_nav_bar_control)(int8_t movement);
        void (*handle_imu_acc)(void *param);
        void (*handle_imu_gyro)(void *param);
        void (*handle_imu_attitude)(void *param);
        void (*handle_hr)(int hr);
        void (*handle_battery_voltage)(void *param);
        void (*handle_battery_percentage)(uint8_t level);
        void (*refresh_battery_level)(uint8_t level);
        void (*handle_charge_status)(void *param);
        void (*handle_notification)(void *param);
        void (*handle_new_notification)(void);
        void (*handle_dial_header_new_notification)(void);
        void (*refresh_calendar)(void);
        void (*refresh_message)(void);
        void (*refresh_message_stream)(char *text);
        void (*handle_input_message)(char *text);
        void (*handle_watchface)(void *param);
        void (*handle_mic)(void *param);
        void (*handle_vad_status)(bool status);
        void (*handle_pageview_action)(void *param);
        void (*handle_launcher_action)(void *param);
        void (*handle_ota_update)(uint8_t progress);
        void (*handle_control_quick_btn)(QuickBtn param);
        void (*handle_clear_notification_bar_indicator)(void);
        void (*handle_tap_event)(void);
        void (*handle_longpress_event)(void);
        void (*handle_double_tap_event)(void); /* 預設 NULL = 沒人用雙擊,忽略 */
        void (*handle_back_event)(void);
        void (*handle_grab_event)(void);
        void (*handle_ungrab_event)(void);
        void (*handle_loading)(bool loading);
        void (*handle_tap_indicator)(uint8_t gesture);
        void (*handle_gyro_scroll_list)(bool up);
        void (*handle_time_text)(void);
        void (*handle_bluetooth_connection)(bool connected);
        void (*handle_send_message)(void);
        void (*handle_set_instruction_list_opa)(uint8_t opa);
        void (*handle_switch_selected)(bool switch_selected);
        void (*handle_set_arc_stripe_external_offset)(int16_t offset_degrees);
        void (*handle_open_message_page_content)(void);
        void (*handle_refresh_calendar_widget)(void);
        void (*handle_refresh_dial_calendar_widget)(void);
        void (*handle_refresh_weather_widget)(void);
        void (*handle_refresh_dial_weather_widget)(void);
        void (*handle_file_sync)(bool state);
        void (*handle_sync_progress)(uint8_t progress);
        void (*handle_toast)(char *text);
        void (*handle_gravity_indicator)(uint8_t action);
    } lvgl_msg_handler_t;

    extern lvgl_msg_handler_t lvgl_msg_handler;
    extern void lvgl_send_msg(lvgl_msg_t msg);

    /* True if called from the LVGL/UI thread (where lv_timer_handler runs).
       Cross-thread callers (BLE notify on KE_EVT2, file-receive callback)
       should check this before invoking LVGL APIs and otherwise defer
       through lvgl_send_msg. The flag is populated lazily on the first
       process_lvgl_message() call, so it returns false until LVGL is
       running — that's the desired behaviour for early callers. */
    extern bool is_on_lvgl_thread(void);

    extern app_gesture_indicator_t *gui_app_get_gesture_indicator(void);
    extern bool is_ai_interface_active(void);
    extern void clear_all_handlers(void);
    extern void tap_indicator_builder(void *par,
                                      app_gesture_indicator_t *indicator);
    extern void open_watch_hint_builder(void *par,
                                        app_gesture_indicator_t *indicator);
    extern void unknown_indicator_builder(void *par,
                                          app_gesture_indicator_t *indicator);
    extern void ungrab_indicator_builder(void *par,
                                         app_gesture_indicator_t *indicator);
    extern void
    gesture_release_indicator_builder(void *par,
                                      app_gesture_indicator_t *indicator);
    extern void bad_signal_indicator_builder(void *par);
    extern void reset_lvgl_msg_handler(void);

    extern void change_flashlight_switch(bool state);

    extern bool get_scrolling_motor_vibrate_status(void);
    extern void enable_scrolling_motor_vibrate(void);
    extern void disable_scrolling_motor_vibrate(void);

    extern void refresh_charge_icon(void);

#ifdef __cplusplus
}
#endif

#endif //__WATCH_SYSTEM_INTERACT_H__
