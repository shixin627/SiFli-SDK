/*
 * SPDX-FileCopyrightText: 2019-2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */
/*********************
 *      INCLUDES
 *********************/
#include <stdlib.h>
#include "littlevgl2rtt.h"
#include "lvsf.h"
#include "lv_ext_resource_manager.h"
#include <rtdevice.h>
#ifndef _WIN32
    #include "drv_lcd.h"
#endif
#include "gui_app_fwk.h"
#include "lv_ex_data.h"
#include "app_mem.h"
#include "log.h"
#include "lvsf/lv_freetype.h"
#include "touch_state_manager.h"
#include "drv_touch.h"
#include "app_message.h"
#include "app_speech.h"
#include "app_mainmenu.h"
#include "ui_handler.h"
#include "lv_chat_page.h" /* CHAT_AS_APP:聊天室是 app 時返回走 gui_app_goback */
#include "ui_helper.h"
#ifdef BSP_USING_MODEL_WATCH_SYS_INTERACT
    #include "watch_system_interact.h"
#endif
#ifdef BSP_USING_BLOC
    #include "bloc_control.h"
    #include "bloc_v2t.h"
    #include "bloc_setting.h"
    #include "bloc_peripheral.h"
    #include "bloc_skaiwalk.h"
    #include "bloc_motion_tracking.h"
    #include "bloc_flash.h"
    #include "bloc_system_perception.h"
#endif
#ifdef BSP_USING_PM
    #include "bf0_pm.h"
    #include "drv_gpio.h"
#endif                  /* BSP_USING_PM */
#include "gui_app_pm.h" /* always — gui_is_active / gui_pm_fsm referenced unconditionally */
#include "disp_refr_governor.h"
#include "gesture_debug_led.h"

#include "data_service_subscriber.h"

#define APP_WATCH_GUI_TASK_STACK_SIZE 16 * 1024

#define SLEEP_CTRL_PIN (BSP_KEY1_PIN)
#define LCD_DEVICE_NAME "lcd"
#define IDLE_TIME_LIMIT (10000)

typedef enum
{
    BTN_EVT_SHUTDOWN = 0x01,
    BTN_EVT_UI_CLOSE = 0x02,
    BTN_EVT_UI_OPEN = 0x04,
    BTN_EVT_ALL = BTN_EVT_SHUTDOWN | BTN_EVT_UI_CLOSE | BTN_EVT_UI_OPEN,
} btn_evt_type_t;

static struct rt_thread watch_thread;

ALIGN(RT_ALIGN_SIZE)
static uint8_t watch_thread_stack[APP_WATCH_GUI_TASK_STACK_SIZE];
static rt_device_t lcd_device;

static lv_timer_t *button_event_task;
static struct rt_event btn_event;
static lv_obj_t *mbox;

static lv_obj_t *sleep_wake_overlay = NULL;
static volatile bool sleep_fade_done = false;
static volatile bool sleep_fading_out = false;
/* Set by the touch thread (tpread), consumed by the GUI loop. tpread must
   not touch LVGL: it races lv_timer_handler and its 4 KB stack can't hold
   lv_obj_del's layout recursion (12-03 HardFault STKOF in tpread). */
static volatile bool sleep_fade_cancel_req = false;

/* Sleep-to-watch-face reset (founder 2026-08-06): a short sleep is a glance
 * interruption — the user wants their page back. A LONG sleep means they walked
 * away, so the pre-sleep page is stale and waking on it is disorienting; wake on
 * the watch face instead. This is the cutoff between the two, in ms. Set to 0 to
 * always restore the pre-sleep page (old behaviour). */
#define SLEEP_RESET_TO_HOME_MS 5000
/* Tick (ms) at which the current sleep started; only read on the GUI thread
 * right after gui_suspend() returns, written on the SUSPEND handler's thread. */
static volatile uint32_t sleep_enter_ms = 0;

/*Compatible with private lib*/
uint32_t g_mainmenu[2];

static int32_t button_handle;

extern void ui_datac_init(void);

#ifdef BSP_USING_PM
extern bool lv_refreshing_done(void);
/* lv_message_list_layout.c: the dial-header swap and its buzz are split so the
 * wake path can put a new notification on the header BEFORE the first frame. */
extern void dial_header_prepare_new_notification(void);
extern void dial_header_buzz_if_owed(void);
#endif /* BSP_USING_PM */

static void handle_back_in_mainmenu(bool is_button)
{
    if (is_at_instruction_list())
    {
        LOG_D("handle_back_in_mainmenu: is_at_instruction_list");
        clock_on_resume();
        animate_to_home_from_instruction_list();
        screen_rotate_back_to_original_direction();
    }
    else if (is_at_home())
    {
        if (is_button)
        {
            LOG_D("handle_back_in_mainmenu: is_at_home");
        }
    }
    else
    {
        LOG_D("is_at_other");
    }
}

extern void back_on_skai_widget(void);
extern bool get_is_open_instruction_list_ai(void);
static void handle_back_event(bool is_button)
{
    if (SkaiWatchSys.sys_power_status == SYS_POWER_STATUS_ON)
    {
        lv_disp_trig_activity(NULL);
    }
    /* The @-conversation chat room (lv_chat_page) is a lv_layer_top overlay ABOVE the instruction
       list — a back gesture/ESC must close IT first. Otherwise this falls through to the
       is_at_instruction_list arm below and closes the list UNDER the still-visible chat panel, so the
       chat looks "stuck" (founder 2026-06-25). The watch's native left-edge back (display_gesture_
       detect_objs → ESC) drives this, the same path every other surface uses. */
    {
        extern bool chat_page_is_open(void);
        extern void chat_page_close(void);
        extern bool commu_send_conv_close(void);
        if (chat_page_is_open())
        {
#if CHAT_AS_APP
            /* 聊天室是 app(左頁入口):先放掉聊天內容換堆,再交給框架返回 —— ONSTOP 會送 conv_close
               並關房;返回時 Main 已在錶盤(啟動前就把左頁收掉了),不必手動收清單/搬回錶盤。 */
            if (gui_app_is_actived(APP_ID_CHAT))
            {
                extern void chat_page_release_content(void);
                chat_page_release_content();
                gui_app_goback();
                LOG_I("ESC in chat app => release content + gui_app_goback");
                return;
            }
#endif
            commu_send_conv_close();
            /* 滑鼠情境(單設備搜尋抽屜點 session 進聊天室,2026-08-15):聊天室 overlay 疊在
               觸控板上,返回=只關聊天室、直接露出觸控板。下面錶盤那套 hide list + snap
               home 是給左頁/@ 流程的 —— 在滑鼠模式跑 snap_to_home 會把人帶離滑鼠面
               (founder:「從左邊緣往右拉沒有回滑鼠」),hosted 滑鼠的 tileview 又歸滑鼠
               圖層自己管,不該從這裡碰。 */
            {
                extern bool app_control_get_mouse_mode(void);
                extern void display_gesture_detect_objs(uint32_t idx, bool display);
                if (app_control_get_mouse_mode())
                {
                    chat_page_close();
                    /* 聊天室開場武裝了左緣偵測器;回到觸控板要關回去(hid_mouse_enter_mode
                       的狀態),否則左緣拖曳被它吃掉、又觸發一次 back。 */
                    display_gesture_detect_objs(0, false);
                    LOG_I("ESC in chat page (mouse ctx) => close chat only");
                    return;
                }
            }
            /* The @-list deliberately stays OPEN underneath the chat for the whole session: that keeps
               Main in the "instruction list" state, which is the ONLY state that keeps the left-edge
               back gesture armed (check_is_at_instruction_list in app_mainmenu.c gates the detector;
               dropping to bare-home DISABLES it, so hiding the list at open time killed the chat's own
               back). The list is fully covered by the opaque chat panel, so it's never visible. On back:
               instant-hide the list FIRST (behind the still-up panel, no slide/flash), THEN close the
               chat so it reveals the WATCH FACE directly, not the list (founder 2026-06-29). */
            /* 2026-10-03 真機當機(`sys memory is full!` → assert → 重開機)就在下面這段:
               收清單 + 搬回錶盤要配十幾 KB,而聊天室整頁(泡泡 + 鄰居頁 ≈ 29KB)還活著、系統堆
               只剩 ~15KB。所以先把聊天「內容」拆掉換堆 —— 不透明面板留著蓋住轉場,視覺不變。 */
            extern void chat_page_release_content(void);
            chat_page_release_content();
            extern void instruction_list_hide_now(void);
            instruction_list_hide_now();
            /* ADR-0020 R16:清單如今從左頁 (0,1) 開,tileview 還停在那個空左格 —
               不搬回 HOME 的話畫面像錶盤但 check_is_at_home 不成立,四向面板拉
               不出來、左緣只剩 app 返回鍵。趁 chat 面板還蓋著先 INSTANT 搬回
               (settle handler 跑左頁離場收尾),再關 chat 直接露出真錶盤。 */
            extern void snap_to_home_from_any_page(void);
            if (!is_at_home())
                snap_to_home_from_any_page();
            chat_page_close();
            LOG_I("ESC in chat page => hide list + snap home + close chat");
            return;
        }
    }
    /* R51:滑鼠頁的媒體控制頁(hid_mouse 的 sheet,從頂部 header 展開)也是一層
       overlay —— 它開著時的返回 = 收合它,不要往下掉到「離開 app / 回錶盤」。
       跟聊天室同一個位置處理,只是它在聊天室之下(聊天室能疊在它上面)。 */
    {
        extern bool hid_mouse_media_sheet_is_open(void);
        extern void hid_mouse_media_sheet_close(void);
        if (hid_mouse_media_sheet_is_open())
        {
            hid_mouse_media_sheet_close();
            LOG_I("ESC in media sheet => collapse back to mouse page");
            return;
        }
    }
    if (gui_app_is_actived(APP_ID_MESSAGE))
    {
        LOG_D("ESC => trigger_back_event in speech app");
        control_provider.trigger_back_event();
    }
    else if (!gui_app_is_actived(APP_ID_MAIN))
    {
        if (gui_app_is_actived(APP_ID_MOUSE))
        {
            gui_app_goback();
        }
        else if (gui_app_is_actived(APP_ID_EXERCISE))
        {
            LOG_D("ESC => trigger_back_event in exercise app");
            control_provider.trigger_back_event();
        }
        else
        {
            LOG_D("ESC in other app => gui_app_goback");
            gui_app_goback();
            if (is_at_home())
            {
                screen_rotate_back_to_original_direction();
            }
        }
    }
    else if (is_at_ai_interface())
    {
        extern void back_tap_cb(void);
        back_tap_cb();
        LOG_D("ESC in AI interface => quick_ai_hint_hidden");
    }
    else if (is_at_control_center())
    {
        animate_to_home_from_notification_center();
    }
    else if (is_at_instruction_list())
    {
        if (get_is_open_instruction_list_ai())
        {
            back_on_skai_widget();
            LOG_D("ESC in instruction list with AI open");
        }
        else
        {
            /* R3 stage3+: the list is the lv_layer_top floating browse, not the LEFT
               tile — close it by sliding the overlay out (close_ai_widget) instead
               of the old tile nav (animate_to_home_from_instruction_list, a no-op now
               the LEFT tile is empty). The next check_is_at_instruction_list poll
               sees the list hidden and tears the list-mode handlers down. */
            clock_on_resume();
            extern void close_ai_widget(void);
            close_ai_widget();
            /* ADR-0020 R16:瀏覽態清單若是從左頁開的,關掉後別停在空左格
               (同 chat 返回的處理,錶盤四向手勢才會活回來)。 */
            extern void snap_to_home_from_any_page(void);
            if (!is_at_home())
                snap_to_home_from_any_page();
            screen_rotate_back_to_original_direction();
            LOG_D("ESC in instruction list (close floating browse)");
        }
    }
    else if (is_at_mouse_mode() || is_at_message())
    {
        clock_on_resume();
        animate_to_home_from_notification_center();
        screen_rotate_back_to_original_direction();
    }
    else if (gui_app_is_actived(APP_ID_MAIN))
    {
        LOG_D("ESC in main menu => handle_back_in_mainmenu");
        handle_back_in_mainmenu(is_button);
    }
}

void ui_layer_system_builder(void)
{
    lv_obj_clear_flag(lv_layer_sys(), LV_OBJ_FLAG_CLICKABLE);
#ifdef SHOW_TAP_GESTURE_INDICATOR
    tap_indicator_builder(lv_layer_sys(), gui_app_get_gesture_indicator());
    ungrab_indicator_builder(lv_layer_sys(), gui_app_get_gesture_indicator());
#endif
    /* 兩顆手勢診斷燈(擷取 | 判決)。掛在 sys layer 上,所以每一頁都看得到。
       這裡是 GUI 執行緒,是唯一可以建 LVGL 物件的地方。 */
    gesture_led_init();
    // create_message_toast(lv_layer_sys());
}

/**
 * return to MAIN_APP or CLOCK_APP
 * \n
 *
 * @param event
 * @return
 * @param key
 * \n
 * @see
 */
static int32_t default_keypad_handler(lv_key_t key, lv_indev_state_t event)
{
    static lv_indev_state_t last_event = LV_INDEV_STATE_REL;

    if (last_event != event) // Not execute repeatly.
    {
        last_event = event;
        LOG_I("[%s]key:%d, event:%d", __func__, key, event);
        if ((LV_INDEV_STATE_PR == event) && (LV_KEY_HOME == key))
        {
            handle_back_event(true);
        }
        else if ((LV_INDEV_STATE_PR == event) && (LV_KEY_ESC == key))
        {
            handle_back_event(true);
        }
        else if ((LV_INDEV_STATE_PR == event) && (LV_KEY_NEXT == key))
        {
            handle_back_event(true);
        }
        else if ((LV_INDEV_STATE_PR == event) && (LV_KEY_ENTER == key))
        {
            LOG_I("ENTER key event was %d", event);
            extern bool chat_page_is_open(void);
            if (chat_page_is_open())
            {
                /* Chat panel sits on top of the @-list (kept open underneath for the
                   back-gesture — see is_at_instruction_list() note below), so that check
                   would also match here. Chat must win: route the tap to its own mic
                   toggle (stop + send while recording) instead of the list's on_tap(). */
                extern void chat_page_start_voice_input(void);
                chat_page_start_voice_input();
            }
            else if (is_at_ai_interface())
            {
                extern void ai_tap_cb(void);
                ai_tap_cb();
            }
            else if (is_at_message() && !gui_app_is_actived(APP_ID_SPEECH))
            {
                if (myLancher[app_index_message].on_tap)
                    myLancher[app_index_message].on_tap();
            }
            else if (is_at_instruction_list())
            {
                if (myLancher[app_index_instruction_list].on_tap)
                    myLancher[app_index_instruction_list].on_tap();
            }
            else if ((app_control_get_mouse_mode() || is_at_mouse_mode()))
            {
                if (peripheral_provider.get_tap_status())
                {
                    control_provider.ble_hid_mouse_left_press();
                }
                else
                {
                    control_provider.ble_hid_mouse_left_release();
                }
            }
            else if (lvgl_msg_handler.handle_tap_indicator)
            {
                if (peripheral_provider.get_tap_status())
                {
                    lvgl_msg_handler.handle_tap_indicator(1);
                }
                else
                {
                    lvgl_msg_handler.handle_tap_indicator(0);
                }
            }
        }
    }

    return LV_BLOCK_EVENT;
}

#ifdef USING_BUTTON_LIB

    #include "button.h"

    #ifdef BSP_KEY1_ACTIVE_HIGH
        #define BUTTON_ACTIVE_POL BUTTON_ACTIVE_HIGH
    #else
        #define BUTTON_ACTIVE_POL BUTTON_ACTIVE_LOW
    #endif

typedef enum
{
    KEYPAD_KEY_HOME = 2,
} keypad_key_code_t;

typedef enum
{
    KEYPAD_KEY_STATE_REL,
    KEYPAD_KEY_STATE_PRESSED,
} keypad_key_state_t;

typedef struct
{
    keypad_key_code_t last_key;
    keypad_key_state_t last_key_state;
} keypad_status_t;

static int32_t key1_button_handle = -1;
static keypad_status_t keypad_status;

void button_key_read(uint32_t *last_key, lv_indev_state_t *state)
{
    if (last_key && state)
    {
        *last_key = keypad_status.last_key;
        if (KEYPAD_KEY_STATE_REL == keypad_status.last_key_state)
        {
            *state = LV_INDEV_STATE_REL;
        }
        else
        {
            *state = LV_INDEV_STATE_PR;
            keypad_status.last_key_state = KEYPAD_KEY_STATE_REL;
        }
    }
}

static void button_event_handler(int32_t pin, button_action_t action)
{
    rt_kprintf("pin: %d, action: %d\n", pin, action);
}

/* button event handler in UI inactive state */
static void handle_button_action(int32_t pin, button_action_t action)
{
    #ifdef BSP_USING_PM
    gui_pm_action_t pm_action;

    LOG_I("button:%d,%d", pin, action);

    if ((SLEEP_CTRL_PIN == pin) &&
        (!gui_is_active() || (action == BUTTON_LONG_PRESSED)))
    {
        pm_action = GUI_PM_ACTION_INVALID;
        switch (action)
        {
        case BUTTON_PRESSED:
        {
            pm_action = GUI_PM_ACTION_BUTTON_PRESSED;
            break;
        }
        case BUTTON_RELEASED:
        {
            pm_action = GUI_PM_ACTION_BUTTON_RELEASED;
            break;
        }
        case BUTTON_CLICKED:
        {
            pm_action = GUI_PM_ACTION_BUTTON_CLICKED;
            break;
        }
        case BUTTON_LONG_PRESSED:
        {
            pm_action = GUI_PM_ACTION_BUTTON_LONG_PRESSED;
            break;
        }
        default:
        {
            pm_action = GUI_PM_ACTION_INVALID;
        }
        }
        if (GUI_PM_ACTION_INVALID != pm_action)
        {
            gui_pm_fsm(pm_action);
        }
    }
    else
    #endif /* BSP_USING_PM */
    {
        lv_disp_trig_activity(NULL);
        switch (action)
        {
        case BUTTON_CLICKED:
        {
            keypad_status.last_key = KEYPAD_KEY_HOME;
            keypad_status.last_key_state = KEYPAD_KEY_STATE_PRESSED;
            break;
        }
        default:
            break;
        }
    }
}

void lvgl_set_global_keypad_enter_cmd(void)
{
    keypad_status.last_key = 1;
    keypad_status.last_key_state = KEYPAD_KEY_STATE_PRESSED;
}

void lvgl_set_global_keypad_esc_cmd(void)
{
    keypad_status.last_key = 3;
    keypad_status.last_key_state = KEYPAD_KEY_STATE_PRESSED;
}

static int button_service_callback(data_callback_arg_t *arg)
{
    LOG_I("button_service_callback: msg_id 0x%x", arg->msg_id);
    if (MSG_SERVICE_DATA_NTF_IND == arg->msg_id)
    {
        button_action_t action;
        RT_ASSERT(arg->data_len == sizeof(action));
        action = *(button_action_t *)arg->data;

        handle_button_action((int32_t)arg->user_data, action);
    }
    else if (MSG_SERVICE_SUBSCRIBE_RSP == arg->msg_id)
    {
        data_subscribe_rsp_t *rsp = (data_subscribe_rsp_t *)arg->data;
    }

    return 0;
}

static void init_pin(void)
{
#if (SLEEP_CTRL_PIN < GPIO1_PIN_NUM)
    button_cfg_t cfg = {0};
#if defined(BSP_USING_PM) && !defined(SF32LB52X)
    int8_t wakeup_pin;
    uint16_t gpio_pin;
    GPIO_TypeDef *gpio;
        #endif /* BSP_USING_PM && !SF32LB52X */

    cfg.pin = SLEEP_CTRL_PIN;
    cfg.active_state = BUTTON_ACTIVE_POL;
    cfg.mode = PIN_MODE_INPUT;
    cfg.button_handler = button_event_handler;
    int32_t id = button_init(&cfg);
    RT_ASSERT(id >= 0);
    RT_ASSERT(SF_EOK == button_enable(id));
    key1_button_handle = id;

        #if defined(BSP_USING_PM) && !defined(SF32LB52X)
    gpio = GET_GPIO_INSTANCE(SLEEP_CTRL_PIN);
    gpio_pin = GET_GPIOx_PIN(SLEEP_CTRL_PIN);

    wakeup_pin = HAL_HPAON_QueryWakeupPin(gpio, gpio_pin);
    RT_ASSERT(wakeup_pin >= 0);

    pm_enable_pin_wakeup(wakeup_pin, AON_PIN_MODE_DOUBLE_EDGE);
        #endif /* BSP_USING_PM && !SF32LB52X */

    #endif /* SLEEP_CTRL_PIN < GPIO1_PIN_NUM */

    button_handle = datac_open();
    RT_ASSERT(DATA_CLIENT_INVALID_HANDLE != button_handle);
    /* subscribe btn0 service to get button event */
    datac_subscribe(button_handle, "btn0", button_service_callback,
                    SLEEP_CTRL_PIN);
}

#else
    #define init_pin()
#endif /* USING_BUTTON_LIB */

#ifdef BSP_USING_PM
static void opa_anim(void *bg, int32_t v)
{
    lv_obj_set_style_bg_opa(bg, (lv_opa_t)v, LV_PART_MAIN | LV_STATE_DEFAULT);
}

static void mbox_event_cb(lv_event_t *event)
{
    lv_obj_t *mbox = lv_event_get_user_data(event);
    uint16_t btn_idx = lv_msgbox_get_active_btn(mbox);

    LOG_I("mbox_event VALUE_CHANGED: %d", btn_idx);
    if (0 == btn_idx)
    {
        rt_device_control(lcd_device, RTGRAPHIC_CTRL_POWEROFF, NULL);
        pm_shutdown();
    }
    else
    {
        /* Delete the parent modal background */
        lv_obj_del_async(lv_obj_get_parent(mbox));
        // Restore HOME key
        keypad_default_handler_register(default_keypad_handler);
    }
}

static void show_shutdown_msgbox(void)
{
    /* Create a base object for the modal background */
    lv_obj_t *obj = lv_obj_create(lv_scr_act());
    lv_obj_set_style_bg_color(obj, LV_COLOR_BLACK,
                              LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_set_pos(obj, 0, 0);
    lv_obj_set_size(obj, LV_HOR_RES, LV_VER_RES);

    static const char *btns2[] = {"Ok", "Cancel", ""};

    /* Create the message box as a child of the modal background */
    lv_obj_t *mbox = lv_msgbox_create(
        obj, "Shutdown", "Are you sure to shutdown?", btns2, false);
    lv_obj_align(mbox, LV_ALIGN_CENTER, 0, 0);
    lv_obj_add_event_cb(mbox, mbox_event_cb, LV_EVENT_VALUE_CHANGED, mbox);

    /* Fade the message box in with an animation */
    lv_anim_t a;
    lv_anim_init(&a);
    lv_anim_set_var(&a, obj);
    lv_anim_set_time(&a, 500);
    lv_anim_set_values(&a, LV_OPA_TRANSP, LV_OPA_50);
    lv_anim_set_exec_cb(&a, (lv_anim_exec_xcb_t)opa_anim);
    lv_anim_start(&a);

    // Disable HOME key
    keypad_default_handler_register(NULL);
    // lv_label_set_text(info, in_msg_info);
    // lv_obj_align(info, NULL, LV_ALIGN_IN_BOTTOM_LEFT, 5, -5);
}

static void button_event_task_entry(struct _lv_timer_t *task)
{
    rt_uint32_t evt;
    rt_err_t err;
    rt_uint32_t limit_time = IDLE_TIME_LIMIT;
    if (SkaiWatchSys.oled_display_time > 60)
    {
        // never sleep
        limit_time = 0xFFFFFFFF;
    }
    else
    {
        limit_time = SkaiWatchSys.oled_display_time * 1000;
    }

    if (lv_disp_get_inactive_time(NULL) > limit_time)
    {
        watch_system_sleep();
    }

    err = rt_event_recv(&btn_event, BTN_EVT_ALL,
                        RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR, RT_WAITING_NO,
                        &evt);

    if (RT_EOK != err)
    {
        return;
    }

    if (evt & BTN_EVT_SHUTDOWN)
    {
        lv_disp_trig_activity(NULL);
        show_shutdown_msgbox();
    }
}

static void sleep_fade_out_ready_cb(lv_anim_t *a)
{
    sleep_fading_out = false;
    if (!gui_is_force_close())
    {
        /* Sleep was cancelled (RESUME during fade-out), clean up overlay */
        if (sleep_wake_overlay)
        {
            lv_obj_del(sleep_wake_overlay);
            sleep_wake_overlay = NULL;
        }
        return;
    }
    sleep_fade_done = true;
    lv_timer_enable(false);
}

/* Bench test hook: stretch the 150 ms sleep fade so a hand can tap inside it. */
static uint32_t sleep_fade_ms = 150;
#if defined(RT_USING_FINSH)
static void fade_ms(int argc, char **argv)
{
    if (argc > 1) sleep_fade_ms = (uint32_t)atoi(argv[1]);
    rt_kprintf("fade_ms=%u\n", (unsigned)sleep_fade_ms);
}
MSH_CMD_EXPORT(fade_ms, fade_ms [ms] - sleep fade-out length (bench test));
#endif

static void cancel_sleep_fade_out_if_active(void)
{
    if (!sleep_fading_out || !sleep_wake_overlay)
    {
        return;
    }
    LOG_W("[wake] touch during sleep fade -> cancelled");
    sleep_fading_out = false;
    lv_anim_del(sleep_wake_overlay, NULL);
    lv_obj_del(sleep_wake_overlay);
    sleep_wake_overlay = NULL;
    gui_pm_fsm(GUI_PM_ACTION_BUTTON_CLICKED);
    lv_disp_trig_activity(NULL);
}

static void create_sleep_wake_overlay(void)
{
    if (!sleep_wake_overlay)
    {
        sleep_wake_overlay = lv_obj_create(lv_layer_top());
        lv_obj_remove_style_all(sleep_wake_overlay);
        lv_obj_set_size(sleep_wake_overlay, LV_HOR_RES, LV_VER_RES);
        lv_obj_set_style_bg_color(sleep_wake_overlay, lv_color_black(),
                                  LV_PART_MAIN);
        lv_obj_clear_flag(sleep_wake_overlay,
                          LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    }
}

static void start_sleep_fade_out(void)
{
    sleep_fade_done = false;
    sleep_fading_out = true;
    create_sleep_wake_overlay();
    /* Fade disabled: cover the screen black immediately instead of ramping
     * opacity. Under the 1 Hz refresh governor a 150 ms opacity ramp only
     * gets flushed once or twice, so it read as a stutter, not a fade. The
     * timed overlay below is now a no-op anim (fully opaque start->end), kept
     * solely so the existing ready_cb -> sleep_fade_done -> gui_suspend() gate
     * timing is unchanged. */
    lv_obj_set_style_bg_opa(sleep_wake_overlay, LV_OPA_COVER, LV_PART_MAIN);
    lv_anim_t a;
    lv_anim_init(&a);
    lv_anim_set_var(&a, sleep_wake_overlay);
    lv_anim_set_values(&a, LV_OPA_COVER, LV_OPA_COVER);
    lv_anim_set_time(&a, sleep_fade_ms);
    lv_anim_set_exec_cb(&a, (lv_anim_exec_xcb_t)opa_anim);
    lv_anim_set_ready_cb(&a, sleep_fade_out_ready_cb);
    lv_anim_start(&a);
}

#if SLEEP_RESET_TO_HOME_MS
/* Put the UI back on the watch face after a long sleep. MUST run on the GUI
 * thread, and is only called from the wake path in app_watch_entry while
 * sleep_wake_overlay is still opaque — every teardown below is therefore
 * invisible, which is why they all have to be the INSTANT variants (no slide-out
 * would ever get to render). */
static void reset_ui_to_watchface(void)
{
    extern bool chat_page_is_open(void);
    extern void chat_page_close(void);
    extern bool commu_send_conv_close(void);
    extern void instruction_list_hide_now(void);
    extern void check_main_page(void);

    LOG_I("slept %ums (>= %dms): resetting UI to watch face",
          (unsigned)(rt_tick_get_millisecond() - sleep_enter_ms),
          SLEEP_RESET_TO_HOME_MS);

    /* 1. lv_layer_top overlays, topmost first. The @-chat room sits ABOVE the
     *    floating list, and its close tells the phone the conversation ended —
     *    same order and same protocol call as the back gesture. */
    if (chat_page_is_open())
    {
        commu_send_conv_close();
        chat_page_close();
    }
    instruction_list_hide_now();

    /* 2. Unwind anything stacked on top of Main. gui_app_goback() only QUEUES a
     *    message to the gui_app task, which is drained by lv_timer_handler on
     *    this very thread, so pump between hops. Bounded twice over (hops and
     *    per-hop wait) — this is on the wake path, a stuck app must never hold
     *    the screen black. */
    for (int hop = 0; hop < 4 && !gui_app_is_actived(APP_ID_MAIN); hop++)
    {
        gui_app_goback();
        for (int i = 0; i < 12 && !gui_app_is_actived(APP_ID_MAIN); i++)
        {
            lv_timer_handler();
            rt_thread_mdelay(5);
        }
    }
    if (!gui_app_is_actived(APP_ID_MAIN))
    {
        /* Gave up: leave the page as-is rather than snap a tileview that isn't
         * the visible surface. Better a stale page than a broken one. */
        LOG_W("post-sleep reset: Main did not come back, keeping current page");
        return;
    }

    /* 3. Main is on top — snap its tileview home and re-sync the page-state
     *    flags the gesture/back handlers read. */
    snap_to_home_from_any_page();
    screen_rotate_back_to_original_direction();
    check_main_page();
}
#endif /* SLEEP_RESET_TO_HOME_MS */

/* LVGL side of screen on/off. gui_pm_fsm() runs pm_event_handler on whoever
   called it -- BLE RX (notification wake), alarm, button, gesture, touch --
   and those used to run these LVGL calls directly, racing lv_timer_handler
   on the GUI thread (torn governor state, stuck screens, WDT resets). Now
   only the GUI thread runs them: inline when the handler is already on it,
   otherwise the GUI loop catches up with gui_is_active() (<= one 16 ms
   timer tick) -- or, after a real sleep, right where gui_suspend() returns.
   The FSM state, not the event, is the truth, so a suspend+resume that both
   land before the GUI thread looks simply cancel out. */
static bool ui_screen_on = true; /* GUI thread only */

static void ui_apply_screen(bool on, bool paint_now)
{
    extern void dial_header_on_suspend(void);
    extern void dial_header_on_resume(void);

    if (on == ui_screen_on)
    {
        return;
    }
    ui_screen_on = on;
    if (on)
    {
        lv_timer_enable(true);
        dial_header_on_resume();
        disp_gov_notify_screen_on(paint_now);
    }
    else
    {
        dial_header_on_suspend();
        start_sleep_fade_out();
        disp_gov_notify_screen_off();
    }
}

static void pm_event_handler(gui_pm_event_type_t event)
{
    switch (event)
    {
    case GUI_PM_EVT_SUSPEND:
    {
        extern void lv_touch_arm_wake_suppression(void);
        /* [GOV-DIAG] gui_pm_fsm runs this handler synchronously on ITS caller's
           thread (button / gesture / BLE RX), not necessarily the LVGL thread —
           tag which one actually executes the LVGL calls below. */
        LOG_I("[GOV-DIAG] SUSPEND handler thr=%s", rt_thread_self()->name);
        /* Stamp the sleep start for the post-wake staleness check (see
         * SLEEP_RESET_TO_HOME_MS). Taken HERE, not in the wake path, because
         * this is the last point that still runs on every sleep entry —
         * button-click and inactivity alike. */
        sleep_enter_ms = rt_tick_get_millisecond();
        /* BLE: screen off → drop the link to SLOW idle for standby power.
           Covers every sleep path (button-click or inactivity), since the FSM
           fires SUSPEND here regardless of which action triggered it. */
        watch_system_ble_on_screen(false);
        /* Arm wake-up touch suppression. Stays set through the fade-out
         * animation (LVGL still running, would otherwise let touches
         * trigger widgets) and the entire sleep period. RESUME's
         * set_window() takes over once the device wakes. */
        lv_touch_arm_wake_suppression();
        /* Fade-out, dial header timer, governor: LVGL, GUI thread only. */
        if (is_on_lvgl_thread())
        {
            ui_apply_screen(false, false);
        }
        break;
    }
    case GUI_PM_EVT_RESUME:
    {
        extern void lv_touch_set_wake_suppress_window(uint32_t window_ms);
        /* [GOV-DIAG] same as SUSPEND: notification wake enters via the BLE RX
           thread (watch_system_wakeup -> gui_pm_fsm), racing the GUI thread
           just released from gui_suspend(). */
        LOG_I("[GOV-DIAG] RESUME handler thr=%s", rt_thread_self()->name);
        /* BLE: screen on → raise the link to MEDIUM (responsive idle) so
           notifications / SKAI_LINK don't crawl at SLOW's ~1.2 s latency while
           the user is looking at the watch. Every wake path funnels through
           this RESUME, so hooking here (not each wake caller) covers them all. */
        watch_system_ble_on_screen(true);
        /* Hand off from the SUSPEND-time `armed` flag to a time window
         * that covers the post-wake event burst from the touch chip.
         * The chip is repowered after this handler runs (open_display in
         * the GUI thread, ~5-15 ms later) and then replays its last touch
         * state — that's the event we must drop. 250 ms is long enough
         * for the replay to drain, short enough that the user's next
         * intentional tap goes through. */
        lv_touch_set_wake_suppress_window(250);
        /* lv timers back on, dial header timer, governor (resets latch + arms
         * the wake debounce so a wake glance stays at 1 Hz): GUI thread only. */
        if (is_on_lvgl_thread())
        {
            ui_apply_screen(true, true);
        }
        break;
    }
    case GUI_PM_EVT_SHUTDOWN:
    {
        // TODO: start power down procedure
        RT_ASSERT(RT_EOK == rt_event_send(&btn_event, BTN_EVT_SHUTDOWN));
        break;
    }
    default:
    {
        RT_ASSERT(0);
    }
    }
}
#else
    #define rt_pm_request(mode)
    #define rt_pm_release(mode)
#endif /* BSP_USING_PM */

/* Touch event callback - directly called from driver */
static void on_touch_event(uint8_t event, uint16_t x, uint16_t y)
{
    /* Update global touch state */
    touch_state_update(event, x, y);
}

/* Touch gesture callback - called after gesture detection */
static void on_touch_gesture(touch_gesture_t gesture, uint16_t x, uint16_t y)
{
    switch (gesture)
    {
    case TOUCH_GESTURE_PRESSED:
        LOG_D("Touch pressed at (%d, %d)", x, y);
#ifdef BSP_USING_PM
        if (sleep_fading_out)
        {
            sleep_fade_cancel_req = true;
        }
#endif
        break;
    case TOUCH_GESTURE_QUICK_CLICK:
        LOG_D("Quick click at (%d, %d)", x, y);
#ifdef BSP_USING_MODEL_WATCH_SYS_INTERACT
        // Handle quick click wakeup if needed. During the sleep fade-out the
        // PRESSED above already queued the cancel for the GUI loop; waking
        // here too would race it (and run the RESUME handler on tpread).
        if (!gui_is_active() && !sleep_fading_out && !sleep_fade_cancel_req)
        {
            gui_pm_fsm(GUI_PM_ACTION_BUTTON_CLICKED);
            peripheral_provider.hcpu_resume();
        }
        else
        {
            LOG_D("System is already ON, no action taken");
        }
#endif
        break;
    case TOUCH_GESTURE_LONG_PRESS:
        LOG_D("Long press at (%d, %d)", x, y);
        break;
    default:
        break;
    }
}

/* Boot profiling: per-step elapsed time on the boot-to-first-frame path.
   Set BOOT_PROFILE 0 to remove. Output: [boot] <step> +<delta>ms (total). */
#ifndef BOOT_PROFILE
    #define BOOT_PROFILE 1
#endif
#if BOOT_PROFILE
    #define BOOT_TS(lbl) do { \
        rt_uint32_t _n = rt_tick_get_millisecond(); \
        rt_kprintf("[boot] %-26s +%lums (total %lums)\n", (lbl), \
                   (unsigned long)(_n - _boot_tp), (unsigned long)(_n - _boot_t0)); \
        _boot_tp = _n; \
    } while (0)
#else
    #define BOOT_TS(lbl) do {} while (0)
#endif

/* Fast first frame: paint the watch face (background + image digits) BEFORE
   loading FreeType, so the screen lights up immediately and text labels
   (AM/PM, status bar) fill in ~one redraw later once the font faces load.
   Safe: lv_ext_font_get() falls back to LV_FONT_THEME_DEFAULT when a size's
   FreeType font isn't ready (it never returns NULL), so no font assert.
   Set BOOT_FAST_FIRST_FRAME 0 to revert to the original ordering. */
#ifndef BOOT_FAST_FIRST_FRAME
    #define BOOT_FAST_FIRST_FRAME 1
#endif

#if LV_USING_FREETYPE_ENGINE
static void boot_open_freetype(void)
{
    extern bool g_lvsf_freetype_skipped;
    if (!g_lvsf_freetype_skipped)
        lv_freetype_open_font(true); /* open freetype font faces (NAND read) */
}
#endif

void app_watch_entry(void *parameter)
{
    uint8_t first_loop = 1;
#if BOOT_PROFILE
    rt_uint32_t _boot_t0 = rt_tick_get_millisecond();
    rt_uint32_t _boot_tp = _boot_t0;
#endif
#ifdef _MSC_VER
    {
        extern int wait_platform_init_done(void);
        wait_platform_init_done();
    }
#else
    {
        // set_date(2022, 7, 1);
        // set_time(9, 0, 0);
    }
#endif /* _MSC_VER */

    init_pin();
    lcd_device = rt_device_find(LCD_DEVICE_NAME);

#ifdef BSP_USING_PM
    rt_event_init(&btn_event, "btn", RT_IPC_FLAG_FIFO);
    #if defined(TOUCH_IRQ_PIN)
    int8_t wakeup_pin;
    uint16_t gpio_pin;
    GPIO_TypeDef *gpio;
    gpio = GET_GPIO_INSTANCE(TOUCH_IRQ_PIN);
    gpio_pin = GET_GPIOx_PIN(TOUCH_IRQ_PIN);

    wakeup_pin = HAL_HPAON_QueryWakeupPin(gpio, gpio_pin);
    RT_ASSERT(wakeup_pin >= 0);

    pm_enable_pin_wakeup(wakeup_pin, AON_PIN_MODE_POS_EDGE);

    /* Initialize touch state manager */
    touch_state_manager_init();

    /* Register callbacks with touch driver */
    rt_touch_set_event_callback(on_touch_event);
    touch_gesture_register_callback(on_touch_gesture);
    #endif
    gui_ctx_init();
    gui_pm_init(lcd_device, pm_event_handler);
#endif /* BSP_USING_PM */

    BOOT_TS("init_pin + pm/touch");

    /* init littlevGL */
    {
        rt_err_t r = littlevgl2rtt_init(LCD_DEVICE_NAME);
        RT_ASSERT(RT_EOK == r);
    }
    BOOT_TS("littlevgl2rtt_init");

    lv_ex_data_pool_init();
    resource_init();
    BOOT_TS("resource_init");
    watch_config_struct_flash_read();
    BOOT_TS("watch_config_flash_read");
#if LV_USING_FREETYPE_ENGINE && !BOOT_FAST_FIRST_FRAME
    /* gui_freetype_init() (INIT_ENV) already opened freetype with init=false
       and flipped g_lvsf_freetype_skipped if the ttf wasn't on the FS. The
       (init=true) call here re-runs lvsf_font_inital, which would assert if
       we already skipped at boot. Honour the same flag so this fallback
       path stays alive when fonts are missing.
       With BOOT_FAST_FIRST_FRAME set, this is deferred until after the watch
       face paints (see below gui_app_run) so the screen lights up sooner. */
    boot_open_freetype();
#endif
    BOOT_TS("freetype_open_font");
    gui_app_init(1);
    BOOT_TS("gui_app_init");
    ui_datac_init();
    app_message_data_init();
    app_speech_data_init();
    BOOT_TS("ui_datac + msg/speech data");
    // #ifdef BSP_USING_PC_SIMULATOR
    //     extern void get_notification_list_from_template(void);
    //     get_notification_list_from_template();
    //     extern void get_messages_list_from_template(void);
    //     get_messages_list_from_template();
    // #endif
    bloc_setting_load_watch_system();
    bloc_system_schedule_init();
    BOOT_TS("bloc_setting + schedule");

#ifdef BSP_USING_PM
    button_event_task = lv_timer_create(button_event_task_entry, 30, 0);
#endif /* BSP_USING_PM */
    keypad_default_handler_register(default_keypad_handler);

    gui_app_run("Main");
    BOOT_TS("gui_app_run(Main) = FIRST FRAME");
#if BOOT_FAST_FIRST_FRAME && LV_USING_FREETYPE_ENGINE
    /* Flush the watch face NOW — background + image digits need no FreeType, so
       the screen lights up here. Then load the font faces and invalidate so the
       text labels (AM/PM, status bar) repaint with real glyphs next frame.
       Until then lv_ext_font_get() returns LV_FONT_THEME_DEFAULT (no crash). */
    lv_refr_now(lv_disp_get_default());
    boot_open_freetype();
    lv_obj_invalidate(lv_scr_act());
    BOOT_TS("deferred freetype + reflow");
#endif
    lv_disp_trig_activity(NULL);

    /* Bind the refresh governor now that the default display + Main are up.
     * Default OFF — does not alter the stock 60 Hz behavior until enabled
     * (via the `disp_gov on` MSH command or disp_gov_set_enabled()). */
    disp_gov_init();

    SkaiWatchSys.motion_control_lock = true;
    setting_provider.set_power_save_mode(1);

    SubscribeDualCoreSyncService();
    // rt_thread_mdelay(3000);
    peripheral_provider.hcpu_resume();

    rt_thread_mdelay(100);

    ui_layer_system_builder();
    watch_sys_sync.request_charge_status();
#if defined(GUI_APP_FRAMEWORK) && (!defined(APP_TRANS_ANIMATION_NONE))
    lvsf_gesture_init(lv_layer_top());
#endif /* defined(GUI_APP_FRAMEWORK)&&(!defined (APP_TRANS_ANIMATION_NONE)) */

    LOG_I("watch_entry: about to enter main loop");
    int loop_iter = 0;
    while (1)
    {
        int ms;
        if (loop_iter < 5)
            LOG_I("watch_entry loop iter %d before lv_timer_handler",
                  loop_iter);

        rt_pm_request(PM_SLEEP_MODE_IDLE);
        ms = lv_timer_handler();
        rt_pm_release(PM_SLEEP_MODE_IDLE);

        if (loop_iter < 5)
            LOG_I("watch_entry loop iter %d after lv_timer_handler ms=%d",
                  loop_iter, ms);
        loop_iter++;

#ifdef BSP_USING_PM
        if (gui_is_active() != ui_screen_on)
        {
            ui_apply_screen(gui_is_active(), false);
        }
        if (sleep_fade_cancel_req)
        {
            sleep_fade_cancel_req = false;
            cancel_sleep_fade_out_if_active();
        }
        if (gui_is_force_close())
        {
            if (sleep_fade_done && lv_refreshing_done())
            {
                sleep_fade_done = false;
                LOG_I("no input:%d", lv_disp_get_inactive_time(NULL));
                gui_suspend();
                /* Woken: the RESUME handler may still be running on the waking
                   thread, so don't wait for it -- bring the LVGL side up here,
                   before the first frame. No paint: the overlay is still up. */
                ui_apply_screen(true, false);
                /* [wake] marks are W-level so a release build keeps them in the
                   log ring: together they time every stage of a wake, which is
                   the only way to see where a "buzzed, screen lit 3 s later"
                   wake spent its time on a sealed unit. */
                LOG_W("[wake] ui resume");
#if SLEEP_RESET_TO_HOME_MS
                /* Woke from a LONG sleep: the pre-sleep page is stale, come back
                 * on the watch face. Runs here — after gui_suspend() returns but
                 * before the black overlay is dropped below — so the whole
                 * unwind happens off-screen. */
                if ((rt_tick_get_millisecond() - sleep_enter_ms) >=
                        SLEEP_RESET_TO_HOME_MS)
                {
                    reset_ui_to_watchface();
                    LOG_W("[wake] ui reset to watchface done");
                }
#endif /* SLEEP_RESET_TO_HOME_MS */
                /* force screen to redraw */
                lv_obj_invalidate(lv_scr_act());
                /* reset activity timer */
                lv_disp_trig_activity(NULL);

                /* A notification woke us: put it on the dial header NOW, while the
                 * overlay still hides the panel, so the first frame the user sees
                 * already carries it. The buzz is held back until that frame is
                 * painted (below) -- the user is told only once all of it is in
                 * place. A few ms, and a no-op when nothing new arrived (button
                 * wake). The slow list rebuild stays queued behind the frame. */
                dial_header_prepare_new_notification();

                /* Drop the black overlay FIRST, then paint one frame directly.
                 * This used to be lv_timer_handler() with the overlay still up
                 * and the overlay deleted afterwards. lv_timer_handler() also
                 * runs the LVGL message pump, so a wake caused by a notification
                 * rebuilt the whole notification list (measured 1.5 s on a full
                 * list) UNDER the overlay: the panel was lit at ~240 ms but
                 * showed black, the header buzz fired at ~310 ms, and the dial
                 * only appeared at ~1.9 s — "it buzzed, the screen came on a
                 * second or two later". lv_refr_now() paints without running
                 * timers or messages; the queued work is left to the normal
                 * loop below, with the dial already on screen. */
                if (sleep_wake_overlay)
                {
                    lv_obj_del(sleep_wake_overlay);
                    sleep_wake_overlay = NULL;
                }
                lv_refr_now(NULL);
                LOG_W("[wake] first frame painted, overlay off");
                /* Panel now shows the new header: this is the moment to tell the
                 * user. (No-op unless prepare above popped a header.) */
                dial_header_buzz_if_owed();
            }
            else if (ms > 0)
            {
                rt_thread_mdelay(ms); /* Just to let the system breathe */
            }
        }
        else
#endif /* BSP_USING_PM */
        {
#ifdef BSP_USING_PM
            /* Cancelled sleep: overlay stuck at full opacity, clean it up */
            if (sleep_wake_overlay && sleep_fade_done)
            {
                sleep_fade_done = false;
                lv_obj_del(sleep_wake_overlay);
                sleep_wake_overlay = NULL;
            }
#endif /* BSP_USING_PM */
            // EventStartB(0);
            /* Always yield at least 1ms — even when lv_timer_handler says 0ms.
             * On the PC simulator this thread runs at PRIORITY_MIDDLE and would
             * otherwise busy-loop and starve lower-priority threads (notably
             * the finsh shell at priority 20) so tshell never gets to read
             * input. */
            rt_thread_mdelay(ms > 0 ? ms : 1);
            // EventStopB(0);
        }

        if (first_loop)
        {
#ifndef WIN32
            // Turn on lcd backlight after power on
            // uint8_t brightness = 100;
            // rt_device_control(lcd_device, RTGRAPHIC_CTRL_SET_BRIGHTNESS,
            //                   &brightness);
#endif /* WIN32 */
            first_loop = 0;
        }
    }
}

int app_watch_init(void)
{
    rt_err_t ret = RT_EOK;
    rt_thread_t thread = RT_NULL;

    ret = rt_thread_init(&watch_thread, "app_watch", app_watch_entry, RT_NULL,
                         watch_thread_stack, APP_WATCH_GUI_TASK_STACK_SIZE,
                         RT_THREAD_PRIORITY_MIDDLE, RT_THREAD_TICK_DEFAULT);

    if (RT_EOK != ret)
    {
        return RT_ERROR;
    }
    rt_thread_startup(&watch_thread);
    return RT_EOK;
}

#if !defined(_MSC_VER)
    #define APP_MEM_THRESHOLD 16384
void *cxx_mem_allocate(size_t size)
{
    if (size > APP_MEM_THRESHOLD)
    {
        void *p = app_anim_mem_alloc(size, 1);
        rt_kprintf("Allocate %d, %p\n", size, p);
        return p;
    }
    else
        return rt_malloc(size);
}

extern int rt_in_system_heap(void *ptr);
void cxx_mem_free(void *ptr)
{
    if (rt_in_system_heap(ptr))
        rt_free(ptr);
    else
    {
        rt_kprintf("Free %p\n", ptr);
        app_anim_mem_free(ptr);
    }
}
#endif

INIT_APP_EXPORT(app_watch_init);
