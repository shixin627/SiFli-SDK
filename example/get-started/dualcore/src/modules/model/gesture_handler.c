/**
 ******************************************************************************
 * @file   gesture_handler.c
 * @author Skaiwalk software development team
 ******************************************************************************
 */
/**
 * Copyright (c) 2018 - 2024, Skaiwalk Technology
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice, this
 *    list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form, except as embedded into a Skaiwalk integrated circuit
 *    in a product or a software update for such product, must reproduce the above
 *    copyright notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * 3. The names of Skaiwalk or its contributors may not be used to endorse
 *    or promote products derived from this software without specific prior written permission.
 *
 * 4. This software, with or without modification, must only be used with a
 *    Skaiwalk integrated circuit.
 *
 * 5. Any binary form of this software must not be reverse engineered, decompiled, modified,
 *    or disassembled.
 *
 * THIS SOFTWARE IS PROVIDED BY SKAIWALK TECHNOLOGY "AS IS" AND ANY EXPRESS
 * OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES
 * OF MERCHANTABILITY, NONINFRINGEMENT, AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL SKAIWALK TECHNOLOGY OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE
 * GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT
 * OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include <rtthread.h>
#include "gesture_handler.h"
#include "skai_trail.h"
#ifdef BSP_USING_MODEL_WATCH_SYS_INTERACT
#include "watch_system_interact.h"
#endif
#include "communicate_update_image.h"
#include "bloc_peripheral.h"
#include "bloc_control.h"
#include "bloc_motion_tracking.h"
#include "bloc_v2t.h"
#include "common_widget.h"
#include "app_mainmenu.h"
#include "ui_handler.h"
#include "watch_global_data.h"
#include "watch_sys_service.h"
#include "disp_refr_governor.h"
#include <string.h>
#include "gui_app_fwk.h"
#include "gui_app_int.h" /* gui_runing_app_t + app_schedule_get_active():可從非 GUI thread 讀前景 app */

#define DBG_TAG "gesture.handler"
#define DBG_LVL DBG_LOG
#include <rtdbg.h>

// #define USE_DOUBLE_TAP_GESTURE

/* Cross-module externs used below — declared at file scope rather than
   inline at each call site. */
extern bool imu_data_collection;
extern bool get_hid_mouse_handfree_mode(void);
extern bool get_imu_data_collection_status(void);
/* app_gesture.c 的三個收集開關(手勢 / raw / mouse)。`get_imu_data_collection_status()`
   只回傳第一個,所以原本的守衛只擋得住其中一種模式。 */
extern bool pause_sleep_cause_of_imu_reson(void);

/**
 * @brief 手勢資料收集進行中嗎 —— 用來擋掉「會導航離開」的手勢。
 *
 * 2026-08-28:收集 app 開著的時候,轉腕 back 與 wrist pronation 都會把使用者
 * 踢出 app(前者走 handle_wrist_back,後者走 lvgl_set_global_keypad_esc_cmd,
 * 兩個都等於返回)。這讓「戴著日常收集」根本做不到 —— 收集時本來就會一直做手勢。
 *
 * 原本的守衛是 `imu_data_collection || get_imu_data_collection_status()`,但後者
 * 就是 `return imu_data_collection`,**兩項是同一個旗標**,所以只擋得住「手勢收集」
 * 那一個開關;用 raw / mouse 收集時照樣會被踢出去。
 *
 * 這裡改成兩條件取聯集:
 *   1. 收集 app 在前景(不管有沒有按下開關,人在那個畫面裡就不該被手勢導航走)
 *   2. 任何一個收集開關開著(即使 app 退到背景,收集還在跑)
 *
 * 前景判斷用 `app_schedule_get_active()` 而不是 `gui_app_is_actived()` —— 後者會
 * assert 呼叫者是 GUI scheduler thread,而這裡跑在 virtual_gesture_processor thread。
 *
 * 左緣右滑返回不受影響:那條路走觸控,不經過這個 handler。
 */
static bool gesture_collection_in_progress(void)
{
#ifdef APP_ID_GESTURE
  gui_runing_app_t *cur = app_schedule_get_active();
  if (cur != RT_NULL && strcmp(cur->id, APP_ID_GESTURE) == 0)
  {
    return true;
  }
#endif
  return pause_sleep_cause_of_imu_reson();
}
#if ENABLE_VIRTUAL_TOUCH
extern void release_navigation_bar(void);
#endif

// create an event to handle hold event detection
static rt_event_t virtual_gesture_detect_event;
static rt_uint32_t last_gesture_event;

void send_virtual_gesture_event(rt_uint32_t e)
{
  if (!SkaiWatchSys.flag_field.is_wearing)
  {
    LOG_W("Not wearing");
    return;
  }
  rt_event_send(virtual_gesture_detect_event, e);
  last_gesture_event = e;
}

/* Short name (<= 8 chars) for the pre-reboot event trail. */
static const char *gesture_event_name(rt_uint32_t e)
{
  switch (e)
  {
  case GESTURE_EVENT_PRESS:
    return "PRESS";
  case GESTURE_EVENT_TAP:
    return "TAP";
  case GESTURE_EVENT_DOUBLE_TAP:
    return "DBLTAP";
  case GESTURE_EVENT_HOLD:
    return "HOLD";
  case GESTURE_EVENT_FINGER_RELEASE:
    return "FINGREL";
  case GESTURE_EVENT_FORCE_RELEASE:
    return "FORCEREL";
  case GESTURE_EVENT_LONGPRESS:
    return "LONGPRS";
  case GESTURE_EVENT_BACK:
    return "BACK";
  case GESTURE_EVENT_WRIST_PRONATION:
    return "PRONATE";
  case GESTURE_EVENT_HAND_RELEASE:
    return "HANDREL";
  case GESTURE_EVENT_MOVE_FORWARD:
    return "FWD";
  case GESTURE_EVENT_MOVE_BACKWARD:
    return "BWD";
  default:
    return "?"; /* several bits at once */
  }
}

static void print_gesture_event(rt_uint32_t recv_set)
{
  switch (recv_set)
  {
  case GESTURE_EVENT_PRESS:
    LOG_I("GESTURE_EVENT_PRESS");
    break;
  case GESTURE_EVENT_TAP:
    LOG_I("GESTURE_EVENT_TAP");
    break;
  case GESTURE_EVENT_DOUBLE_TAP:
    LOG_I("GESTURE_EVENT_DOUBLE_TAP");
    break;
  case GESTURE_EVENT_HOLD:
    LOG_I("GESTURE_EVENT_HOLD");
    break;
  case GESTURE_EVENT_FINGER_RELEASE:
    LOG_I("GESTURE_EVENT_FINGER_RELEASE");
    break;
  case GESTURE_EVENT_FORCE_RELEASE:
    LOG_I("GESTURE_EVENT_FORCE_RELEASE");
    break;
  case GESTURE_EVENT_BACK:
    LOG_I("GESTURE_EVENT_BACK");
    break;
  case GESTURE_EVENT_WRIST_PRONATION:
    LOG_I("GESTURE_EVENT_WRIST_PRONATION");
    break;
  case GESTURE_EVENT_HAND_RELEASE:
    LOG_I("GESTURE_EVENT_HAND_RELEASE");
    break;
  case GESTURE_EVENT_MOVE_FORWARD:
    LOG_I("GESTURE_EVENT_MOVE_FORWARD");
    break;
  case GESTURE_EVENT_MOVE_BACKWARD:
    LOG_I("GESTURE_EVENT_MOVE_BACKWARD");
    break;
  default:
    LOG_E("Unknown gesture event");
    break;
  }
}

#define GESTURE_BREATHE_INTERVAL_MS 500    // 0.5 seconds
#define GESTURE_DOUBLE_TAP_INTERVAL_MS 500 // 0.5 seconds
#define GESTURE_LONG_TAP_UNLOCK_MS 500
#define HALF_SCREEN_HEIGHT (LV_VER_RES / 2)
#define HALF_SCREEN_WIDTH (LV_HOR_RES / 2)

static rt_tick_t last_gesture_time = 0;
static uint8_t gesture_detect_state = gesture_finger_release;
static void set_gesture(rt_tick_t ts, gesture_detect_state_t gesture)
{
  LOG_I("set_gesture: %d to %d", gesture_detect_state, gesture);
  switch (gesture)
  {
  /* All "real" gestures share the same body: stamp time, update state, and
     poke LVGL's activity timer so the screen-off countdown resets. */
  case gesture_press:
  case gesture_tap:
  case gesture_hold:
  case gesture_finger_release:
  case gesture_back:
  case gesture_double_tap:
  case gesture_wrist_pronation:
  case gesture_hand_release:
    last_gesture_time = ts;
    gesture_detect_state = gesture;
    lv_disp_trig_activity(NULL);
    break;
#if GestureLongPress
  case gesture_longpress:
    /* Skip lv_disp_trig_activity — long press is held by user, no need to
       refresh the inactivity timer. */
    last_gesture_time = ts;
    gesture_detect_state = gesture;
    break;
#endif
  case gesture_unknown:
    gesture_detect_state = gesture;
    LOG_W("gesture unknown");
    break;
  default:
    LOG_E("gesture undefined");
    break;
  }
}

static bool open_gesture_model_state = false;
bool open_gesture_model(void)
{
  if (gesture_detect_state == gesture_back && last_gesture_time + 500 > rt_tick_get())
  {
    open_gesture_model_state = false;
  }
  else
  {
    open_gesture_model_state = true;
  }
  return open_gesture_model_state;
}

#ifdef USE_DOUBLE_TAP_GESTURE
static void handle_double_tap(rt_tick_t ts);
#endif

static void handle_finger_tap(rt_tick_t ts);
static void handle_finger_release(rt_tick_t ts);

static void handle_finger_pressed(rt_tick_t ts)
{
#ifdef USE_DOUBLE_TAP_GESTURE
  if ((gesture_detect_state == gesture_press || gesture_detect_state == gesture_tap || gesture_detect_state == gesture_hold) &&
      ts - last_gesture_time < rt_tick_from_millisecond(GESTURE_DOUBLE_TAP_INTERVAL_MS))
  {
    handle_double_tap(ts);
    return;
  }
#endif
  control_provider.trigger_finger_event(1);
  set_gesture(ts, gesture_press);
  peripheral_provider.set_tap_status(true);
#if ENABLE_VIRTUAL_TOUCH
  gesture_touch_event_handler();
#endif
}

#if ENABLE_VIRTUAL_TOUCH
static bool scrolling_object_flag = false;
void scrolling_object(bool open_scrolling_object_flag)
{
  LOG_D("scrolling_object_start:%d,%d,%d", SkaiWatchSys.motion_control_lock, scrolling_object_flag, open_scrolling_object_flag);
  if (SkaiWatchSys.motion_control_lock || (scrolling_object_flag && !open_scrolling_object_flag))
  {
    return;
  }
  scrolling_object_flag = true;
  peripheral_provider.set_tap_status(true);
  simulate_press_by_orientation();
  LOG_D("scrolling_object_end");
}

void stop_scrolling_object(void)
{
  LOG_D("stop_scrolling_object_start");
  if (!scrolling_object_flag)
  {
    return;
  }
  scrolling_object_flag = false;
  peripheral_provider.set_tap_status(false);
  LOG_D("stop_scrolling_object_end");
  if (SkaiWatchSys.motion_control_lock)
  {
    return;
  }
}

#endif

static void handle_finger_tap(rt_tick_t ts)
{
  set_gesture(ts, gesture_tap);
  control_provider.trigger_finger_event(0);
  peripheral_provider.set_tap_status(false);
}

static void handle_finger_release(rt_tick_t ts)
{
  set_gesture(ts, gesture_finger_release);
  control_provider.trigger_finger_event(0);
  peripheral_provider.set_tap_status(false);

  if (app_control_get_mouse_mode())
  {
    return;
  }

#if ENABLE_VIRTUAL_TOUCH
  release_navigation_bar();
#endif
}

static void handle_wrist_back(rt_tick_t ts)
{
  if ((ts - last_gesture_time < rt_tick_from_millisecond(GESTURE_BREATHE_INTERVAL_MS)) && gesture_detect_state == gesture_back)
  {
    return;
  }
  set_gesture(ts, gesture_back);
  if ((app_control_get_mouse_mode() && get_hid_mouse_handfree_mode()))
  {
    control_provider.ble_hid_consumer_back();
    return;
  }
  lvgl_set_global_keypad_esc_cmd();
}

#ifdef USE_DOUBLE_TAP_GESTURE
static void handle_double_tap(rt_tick_t ts)
{
  set_gesture(ts, gesture_double_tap);
  control_provider.trigger_finger_event(0);
  peripheral_provider.set_tap_status(false);
  handle_gesture_unlock();
}
#endif

void force_release_finger(void)
{
  LOG_D("%s", __func__);
  if (gesture_detect_state != gesture_finger_release)
  {
    send_virtual_gesture_event(GESTURE_EVENT_FORCE_RELEASE);
  }
}

static void gesture_event_handler_hcpu(rt_uint32_t recv_set)
{
  rt_tick_t current_time = rt_tick_get();
  print_gesture_event(recv_set);
  skai_trail(TR_GESTURE, (uint16_t)recv_set, gesture_event_name(recv_set));
#ifdef APP_WATCH_LITE_OS
  /* Lite OS: only wrist pronation (pull the notification panel) and the wrist
     back gesture. The LCPU PPG tap path still reports press/tap/release; drop
     them here so a stray tap can't click or unlock anything. */
  if (recv_set != GESTURE_EVENT_BACK && recv_set != GESTURE_EVENT_WRIST_PRONATION)
  {
    return;
  }
#endif
  switch (recv_set)
  {
  // 偵測到手指按下，視為press
  case GESTURE_EVENT_PRESS:
  {
    if ((gesture_detect_state == gesture_wrist_pronation || gesture_detect_state == gesture_hand_release || gesture_detect_state == gesture_back) && current_time - last_gesture_time < 600)
    {
      return;
    }
    handle_finger_pressed(current_time);
  }
  break;
  // 偵測到手指按下後250ms之內放開，視為tap
  case GESTURE_EVENT_TAP:
  {
    // if (gesture_detect_state == gesture_press)
    {
      handle_finger_tap(current_time);
    }
  }
  break;
  // 偵測到手指按下後超過250ms，視為hold
  case GESTURE_EVENT_HOLD:
  {
    if (gesture_detect_state == gesture_press)
    {
      set_gesture(current_time, gesture_hold);
    }
  }
  break;
  // 判別為hold後偵測到放開，一律視為release
  case GESTURE_EVENT_FINGER_RELEASE:
  {
    if (gesture_detect_state == gesture_hold)
    {
      if (has_user_started_controlling_with_arm())
      {
        LOG_D("just_release_hold");
        handle_finger_release(current_time);
      }
      else
      {
        LOG_D("just_release_tap after hold");
        handle_finger_tap(current_time);
      }
    }
  }
  break;

  case GESTURE_EVENT_FORCE_RELEASE:
  {
    handle_finger_release(current_time);
    break;
  }

#if GestureLongPress
    // 判別為hold後300ms之內沒放開，視為 longpress
  case GESTURE_EVENT_LONGPRESS:
  {
    set_gesture(gesture_longpress);
    control_provider.trigger_longpress_event();
  }
  break;
#endif

  // 手轉一下，視為swipe back
  case GESTURE_EVENT_BACK:
  {
    /* 收集期間不讓手勢把人導航走 —— 只留左緣右滑返回(走觸控,不經過這裡)。 */
    if (gesture_collection_in_progress())
    {
      return;
    }
    // if (!is_at_home())
    {
      handle_wrist_back(current_time);
    }
    break;
  }

  case GESTURE_EVENT_WRIST_PRONATION:
  {
    /* 同 BACK:非主錶面時這條路會送出全域 ESC(= 返回),一樣會踢出收集 app。 */
    if (gesture_collection_in_progress())
    {
      return;
    }

    set_gesture(current_time, gesture_wrist_pronation);
    /* Navigating motion gesture: this pulls the notification/message center.
     * Treat as an "operate" input so the governor latches 60 Hz + bumps an
     * immediate refresh for a smooth transition. */
    disp_gov_notify_operate();
    if (!gui_app_is_actived(APP_ID_MAIN))
    {
      lvgl_set_global_keypad_esc_cmd();
    }
    else
    {
      if (is_at_home())
      {
        switch_watch_motion_control_mode(true, false);
        animate_to_message_list();
      }
    }
    break;
  }

  /* 雙擊(2026-09-07):stage 2 看到兩個 tap 相距 150~600ms 才送。不改 gesture_detect_state
     —— 第二下的 tap 已經照常走過 handle_finger_tap,這裡只多送一個 LVGL 事件,
     沒有畫面掛 handle_double_tap_event 就等於沒發生。 */
  case GESTURE_EVENT_DOUBLE_TAP:
  {
    if (gesture_collection_in_progress())
    {
      return;
    }
    control_provider.trigger_double_tap_event();
    break;
  }

  case GESTURE_EVENT_HAND_RELEASE:
  {
    LOG_I("[GESTURE]Hand release: %d", current_time);
    if ((gesture_detect_state == gesture_press || gesture_detect_state == gesture_tap || gesture_detect_state == gesture_hold) &&
        current_time - last_gesture_time < 100)
    {
      return;
    }

    set_gesture(current_time, gesture_hand_release);
    handle_gesture_unlock();
    break;
  }

  default:
    break;
  }
}

/* 6 KB (was 2): HAND_RELEASE / double tap call handle_gesture_unlock(), which
   opens the instruction list on this thread (see gesture_recognition_task.c). */
#define THREAD_STACK_SIZE 6144
#define THREAD_PRIORITY RT_THREAD_PRIORITY_LOW - 1
#define THREAD_TIMESLICE 5

static void virtual_gesture_processor(void *parameter)
{
  virtual_gesture_detect_event = rt_event_create("vir_gesture_evt", RT_IPC_FLAG_FIFO);
  rt_uint32_t recv_set = 0;
  while (1)
  {
    rt_event_recv(virtual_gesture_detect_event,
                  GESTURE_ALL_EVENTS, RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR, RT_WAITING_FOREVER, &recv_set);

    gesture_event_handler_hcpu(recv_set);
  }
}

static int create_virtual_gesture_processor(void)
{
  rt_thread_t virtual_gesture_process_thread = rt_thread_create("vir_gesture_task", virtual_gesture_processor,
                                                                RT_NULL, THREAD_STACK_SIZE, THREAD_PRIORITY, THREAD_TIMESLICE);
  if (virtual_gesture_process_thread != RT_NULL)
  {
    rt_thread_startup(virtual_gesture_process_thread);
  }
  return 0;
}
INIT_APP_EXPORT(create_virtual_gesture_processor);

/************************ (C) COPYRIGHT Skaiwalk Technology *******END OF FILE****/