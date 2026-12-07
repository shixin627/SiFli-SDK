/**
 ******************************************************************************
 * @file   bloc_peripheral.c
 * @author Skaiwalk software development team
 ******************************************************************************
 */
/**
 * Copyright (c) 2024 - 2025, Skaiwalk Technology
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice,
 * this list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form, except as embedded into a Skaiwalk
 * integrated circuit in a product or a software update for such product, must
 * reproduce the above copyright notice, this list of conditions and the
 * following disclaimer in the documentation and/or other materials provided
 * with the distribution.
 *
 * 3. The names of Skaiwalk or its contributors may not be used to endorse
 *    or promote products derived from this software without specific prior
 * written permission.
 *
 * 4. This software, with or without modification, must only be used with a
 *    Skaiwalk integrated circuit.
 *
 * 5. Any binary form of this software must not be reverse engineered,
 * decompiled, modified, or disassembled.
 *
 * THIS SOFTWARE IS PROVIDED BY SKAIWALK TECHNOLOGY "AS IS" AND ANY EXPRESS
 * OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES
 * OF MERCHANTABILITY, NONINFRINGEMENT, AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL SKAIWALK TECHNOLOGY OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */
/* Temporary PPG producer/consumer race instrumentation. Remove this line
 * (and the matching one in data_service.c) once verification is done. */
// #ifndef PPG_RACE_DEBUG
//     #define PPG_RACE_DEBUG
// #endif

#include <rtthread.h>
#include <rtdevice.h>
#include <rthw.h> /* rt_hw_interrupt_disable: PC sim has no bf0_hal.h to pull it in */
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include <time.h>
#include "gui_app_pm.h"
#include "watch_global_data.h"
#include "watch_system_interact.h"
#ifdef RT_USING_BLUETOOTH
#include "bf0_ble_bass.h"
#endif
#if defined(USING_FSR_ADC_SAMPLER) && !defined(SOC_BF0_LCPU)
    #include "bf0_hal.h"
#endif
#include "bloc_peripheral.h"
#include "bloc_notification.h"
    #include "bloc_v2t.h"
#ifdef BSP_USING_COMMUNICATE
    #include "communicate_protocol.h"
    #include "communicate_task.h"
#endif
#include "watch_sys_service.h"

#ifndef SOC_BF0_LCPU
    #ifdef BSP_USING_PM
        #include "gui_app_pm.h"
    #endif
#endif

#define DBG_TAG "bloc.peripheral"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

static bool _sleep_mode = false;

bool is_sleep_mode(void)
{
#ifndef SOC_BF0_LCPU
    bool active = gui_is_active();
    return !active;
#else
    return _sleep_mode;
#endif
}

#ifdef SOC_BF0_LCPU
/* Weak hook fired right after the LCPU's mirror of HCPU's GUI sleep state
   flips. Override in LCPU app (e.g. main.c) to drive screen-state-aware
   peripheral toggles — e.g. arm BMI270 HW wrist-wake on sleep, switch back
   to SW state machine on wake so post-wake gestures (back / pronation /
   lift2) keep working. */
RT_WEAK void on_lcpu_sleep_mode_changed(bool sleep)
{
    (void)sleep;
}

void set_sleep_mode(bool mode)
{
    if (_sleep_mode == mode)
    {
        return;
    }
    _sleep_mode = mode;
    on_lcpu_sleep_mode_changed(mode);
}
#else

bool is_hcpu_suspend(void)
{
    return SkaiWatchSys.sys_power_status == SYS_POWER_STATUS_OFF;
}
#endif

/* tap and hold mode variables */
static bool enable_tap_and_hold = ENABLE_TAP_AND_HOLD;
bool get_enable_tap_and_hold(void)
{
    return enable_tap_and_hold;
}
void set_enable_tap_and_hold(bool enable)
{
    if (enable_tap_and_hold == enable)
    {
        return;
    }
    enable_tap_and_hold = enable;
    LOG_I("Tap and Hold mode %s", enable ? "enabled" : "disabled");
}

#ifdef SOC_BF0_LCPU
    #define THREAD_STACK_SIZE 2 * 1024
#else
    #define THREAD_STACK_SIZE 4 * 1024
#endif

#ifndef SOC_BF0_LCPU
    #define THREAD_PRIORITY 8
    #define THREAD_TIMESLICE 10

static bool _tap_status = false;
static bool get_tap_status(void)
{
    return _tap_status;
}
static void set_tap_status(bool status)
{
    if (_tap_status != status)
    {
        _tap_status = status;
        LOG_I("set tap status %d", status);
    }
}

PeripheralProvider peripheral_provider;
static rt_thread_t peripheral_task_tid = RT_NULL;
static rt_mq_t peripheral_queue_handle = RT_NULL;
/* At most one battery-refresh event in flight (see notify_battery_voltage):
 * the consumer reads the live SkaiWatchSys values, not the queued arg, so
 * collapsing bursts is lossless — and a full queue can then never starve the
 * battery display for longer than one drain. Shared (not HCPU-gated): the
 * consumer case below compiles on both cores. */
static volatile bool s_battery_evt_pending = false;

static rt_err_t send_peripheral_data(PeripheralMessageData data)
{
    rt_err_t err = rt_mq_send(peripheral_queue_handle, &data, sizeof(data));
    if (err != RT_EOK)
    {
        /* Dropped events were previously silent — that hid a stalled consumer
         * behind a frozen battery/charge display for a whole charge session. */
        LOG_W("peripheral queue full, dropped event %d (err %d)", data.event,
              err);
    }
    return err;
}

    #ifndef SOC_BF0_LCPU
extern void accelerometer_subscribe(void);
extern void accelerometer_unsubscribe(void);
extern void heart_rate_subscribe(void);
extern void heart_rate_unsubscribe(void);
extern void ppg_subscribe(void);
extern void ppg_unsubscribe(void);
extern void audio_subscribe(void);
extern void audio_unsubscribe(void);

        #if defined(BSP_USING_PC_SIMULATOR) && !defined(BSP_USING_HR_CLIENT)
void heart_rate_subscribe(void)
{
    LOG_D("heart rate subscribe");
}
void heart_rate_unsubscribe(void)
{
    LOG_D("heart rate unsubscribe");
}
void ppg_subscribe(void)
{
    LOG_D("ppg subscribe");
}
void ppg_unsubscribe(void)
{
    LOG_D("ppg unsubscribe");
}
void audio_subscribe(void)
{
    LOG_D("audio subscribe");
}
void audio_unsubscribe(void)
{
    LOG_D("audio unsubscribe");
}
        #endif //  #ifndef BSP_USING_PC_SIMULATOR

/* Helpers used by the small wrappers below. The provider exposes them as
   distinct function pointers, so each wrapper has to be its own symbol. */
static void send_simple_event(PeripheralEvent ev)
{
    PeripheralMessageData data = { .event = ev };
    send_peripheral_data(data);
}
static void send_subscribe_event(PeripheralEvent ev, bool status)
{
    PeripheralMessageData data = { .event = ev };
    data.arg.subscribe_status = status;
    send_peripheral_data(data);
}

static void hcpu_reboot(void)  { send_simple_event(HCPU_REBOOT); }
static void hcpu_resume(void)  { send_simple_event(HCPU_RESUME); }
static void hcpu_suspend(void) { send_simple_event(HCPU_SUSPEND); }

static void subscribe_audio_mic_sensor(bool status)
{
    if (voice_provider.audio_subscribed == status) return;
    send_subscribe_event(SUBSCRIBE_AUDIO_MIC, status);
}
static void ppg_sensor_power_control(uint8_t status)    { send_subscribe_event(POWER_MANAGE_HR, status); }
static void subscribe_accelerometer_sensor(bool status) { send_subscribe_event(SUBSCRIBE_ACCELEROMETER, status); }
static void subscribe_hr_sensor(bool status)            { send_subscribe_event(SUBSCRIBE_HR, status); }
static void subscribe_ppg_signal(bool status)           { send_subscribe_event(SUBSCRIBE_PPG, status); }

#if defined(APP_WATCH_LITE_OS) && !defined(SOC_BF0_LCPU)
/* Readers of the accelerometer stream (IMU_DEMAND_* bits). The HCPU has ONE
   accel subscription shared by everyone (accelerometer_subscribe is a no-op
   when already on, one unsubscribe drops it), so the demand is arbitrated here
   instead of each reader subscribing on its own. GUI thread writes it; the
   peripheral task does the actual (un)subscribe, same as every other caller. */
static volatile uint8_t s_imu_demand = 0;

void peripheral_imu_demand_set(uint8_t who, bool on)
{
    uint8_t before = s_imu_demand;
    uint8_t after = on ? (uint8_t)(before | who) : (uint8_t)(before & ~who);
    s_imu_demand = after;
    /* Screen off: HCPU_SUSPEND already dropped the stream and HCPU_RESUME
       re-subscribes from s_imu_demand, so only act while awake. */
    if ((before != 0) != (after != 0) &&
        SkaiWatchSys.sys_power_status == SYS_POWER_STATUS_ON)
    {
        send_subscribe_event(SUBSCRIBE_ACCELEROMETER, after != 0);
    }
}

uint8_t peripheral_imu_demand_get(void)
{
    return s_imu_demand;
}
#endif

static bool motor_on = false;
static rt_timer_t motor_on_timer = NULL;
static void set_motor_off(void *param)
{
    motor_on = false;
}
bool get_motor_status(void)
{
    return motor_on;
}
// Last time a haptic command went out. motor_on above clears ~100 ms after a
// short pulse, but the gesture window that pulse polluted is only delivered
// ~250 ms after its peak, so the gesture gate asks this instead.
static rt_tick_t last_motor_cmd_tick = 0;
bool motor_buzzed_within_ms(uint32_t ms)
{
    return motor_on ||
           (last_motor_cmd_tick != 0 &&
            (rt_tick_get() - last_motor_cmd_tick) < rt_tick_from_millisecond(ms));
}
// For marking the motor as on without actually sending a command, e.g. when the
// haptic plays continuously, we use a timer to automatically turn it off after
// a certain duration.
static void start_motor_on_timer(uint32_t duration_ms)
{
    rt_tick_t ticks = rt_tick_from_millisecond(duration_ms);

    if (motor_on_timer)
    {
        rt_timer_stop(motor_on_timer);
    }

    if (!motor_on_timer)
    {
        motor_on_timer = rt_timer_create("motor_off_timer", set_motor_off, NULL,
                                         ticks, RT_TIMER_FLAG_ONE_SHOT);
    }
    else
    {
        rt_timer_control(motor_on_timer, RT_TIMER_CTRL_SET_TIME, &ticks);
    }

    if (motor_on_timer)
    {
        rt_timer_start(motor_on_timer);
    }
}

static void control_motor_vibration(bool enable, motor_params_t *params)
{
    if (SkaiWatchSys.sys_power_status != SYS_POWER_STATUS_ON)
    {
        LOG_W("Cannot control motor while HCPU is suspended");
        return;
    }
    LOG_I("Control motor: %s, duty_cycle: %d, period: %d, repeat_times: %d",
          enable ? "ON" : "OFF", params ? params->duty_cycle : 0,
          params ? params->period : 0, params ? params->repeat_times : 0);
    PeripheralMessageData data;
    data.event = CONTROL_MOTOR;
    data.arg.motor_control.enable = enable;
    if (enable && params)
    {
        data.arg.motor_control.params = *params;
    }
    send_peripheral_data(data);

    /* Hold the sleep gate (get_motor_status) while the haptic plays, then
       auto-clear. The LCPU motor task runs for roughly
       (period / 1000) * repeat_times ms (see bloc_motor_vibrate); period is in
       microseconds. Re-arming on every call means continuous scrolling keeps
       extending the window, so motor_on drops ~100 ms after the last buzz.
       Without this, motor_on latched true on the first vibration and HCPU
       never slept again ("Sleep skipped: motor active"). */
    if (enable && params)
    {
        motor_on = true;
        last_motor_cmd_tick = rt_tick_get();
        {
            extern void skai_trail(uint8_t evt, uint16_t arg, const char *tag);
            skai_trail(11 /* TR_MOTOR */, (uint16_t)params->duty_cycle, RT_NULL);
        }
        if (params->repeat_times == 0)
        {
            /* Continuous vibration until an explicit stop: hold the flag and
               rely on the disable branch below to clear it (no auto-off). */
            if (motor_on_timer)
            {
                rt_timer_stop(motor_on_timer);
            }
        }
        else
        {
            start_motor_on_timer(
                (params->period / 1000) * params->repeat_times + 100);
        }
    }
    else
    {
        /* Explicit stop (params == NULL): clear now so a stale auto-off timer
           can't keep the watch awake. */
        if (motor_on_timer)
        {
            rt_timer_stop(motor_on_timer);
        }
        motor_on = false;
    }
}

static void save_watch_shared_prefs(watch_prefs_key key)
{
    PeripheralMessageData data;
    data.event = SAVE_SHARE_PREFS;
    data.arg.value = key;
    send_peripheral_data(data);
}

static void notify_battery_voltage(uint16_t voltage)
{
    if (s_battery_evt_pending)
        return;
    PeripheralMessageData data;
    data.event = NOTIFY_BATTERY_VOLTAGE;
    data.arg.data = voltage;
    /* Set before sending so the consumer's clear can never be lost; revert on
     * a failed send or the flag would wedge with nothing in the queue. */
    s_battery_evt_pending = true;
    if (send_peripheral_data(data) != RT_EOK)
        s_battery_evt_pending = false;
}

static bool low_power_warning = false;
static void charge_status_callback(uint8_t status)
{
    PeripheralMessageData data;
    data.event = CHARGE_STATUS_CALLBACK;
    data.arg.value = status;
    send_peripheral_data(data);
}

    #ifdef USING_FSR_ADC_SAMPLER
/* FSR-402 ADC HW driver (was in hid_mouse.c). Init runs at INIT_APP_EXPORT
 * time so any consumer (bloc_control sampler thread, in-app timer) can read
 * the device without coordinating init. */
        #define FSR_ADC_DEV_NAME "bat1"
        #define FSR_ADC_CHANNEL  3

static rt_device_t fsr_adc_dev = NULL;

void fsr_adc_init(void)
{
    HAL_PIN_Set_Analog(PAD_PB25, 1);
    fsr_adc_dev = rt_device_find(FSR_ADC_DEV_NAME);
    if (fsr_adc_dev != NULL)
    {
        rt_adc_enable((rt_adc_device_t)fsr_adc_dev, FSR_ADC_CHANNEL);
        LOG_I("FSR-402 ADC initialized on channel %d", FSR_ADC_CHANNEL);
    }
    else
    {
        LOG_E("FSR-402 ADC device not found!");
    }
}

/* drv_adc.c 在單次轉換的原始值超過校正上限時(輸入電壓過高)會塞 *value = 50000
   ("output 5v as invalid voltage")並回 RT_ERROR。但 rt_adc_read() 把 convert()
   的回傳碼整個丟掉、只回 value,所以那個 RT_ERROR 到不了這裡 — 唯一拿得到的訊號
   就是這個哨兵值本身。50000 mV 是真實電路不可能出現的讀值。 */
        #define FSR_ADC_INVALID_MV 50000

rt_err_t fsr_adc_read_value(rt_uint32_t *value)
{
    RT_ASSERT(value != NULL);

    if (fsr_adc_dev == NULL)
        return -RT_EIO;

    rt_uint32_t v = rt_adc_read((rt_adc_device_t)fsr_adc_dev, FSR_ADC_CHANNEL);
    if (v >= FSR_ADC_INVALID_MV)
        return -RT_EIO;

    *value = v;
    return RT_EOK;
}

static int fsr_adc_hw_init(void)
{
    fsr_adc_init();
    return 0;
}
INIT_APP_EXPORT(fsr_adc_hw_init);
    #endif // USING_FSR_ADC_SAMPLER

    #else

static void sensor_power_manage(uint8_t type, uint32_t data)
{
    if (type == SENSOR_IMU)
    {
        PeripheralMessageData msg;
        msg.event = POWER_MANAGE_IMU;
        msg.arg.data = data;
        send_peripheral_data(msg);
    }
    else if (type == SENSOR_PPG)
    {
        PeripheralMessageData msg;
        msg.event = POWER_MANAGE_HR;
        msg.arg.data = data;
        send_peripheral_data(msg);
    }
}
    #endif // #ifndef SOC_BF0_LCPU

static int bloc_peripheral_register(void)
{
    peripheral_provider.get_tap_status = get_tap_status;
    peripheral_provider.set_tap_status = set_tap_status;
    #ifndef SOC_BF0_LCPU
    peripheral_provider.hcpu_reboot = hcpu_reboot;
    peripheral_provider.hcpu_resume = hcpu_resume;
    peripheral_provider.hcpu_suspend = hcpu_suspend;
    peripheral_provider.hr_set_power = ppg_sensor_power_control;
    peripheral_provider.subscribe_accelerometer_sensor =
        subscribe_accelerometer_sensor;
    peripheral_provider.subscribe_hr_sensor = subscribe_hr_sensor;
    peripheral_provider.subscribe_ppg_signal = subscribe_ppg_signal;
    peripheral_provider.control_motor = control_motor_vibration;
    peripheral_provider.subscribe_audio_mic_sensor = subscribe_audio_mic_sensor;
    peripheral_provider.save_watch_shared_prefs = save_watch_shared_prefs;
    peripheral_provider.notify_battery_voltage = notify_battery_voltage;
    peripheral_provider.charge_status_callback = charge_status_callback;
    #else
    peripheral_provider.sensor_power_manage = sensor_power_manage;
    #endif
    return 0;
}
INIT_APP_EXPORT(bloc_peripheral_register);

/* Stall telemetry: stamped when the task picks up a message. A handler that
 * blocks leaves the stamp frozen while the queue backs up — the exact state
 * bloc_peripheral_stall_check() looks for. s_task_last_evt then names the
 * handler that is stuck. */
static volatile rt_tick_t s_task_alive_tick;
static volatile uint8_t s_task_last_evt = 0xFF;

static void peripheral_task_entry(void *parameter)
{
    static PeripheralMessageData data;
    s_task_alive_tick = rt_tick_get();
    while (1)
    {
        if (rt_mq_recv(peripheral_queue_handle, &data, sizeof(data),
                       RT_WAITING_FOREVER) == RT_EOK)
        {
            s_task_alive_tick = rt_tick_get();
            s_task_last_evt = (uint8_t)data.event;
            LOG_D("handle peripheral message: %d\n", data.event);
            switch (data.event)
            {
    #ifndef SOC_BF0_LCPU
            case SUBSCRIBE_ACCELEROMETER:
            {
                if (data.arg.subscribe_status)
                {
                    accelerometer_subscribe();
                }
                else
                {
                    accelerometer_unsubscribe();
                }
            }
            break;
            case SUBSCRIBE_HR:
            {
                if (data.arg.subscribe_status)
                {
                    heart_rate_subscribe();
                }
                else
                {
                    heart_rate_unsubscribe();
                }
            }
            break;
        #if !kReleaseMode
            case SUBSCRIBE_PPG:
            {
                if (data.arg.subscribe_status)
                {
                    ppg_subscribe();
                }
                else
                {
                    ppg_unsubscribe();
                }
            }
            break;
        #endif
            case SUBSCRIBE_AUDIO_MIC:
            {
                if (data.arg.subscribe_status)
                {
                    audio_subscribe();
                }
                else
                {
                    audio_unsubscribe();
                }
                voice_provider.audio_subscribed = data.arg.subscribe_status;
            }
            break;
        #ifndef BSP_USING_PC_SIMULATOR
            case HCPU_REBOOT:
            {
                watch_config_struct_flash_write();
                rt_thread_mdelay(50);
                extern void drv_reboot(void);
                drv_reboot();
                break;
            }
            case HCPU_RESUME:
            {
                watch_sys_sync.sync_api_lock(SkaiWatchSys.motion_control_lock);
                // rt_thread_mdelay(50);
    #ifdef APP_WATCH_LITE_OS
                /* lite: no gesture recognition / arm control reading it at
                   screen-on - stream only while a reader wants it (mouse mode,
                   see peripheral_imu_demand_set). */
                if (s_imu_demand != 0)
                    accelerometer_subscribe();
    #else
                accelerometer_subscribe();
    #endif
                // rt_thread_mdelay(60);
                // 防止正在測量時被打斷
    #ifndef APP_WATCH_LITE_OS
                /* lite: no health and wear detect is off, so nothing reads the
                   PPG between wake and standby - powering it here only lit the
                   LED (HRV 100 Hz). The factory test subscribes HR, which powers
                   the sensor on its own (hr_service subscribe handler). */
                if (SkaiWatchSys.hrs_start_up_mode == 0)
                {
                    peripheral_provider.hr_set_power(1);
                }
    #endif
                extern void wakeup_chack_music_pause(void);
                wakeup_chack_music_pause();
                watch_sys_sync.notify_system_wakeup();
                SkaiWatchSys.pre_hcpu_wakeup_tick = rt_tick_get();
                SkaiWatchSys.sys_power_status = SYS_POWER_STATUS_ON;
                break;
            }

            case HCPU_SUSPEND:
            {
                watch_sys_sync.notify_system_standby();
                if (SkaiWatchSys.hrs_start_up_mode == 0)
                {
                    watch_sys_sync.hr_power_manage(0);
                }
                // rt_thread_mdelay(60);
                accelerometer_unsubscribe();
                // rt_thread_mdelay(50);
                SkaiWatchSys.sys_power_status = SYS_POWER_STATUS_SLEEP;
                break;
            }
        #endif // BSP_USING_PC_SIMULATOR
            case POWER_MANAGE_HR:
            {
                watch_sys_sync.hr_power_manage(data.arg.subscribe_status);
                break;
            }
    #else

            case POWER_MANAGE_HR:
            {
                if (peripheral_provider.hr_set_power)
                {
                    peripheral_provider.hr_set_power(data.arg.data);
                }
            }
            break;
            case POWER_MANAGE_IMU:
            {
                if (peripheral_provider.imu_set_power)
                {
                    LOG_D("power manage imu: %d\n", data.arg.data);
                    peripheral_provider.imu_set_power(data.arg.data);
                }
            }
            break;
    #endif // #ifndef SOC_BF0_LCPU

    #ifdef BSP_USING_WATCH_SYS_CLIENT
            case CONTROL_MOTOR:
            {

                if (data.arg.motor_control.enable)
                {
                    motor_params_t param = {
                        .duty_cycle = data.arg.motor_control.params.duty_cycle,
                        .period = data.arg.motor_control.params.period,
                        .repeat_times =
                            data.arg.motor_control.params.repeat_times,
                    };
                    watch_sys_sync.control_motor(true, &param);
                }
                else
                {
                    watch_sys_sync.control_motor(false, NULL);
                }
            }
            break;
    #endif

            case SAVE_SHARE_PREFS:
            {
    #ifndef BSP_USING_PC_SIMULATOR
                watch_prefs_key local_key = (watch_prefs_key)data.arg.value;
                store_watch_prefs_async(local_key);
    #endif
                break;
            }

            case NOTIFY_BATTERY_VOLTAGE:
            {
                s_battery_evt_pending = false;
    #ifndef BSP_USING_PC_SIMULATOR
                    // Notify system components about battery status
        #ifdef BSP_USING_BLOC_NOTIFY
                notify_provider.battery_voltage(SkaiWatchSys.battery_vol_value);
                notify_provider.battery_level(SkaiWatchSys.battery_level_value);
        #endif
                ble_bass_notify_battery_lvl(SkaiWatchSys.watch_conn_id,
                                            SkaiWatchSys.battery_level_value);

                // Handle low battery warnings and shutdown
                if (SkaiWatchSys.battery_level_value <= 1)
                {
                    if (!low_power_warning)
                    {
                        low_power_warning = true;
                        LOG_W("Battery level is very low, please charge it.");
                        interact_bat_low_level(true);
                    }
                    else if (SkaiWatchSys.battery_level_value == 0)
                    {
                        if (SkaiWatchSys.charger_status == InCharging)
                        {
                            LOG_W("Battery level is 0, but charging in "
                                  "progress.");
                        }
                        else
                        {
                            LOG_W("Battery level is 0, power off.");
                        }
                    }
                }
                else if (low_power_warning)
                {
                    // Clear warning once battery is above critical level
                    low_power_warning = false;
                    LOG_I("Battery level is normal.");
                    interact_bat_low_level(false);
                }
    #endif
                break;
            }

            case CHARGE_STATUS_CALLBACK:
    #ifdef BSP_USING_BLOC_NOTIFY
                notify_provider.charge_status(SkaiWatchSys.charger_status);
    #endif
                break;

            default:
            {
                LOG_W("unknown peripheral event: %d", data.event);
            }
            break;
            }
        }
    }
}

/* Called from the perception periodic thread (60 s cadence). A stall means one
 * handler is blocked while events queue up; past that point every new event is
 * silently dropped (queue depth 10), which freezes the battery/charge display
 * even though SkaiWatchSys keeps updating. Log-only by design: auto-restarting
 * the task could tear half-done I2C/flash work. */
#define PERIPHERAL_STALL_THRESHOLD_MS 30000

void bloc_peripheral_stall_check(void)
{
    static bool s_stalled = false;
    if (peripheral_queue_handle == RT_NULL)
        return;
    rt_tick_t gap = (rt_tick_t)(rt_tick_get() - s_task_alive_tick);
    bool stalled =
        (peripheral_queue_handle->entry > 0) &&
        (gap > rt_tick_from_millisecond(PERIPHERAL_STALL_THRESHOLD_MS));
    if (stalled && !s_stalled)
    {
        LOG_E("peripheral task stalled: %d queued, busy %d ticks, last event %d",
              peripheral_queue_handle->entry, gap, s_task_last_evt);
    }
    else if (!stalled && s_stalled)
    {
        LOG_I("peripheral task recovered");
    }
    s_stalled = stalled;
}

static int peripheral_task_init(void)
{
    peripheral_queue_handle =
        rt_mq_create("peripheral_queue", sizeof(PeripheralMessageData), 10,
                     RT_IPC_FLAG_FIFO);
    peripheral_task_tid =
        rt_thread_create("peripheral", peripheral_task_entry, RT_NULL,
                         THREAD_STACK_SIZE, THREAD_PRIORITY, THREAD_TIMESLICE);
    if (peripheral_task_tid != RT_NULL)
    {
        rt_thread_startup(peripheral_task_tid);
    }
    return 0;
}

INIT_APP_EXPORT(peripheral_task_init);
#endif // #ifndef SOC_BF0_LCPU

watch_sensor_t watch_sensor;

#if defined(SOC_BF0_HCPU)

void process_motion_sensor_data(motion_sensor_data_t *data)
{
    /* Copy IMU timestamp/acce/gyro only; mag and sample_rate are populated
       elsewhere and must not be clobbered, so don't copy the whole struct. */
    watch_sensor.imu_data.timestamp = data->imu.timestamp;
    watch_sensor.imu_data.acce      = data->imu.acce;
    watch_sensor.imu_data.gyro      = data->imu.gyro;
    watch_sensor.motion_data        = data->motion;
    if (watch_sensor.imu_sem)
    {
        rt_sem_release(watch_sensor.imu_sem);
    }
}

#elif defined(SOC_BF0_LCPU)
int16_t gsensor_fifo_buffer[GSENSOR_FIFO_BUFFER_SIZE][3];
uint16_t gsensor_fifo_buffer_index = 0;

static int watch_sensor_init_lcpu(void)
{
    #if ENABLE_IMU_SEM_FIFO
    watch_sensor.imu_sem = rt_sem_create("imu_sem", 0, RT_IPC_FLAG_FIFO);
    #endif
    return 0;
}
INIT_APP_EXPORT(watch_sensor_init_lcpu);
#endif

void motion_data_fetch(motion_data_t *data)
{
    rt_base_t measurement_level = rt_hw_interrupt_disable();
    watch_sensor.motion_data.measurement_magic = data->measurement_magic;
    watch_sensor.motion_data.measurement_sequence = data->measurement_sequence;
    watch_sensor.motion_data.measurement_hz = data->measurement_hz;
    watch_sensor.motion_data.fusion_acc = data->fusion_acc;
    watch_sensor.motion_data.fusion_gyro = data->fusion_gyro;
    watch_sensor.motion_data.timestamp = data->timestamp;
    watch_sensor.motion_data.linear_acce = data->linear_acce;
    watch_sensor.motion_data.gravity = data->gravity;
    watch_sensor.motion_data.global_q = data->global_q;
    watch_sensor.motion_data.sensor_q = data->sensor_q;
    rt_hw_interrupt_enable(measurement_level);
    // LOG_D("[T:%d]motion_data_fetch", data->timestamp);
}

void process_ppg_sensor_data(uint8_t sample_num, uint32_t *data,
                             uint32_t *data2)
{
    /* Feed channel-0 raw to the bg_hr PI accumulator BEFORE the 2-sample
       truncation below — PI needs the full frame's AC swing. LCPU-ONLY: the raw
       PPG frame hook and bg_hr both live on LCPU, so ppg_pi_feed is defined there
       only; the HCPU copy of this fn is never called (no frame hook on HCPU) and
       must not reference the LCPU-only symbol (else HCPU link fails). */
#ifndef SOC_BF0_HCPU
    extern void ppg_pi_feed(uint8_t n, const uint32_t *raw);
    if (data != NULL) ppg_pi_feed(sample_num, data);
#endif

    if (sample_num > 2)
    {
        sample_num = 2;
    }

    // Process primary PPG data if available
    if (data != NULL)
    {
        watch_sensor.ppg_data.sample_num = sample_num;
        watch_sensor.ppg_data.timestamp = rt_tick_get_millisecond();
        memcpy(watch_sensor.ppg_data.raw_data, data,
               sample_num * sizeof(uint32_t));
    }

    // Process secondary PPG data if available
    if (data2 != NULL)
    {
        watch_sensor.ppg_data2.sample_num = sample_num;
        watch_sensor.ppg_data2.timestamp = rt_tick_get_millisecond();
        memcpy(watch_sensor.ppg_data2.raw_data, data2,
               sample_num * sizeof(uint32_t));
    }

#ifdef PPG_RACE_DEBUG
    {
        // static uint32_t s_prod_seq = 0;
        static uint32_t s_prev_ts = 0;
        uint32_t v0 = (data && sample_num > 0) ? data[0] : 0;
        uint32_t v1 = (data && sample_num > 1) ? data[1] : 0;
        uint32_t ts = (uint32_t)rt_tick_get_millisecond();
        uint32_t gap = s_prev_ts ? (ts - s_prev_ts) : 0;
        s_prod_seq++;
        if (gap > 50)
        {
            LOG_W("[PPG-PROD] seq=%u n=%u v0=%u v1=%u ts=%u GAP=%ums",
                  s_prod_seq, sample_num, v0, v1, ts, gap);
        }
        else
        {
            LOG_I("[PPG-PROD] seq=%u n=%u v0=%u v1=%u ts=%u", s_prod_seq,
                  sample_num, v0, v1, ts);
        }
        s_prev_ts = ts;
    }
#endif

    /* Note: previously released a per-PPG semaphore for a consumer thread.
       That FIFO mechanism (ENABLE_PPG_SEM_FIFO) is gated off on both cores
       and has been removed. */
}

#ifndef SOC_BF0_LCPU

void hr_data_handler(hr_sensor_data_t *data)
{
    watch_sensor.hr_data.timestamp = data->timestamp;
    watch_sensor.hr_data.hr = data->hr;

    notify_provider.hr(data->hr);
}

#else
static bool imu_data_collection_mode = false;
static bool imu_rawdata_collection = false;
/**
 * @brief Enable or disable IMU data collection
 * @param enable 0: none, 1: low frequency(50Hz), 2: high frequency(250Hz)
 */
void set_imu_data_collection(bool enable)
{
    imu_data_collection_mode = enable;
}

/**
 * @brief Enable or disable IMU raw data collection
 * @param enable true to enable collection, false to disable
 */
void set_imu_rawdata_collection(bool enable)
{
    LOG_D("Set IMU raw data collection: %d", enable);
    extern void hr_set_power(uint8_t arg);
    extern int hr_service_subscriber_count(void);
    bool was = imu_rawdata_collection;
    /* Collection needs a live raw-PPG stream (it rides on the acce service
     * via watch_sensor.ppg_data): force the sensor ON for the whole session
     * — every other hr_set_power request is vetoed while the flag is set —
     * and hand power management back when the session ends. Ordering vs the
     * flag is load-bearing both ways: power-off must run AFTER the flag is
     * cleared, or the veto blocks us; power-on raises the flag FIRST and
     * bypasses hr_set_power, because a bg_hr burst in flight would veto
     * hr_set_power(1) and leave the whole session at 25 Hz (see
     * hr_service_raw_collection_power_on). */
    if (enable && !was)
    {
        extern void hr_service_raw_collection_power_on(void);
        imu_rawdata_collection = true;
        hr_service_raw_collection_power_on();
    }
    else if (!enable && was)
    {
        imu_rawdata_collection = false;
        if (hr_service_subscriber_count() == 0)
        {
            hr_set_power(0);
        }
        else
        {
            /* Someone subscribed to HR mid-session and had its sensor-mode
             * switch deferred by the veto (hr_service.c's subscribe handler).
             * The flag is already clear, so hand the sensor over now — without
             * this the subscriber sits on a raw-mode sensor and never gets a
             * BPM until something else happens to re-init it. */
            extern void hr_reapply_subscriber_mode(void);
            hr_reapply_subscriber_mode();
        }
    }
}

bool imu_rawdata_collection_active(void)
{
    return imu_rawdata_collection;
}

#endif // #ifndef SOC_BF0_LCPU

// ----- RTC -----
static time_t now;
time_t get_current_time(void)
{
    time(&now);
    return now;
}

/************************ (C) COPYRIGHT Skaiwalk Technology *******END OF
 * FILE****/
