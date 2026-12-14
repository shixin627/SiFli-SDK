/*
 * SPDX-FileCopyrightText: 2021-2021 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <rtthread.h>
#include <rtdevice.h>
#include <rthw.h>
#include <stdlib.h>
#include <board.h>
#include <string.h>
#include <math.h>
#include "bf0_hal_hlp.h"
#include "bf0_sibles.h"
#include "bf0_ble_gap.h"
#include "bf0_sibles_nvds.h"
#include "bf0_ble_fmpt.h"
#include "bf0_ble_pxpr.h"
// #define USING_BLE_SERIAL
#ifdef USING_BLE_SERIAL
    #include "bf0_sibles_serial_trans_service.h"
#endif
#include "bf0_ble_bass.h"
#ifdef BSP_BLE_TIMEC
    #include "bf0_ble_tipc.h"
#endif
#include "bf0_sibles_advertising.h"

#include "watch_global_data.h"
#include "instruction_list.h"
#include "notification_reply.h"
#include "communicate_protocol.h"
#include "communicate_task.h"
#include "bloc_control.h"
#include "bloc_peripheral.h"
#include "bloc_weather.h"
#include "bloc_setting.h"
#include "bloc_notification.h"
#include "watch_system_interact.h"
#include "skai_trail.h"
#include "gui_app_pm.h" /* gui_is_active() — screen-state gate for BLE perf */
#ifdef BSP_USING_UI_HANDLER
    #include "ui_handler.h"
#endif
#include "bf0_sibles_internal.h"
#include "bf0_sibles_advertising_internal.h"
#include "ble_connection_manager.h"
#include "ble_device_manager.h"
#include "ble_hid.h"
#ifdef BT_FINSH
    #include "bts2_app_inc.h"
#endif

#define DBG_TAG "ble.app"
#define DBG_LVL DBG_LOG
#include <rtdbg.h>

/* MAC address printf helper. bd_addr_t / bonded_device_t::mac_addr both store
   the address byte-reversed (LSB at index 0); print high-to-low so the output
   matches the canonical XX:XX:XX:XX:XX:XX form humans expect. */
#define MAC_FMT      "%02x:%02x:%02x:%02x:%02x:%02x"
#define MAC_ARG(a)   (a)[5], (a)[4], (a)[3], (a)[2], (a)[1], (a)[0]

// Set default strategy if not defined
#ifndef CONNECT_STRATEGY
    #define CONNECT_STRATEGY CONNECT_STRATEGY_GENERAL
#endif

// Storage for target device address
static ble_gap_addr_t g_target_device_addr = {0};
static uint8_t g_has_target_device = 0;

typedef struct
{
    uint8_t is_power_on;
    uint8_t conn_idx;
#if ENABLE_BG_ADV
    uint8_t is_bg_adv_on;
#endif
    struct
    {
        bd_addr_t peer_addr;
        uint16_t mtu;
        uint16_t conn_interval;
        uint8_t peer_addr_type;
    } conn_para;
    struct
    {
        sibles_hdl srv_handle;
        uint8_t is_audio_subscribed;
    } data;
    ble_hid_data_t hid_data; // HID-specific data
    rt_mailbox_t mb_handle;
} app_env_t;

#define BLE_APP_CATEID 0x4

static app_env_t g_app_env;
static app_env_t *ble_app_get_env(void);

/* 手錶「重生自我介紹」one-shot:手機(重新)訂閱 RX CCCD 後延遲 1.5s 主動送一次
   device info(commu_send_device_info)。手機的 onDeviceInfo handler 會跑全套
   resync(0x20 設備批重推 + 0x6b 錶盤清單 dedup 作廢+重推)。為什麼需要:手錶
   重開機後,手機端的舊 GATT 連線常「無縫」恢復 —— app 層 auth 狀態機不重跑、
   requestDeviceInfo 不再發,所有掛在「連線完成」上的補推保險全部不觸發,錶盤
   清單就停在重生時的空白(founder 2026-07-25 實測)。CCCD 訂閱是手錶端唯一
   可靠看得到的「對方在聽了」事件(手機 stack 層重連必重寫 CCCD),在這裡自我
   介紹=把 pull 的主動權放在知道自己剛重生的一端。延遲 1.5s:避開 CCCD
   callback(BLE thread)上下文直接 TX,也讓手機 service-discovery 尾流先跑完。
   多送冪等 —— 手機側 resync 是 full-replace。 */
static rt_timer_t s_devinfo_intro_timer = NULL;
static void devinfo_intro_timeout(void *parameter)
{
    (void)parameter;
    /* Timer callback context 不可拿 mutex(直接 commu_send 會在 rt_mutex_take
       assert → boot loop,2026-07-25 實證)。只發 msg,LVGL thread 代送。 */
    lvgl_msg_t msg = {.type = LVGL_MSG_TYPE_SEND_DEVICE_INFO};
    lvgl_send_msg(msg);
}

#define USE_BLE_RSSI_CHECK_TIMER
#ifdef USE_BLE_RSSI_CHECK_TIMER
extern uint8_t ble_gap_get_remote_rssi(ble_gap_get_rssi_t *rssi);
static rt_timer_t rssi_timer = NULL;
static void rssi_timer_callback(void *parameter)
{
    ble_gap_get_rssi_t rssi;
    rssi.conn_idx = g_app_env.conn_idx;
    /* Result is delivered asynchronously via BLE_GAP_REMOTE_RSSI_IND; we only
       need to kick off the request here. */
    ble_gap_get_remote_rssi(&rssi);
}
/* Period is in milliseconds. Two main callers:
   - The MTU-exchange path starts it at 10 s for TX-power control (TPC).
   - V2T starts it at 1 s when the user is on the voice screen, for the
     signal-strength UI indicator. */
void start_ble_rssi_checker(uint32_t period_ms)
{
    rt_tick_t ticks = rt_tick_from_millisecond(period_ms);
    if (!rssi_timer)
    {
        rssi_timer = rt_timer_create("rssi_timer", rssi_timer_callback, NULL,
                                     ticks, RT_TIMER_FLAG_PERIODIC);
    }
    else
    {
        rt_timer_stop(rssi_timer);
        rt_timer_control(rssi_timer, RT_TIMER_CTRL_SET_TIME, &ticks);
    }
    rt_timer_start(rssi_timer);
}
void stop_ble_rssi_checker(void)
{
    if (rssi_timer)
    {
        rt_timer_stop(rssi_timer);
        rt_timer_delete(rssi_timer);
        rssi_timer = NULL;
    }
}
#endif

extern void blebredr_rf_power_set(uint8_t type, int8_t txpwr);

/* ===== TX Power Control (TPC) ==========================================
   Three-tier dynamic TX power adjustment driven by remote RSSI:
     - Tier 0 (LOW):  0 dBm   — close to phone, save power
     - Tier 1 (MID):  +3 dBm  — moderate distance, gentle boost
     - Tier 2 (HIGH): +10 dBm — link genuinely marginal (body-blocked /
                                across the room); spend current to hold it

   Tier 2 exists so idle links don't stutter/drop the moment RSSI goes bad
   (phone in the far pocket with a body in between easily hits -80 dBm). The
   +10 dBm cost only kicks in at that edge — average power is unaffected in
   normal proximity. This reverses the old "give up at the edge of range"
   idle behaviour: hold the link instead of dropping it.

   Only active while in an idle profile (SLOW / MEDIUM). FAST / ULTRA hard-pin
   +10 dBm and pause TPC. Hysteresis prevents ping-pong (one step per call):
     0 → 1  when avg RSSI < -75 dBm     1 → 0  when avg RSSI > -55 dBm
     1 → 2  when avg RSSI < -80 dBm     2 → 1  when avg RSSI > -65 dBm
   Plus a 30 s minimum interval between any two changes. */

#define TPC_UPGRADE_LOW_TO_MID    -75
#define TPC_DOWNGRADE_MID_TO_LOW  -55
#define TPC_UPGRADE_MID_TO_HIGH   -80
#define TPC_DOWNGRADE_HIGH_TO_MID -65
#define TPC_MIN_CHANGE_INTERVAL_MS 30000

#define TPC_TIER_COUNT 3
static const int8_t TPC_TIER_DBM[TPC_TIER_COUNT] = {0, 3, 10};
static int8_t   g_tpc_rssi_avg = -50;     /* EMA, dBm */
static uint8_t  g_tpc_rssi_warmup = 0;    /* samples since reset */
static uint8_t  g_tpc_tier = 0;           /* current tier index */
static rt_tick_t g_tpc_last_change_tick = 0;
static bool     g_ble_perf_is_fast = false; /* true while FAST or ULTRA — TPC yields */
static ble_perf_level_t g_ble_perf_level = BLE_PERF_SLOW; /* current applied level, for dedupe */
/* The level in g_ble_perf_level has not reached the phone's link (a fresh link, or
   a request skipped because the phone was not identified yet): the next request
   goes out even at the same level. */
static volatile bool g_ble_perf_dirty = true;
static bool     g_phy_2m = false;           /* current link PHY: false=1M true=2M (D) */

static void ble_tpc_reset(void)
{
    g_tpc_rssi_avg = -50;
    g_tpc_rssi_warmup = 0;
    g_tpc_tier = 0;
    g_tpc_last_change_tick = 0;
}

static void ble_tpc_on_rssi_sample(int8_t rssi)
{
    /* Bootstrap the EMA on the first few samples instead of dragging the
       seed value into the average for 30 s+. */
    if (g_tpc_rssi_warmup < 5)
    {
        g_tpc_rssi_avg = rssi;
        g_tpc_rssi_warmup++;
        return;
    }
    /* EMA: alpha = 0.3, integer math with rounding. */
    g_tpc_rssi_avg = (int8_t)((g_tpc_rssi_avg * 7 + (int)rssi * 3 + 5) / 10);

    /* TPC only owns TX power in the idle profiles (SLOW / MEDIUM). FAST /
       ULTRA callers are intentionally aggressive — don't fight them. */
    if (g_ble_perf_is_fast)
    {
        return;
    }
    /* Rate-limit changes to avoid oscillation when RSSI sits near a band edge. */
    rt_tick_t now = rt_tick_get();
    if ((now - g_tpc_last_change_tick) <
        rt_tick_from_millisecond(TPC_MIN_CHANGE_INTERVAL_MS))
    {
        return;
    }

    uint8_t target = g_tpc_tier;
    if (g_tpc_tier == 0 && g_tpc_rssi_avg < TPC_UPGRADE_LOW_TO_MID)
        target = 1;
    else if (g_tpc_tier == 1 && g_tpc_rssi_avg < TPC_UPGRADE_MID_TO_HIGH)
        target = 2;
    else if (g_tpc_tier == 1 && g_tpc_rssi_avg > TPC_DOWNGRADE_MID_TO_LOW)
        target = 0;
    else if (g_tpc_tier == 2 && g_tpc_rssi_avg > TPC_DOWNGRADE_HIGH_TO_MID)
        target = 1;

    if (target != g_tpc_tier)
    {
        blebredr_rf_power_set(0, TPC_TIER_DBM[target]);
        LOG_I("TPC: tier %d → %d (avg RSSI=%d dBm)",
              g_tpc_tier, target, g_tpc_rssi_avg);
        g_tpc_tier = target;
        g_tpc_last_change_tick = now;
    }
}

/* ADR-0008: the GAP device-name / appearance reader is removed. Device names
   and types now arrive over SKAI_LINK (SkaiWatchSys.device_name and
   device_registry), so the watch no longer reads them over GATT on connect. */

static bool _rssi_signal_bad = false;
void set_signal_bad(bool bad)
{
    if (bad != _rssi_signal_bad)
    {
        _rssi_signal_bad = bad;
        // notify_signal_bad(bad);
    }
}

static app_env_t *ble_app_get_env(void)
{
    return &g_app_env;
}

SIBLES_ADVERTISING_CONTEXT_DECLAR(g_app_advertising_bg_context);

SIBLES_ADVERTISING_CONTEXT_DECLAR(g_app_advertising_context);

/**
 * @brief Get the first bonded device address for directed advertising
 * @param addr Pointer to store the bonded device address
 * @return 1 if bonded device found, 0 otherwise
 */
static uint8_t ble_app_get_bonded_device_addr(ble_gap_addr_t *addr)
{
    if (g_has_target_device)
    {
        memcpy(addr, &g_target_device_addr, sizeof(ble_gap_addr_t));
        LOG_I("Using cached bonded device addr: " MAC_FMT " (type:%d)",
              MAC_ARG(addr->addr.addr), addr->addr_type);
        return 1;
    }

    /* ADR-0008: no device-manager database anymore. The directed-advertising
       target is cached on connect (ble_app_set_bonded_device_addr) and restored
       from the last-primary pref at boot. No cache → fall back to undirected. */
    LOG_I("No cached target device");
    return 0;
}

/**
 * @brief Set bonded device address for directed advertising
 * @param addr Pointer to the bonded device address
 */
void ble_app_set_bonded_device_addr(ble_gap_addr_t *addr)
{
    memcpy(&g_target_device_addr, addr, sizeof(ble_gap_addr_t));
    g_has_target_device = 1;
    LOG_I("Saved bonded device addr: " MAC_FMT " (type:%d)",
          MAC_ARG(addr->addr.addr), addr->addr_type);
}

/**
 * @brief Start advertising with whitelist filter for specific target device
 * @param device_idx Device index in bonded devices database
 * @note This function sets up whitelist-based advertising to only allow
 * connection from the specified device
 */
void ble_app_start_targeted_advertising(uint8_t device_idx)
{
    // Get bonded device database
    const bonded_devices_db_t *db = ble_dev_mgr_get_database();
    if (!db || device_idx >= MAX_BONDED_DEVICES)
    {
        LOG_E("Invalid device index or database");
        return;
    }

    const bonded_device_t *target_dev = &db->devices[device_idx];
    if (!target_dev->is_valid)
    {
        LOG_E("Target device[%d] is not valid", device_idx);
        return;
    }

    LOG_I("Starting targeted advertising for device[%d]: %s", device_idx,
          target_dev->device_name);
    LOG_I("Target MAC: " MAC_FMT, MAC_ARG(target_dev->mac_addr));

    // Set this device as the active device (this will also set it as target
    // device and save to flash)
    ble_dev_mgr_set_active_device(device_idx);

    // Restart advertising with the new target device
    ble_app_advertising_start(false, false);

    LOG_I("Targeted advertising started for device[%d]", device_idx);
}


/********************** Start of Skaiwalk BLE Application
 * *********************************/
#define ble_app_service_uuid                                                   \
    {0x53, 0x49, 0x46, 0x4C, 0x49, 0x42, 0x4C, 0x45,                           \
     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}

#define ble_app_tx_uuid                                                        \
    {0x53, 0x49, 0x46, 0x4C, 0x49, 0x42, 0x4C, 0x45,                           \
     0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}

#define ble_app_rx_uuid                                                        \
    {0x53, 0x49, 0x46, 0x4C, 0x49, 0x42, 0x4C, 0x45,                           \
     0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}

enum ble_app_att_list
{
    BLE_APP_SVC,
    BLE_APP_TX_CHAR,
    BLE_APP_TX_VALUE,
    BLE_APP_RX_CHAR,
    BLE_APP_RX_VALUE,
    BLE_APP_RX_CCCD,
    BLE_APP_ATT_NB
};

#define SERIAL_UUID_16(x) {((uint8_t)(x & 0xff)), ((uint8_t)(x >> 8))}

struct attm_desc_128 ble_app_att_db[] = {
    [BLE_APP_SVC] = {SERIAL_UUID_16(ATT_DECL_PRIMARY_SERVICE), PERM(RD, ENABLE),
                     0, 0},
    [BLE_APP_TX_CHAR] = {SERIAL_UUID_16(ATT_DECL_CHARACTERISTIC),
                         PERM(RD, ENABLE), 0, 0},
    [BLE_APP_TX_VALUE] = {ble_app_tx_uuid,
                          PERM(RD, ENABLE) | PERM(WRITE_REQ, ENABLE) |
                              PERM(WRITE_COMMAND, ENABLE),
                          PERM(UUID_LEN, UUID_128) | PERM(RI, ENABLE),
                          BLE_APP_CHAR_MAX_LEN},
    [BLE_APP_RX_CHAR] = {SERIAL_UUID_16(ATT_DECL_CHARACTERISTIC),
                         PERM(RD, ENABLE), 0, 0},
    [BLE_APP_RX_VALUE] = {ble_app_rx_uuid,
                          PERM(RD, ENABLE) | PERM(NTF, ENABLE) |
                              PERM(IND, ENABLE),
                          PERM(UUID_LEN, UUID_128) | PERM(RI, ENABLE),
                          BLE_APP_CHAR_MAX_LEN},
    [BLE_APP_RX_CCCD] = {SERIAL_UUID_16(ATT_DESC_CLIENT_CHAR_CFG),
                         PERM(RD, ENABLE) | PERM(WRITE_REQ, ENABLE),
                         PERM(RI, ENABLE), 2},
};

static uint8_t g_ble_app_svc[ATT_UUID_128_LEN] = ble_app_service_uuid;
static sibles_hdl g_sifli_test_ble_test_hdl;

// sifli ble test
static uint8_t *ble_app_get_cbk(uint8_t conn_idx, uint8_t idx, uint16_t *len)
{
    LOG_D("ble_app_get_cbk %d", idx);
    switch (idx)
    {
    case BLE_APP_TX_VALUE:
    {
        break;
    }
    }
    *len = 1;
    return 0;
}

/* 最後一次寫 SkaiLink 自家服務的連線(= 手機;電腦不寫這個服務)。 */
static volatile uint8_t s_custom_rx_conn = 0xFF;
/* 每條連線各自的 RX CCCD 訂閱狀態(bit = conn_idx)。lite 雙連線時電腦也看得到這個服務,
   它寫一次「取消訂閱」不能被當成手機斷線(會清掉媒體卡、connected_to_phone 變 false)。 */
static volatile uint8_t s_rx_sub_mask = 0;

/* Bytes over the phone's data service (our protocol, both ways) and the voice
   stream — the traffic that shares the radio with the computer's HID link.
   Diagnostics only (tp_bench status). */
static volatile uint32_t s_phone_tx_bytes, s_phone_rx_bytes;

static uint8_t ble_app_set_cbk(uint8_t conn_idx, sibles_set_cbk_t *para)
{
    switch (para->idx)
    {
    case BLE_APP_TX_VALUE:
    {
        s_custom_rx_conn = conn_idx; /* login / bond 隨後就在這條上處理 */
        s_phone_rx_bytes += para->len;
        L1_receive_data_without_crc_check(para->value, para->len);
        break;
    }
    break;
    case BLE_APP_RX_CCCD:
    {
        bool subscribed = *(para->value) == 1;
        uint8_t bit = conn_idx < 8 ? (uint8_t)(1u << conn_idx) : 0;
        if (subscribed)
            s_rx_sub_mask |= bit;
        else
            s_rx_sub_mask &= (uint8_t)~bit;
        LOG_I("BLE_APP_RX_CCCD conn %d val %d mask 0x%02x", conn_idx, *(para->value),
              s_rx_sub_mask);
        /* 還有別條連線(手機)訂閱著 = 這次只是另一條(電腦)取消,手機的鏈路不受影響。 */
        if (!subscribed && s_rx_sub_mask != 0)
            break;
        SkaiWatchSys.connected_to_phone = subscribed;
        instruction_list_link_changed(subscribed);
        notification_reply_link(subscribed);
        notify_provider.bluetooth_connection();
        if (subscribed)
        {
            app_env_t *env = ble_app_get_env();
            SkaiWatchSys.paired_info.paired_flag = 1;
            SkaiWatchSys.paired_info.paired_num = 1;
            rt_memcpy((void *)SkaiWatchSys.paired_info.newest_addr,
                      (const void *)env->conn_para.peer_addr.addr, 6);
            /* 重生自我介紹:延遲送 device info,見 s_devinfo_intro_timer 註解。 */
            if (!s_devinfo_intro_timer)
            {
                rt_tick_t ticks = rt_tick_from_millisecond(1500);
                s_devinfo_intro_timer =
                    rt_timer_create("devinfo_intro", devinfo_intro_timeout, NULL,
                                    ticks, RT_TIMER_FLAG_ONE_SHOT);
            }
            if (s_devinfo_intro_timer)
            {
                rt_timer_stop(s_devinfo_intro_timer); /* re-subscribe 重新計時 */
                rt_timer_start(s_devinfo_intro_timer);
            }
        }
        else
        {
            app_env_t *env = ble_app_get_env();
            SkaiWatchSys.paired_info.paired_flag = 0;
            SkaiWatchSys.paired_info.paired_num = 0;
            rt_memset((void *)SkaiWatchSys.paired_info.newest_addr, 0, 8);
            /* 取消訂閱等同鏈路失效 — 跟斷線一樣把音樂 widget 收掉。 */
            {
                extern void media_clear_on_link_down(void);
                media_clear_on_link_down();
            }
        }
    }
    break;
    default:
        break;
    }
    return 0;
}

static void skaiwalk_ble_service_init()
{
    sibles_register_svc_128_t svc;

    svc.att_db = (struct attm_desc_128 *)&ble_app_att_db;
    svc.num_entry = BLE_APP_ATT_NB;
    svc.sec_lvl = PERM(SVC_AUTH, SEC_CON) | PERM(SVC_UUID_LEN, UUID_128) |
                  PERM(SVC_MI, DISABLE);
    svc.uuid = g_ble_app_svc;
    g_sifli_test_ble_test_hdl = sibles_register_svc_128(&svc);
    if (g_sifli_test_ble_test_hdl)
    {
        sibles_register_cbk(g_sifli_test_ble_test_hdl, ble_app_get_cbk,
                            ble_app_set_cbk);
    }
}

#ifdef APP_WATCH_LITE_OS
/* ble_pc_link_svc.c — the desktop app's data channel next to HID (lite OS). */
extern void ble_pc_link_svc_init(void);
#endif

static uint8_t phone_device_idx = 0xFF;
/* Callers pass (min, max) — the old signature had the parameter names swapped
   (inv_max first), so every request went out with intv_min > intv_max, which
   the host rejects (GAPC op 9 ret 162): no perf level ever actually applied.
   Two such requests back-to-back took the LCPU BLE controller down (bus fault
   + DBG_Trigger assert, 2026-07-02 mouse-app ULTRA crash). */
void skaiwalk_ble_app_update_conn_param(uint8_t conn_idx, uint16_t inv_min,
                                        uint16_t inv_max, uint16_t latency,
                                        uint16_t timeout)
{
    /* Zero-init: ce_len_min/max are sent to the controller; stack garbage
       here is an invalid connection-event duration. 0 = let controller pick. */
    ble_gap_update_conn_param_t conn_para = {0};
    conn_para.conn_idx = conn_idx;
    conn_para.intv_max = inv_max;
    conn_para.intv_min = inv_min;
    conn_para.latency = latency;
    conn_para.time_out = timeout;

    LOG_D("Request conn param update: intv_min=%d (%.2f ms), intv_max=%d (%.2f "
          "ms), latency=%d, timeout=%d",
          inv_min, inv_min * 1.25f, inv_max, inv_max * 1.25f, latency, timeout);

    uint8_t ret = ble_gap_update_conn_param(&conn_para);
    LOG_D("ble_gap_update_conn_param result: %d", ret);
}

/* ---- Advertising-interval backoff ----
   When disconnected, advertise FAST briefly for a quick reconnect, then back
   off to SLOW to save radio power. Reset to FAST on (dis)connect. This only
   touches the *advertising* interval while disconnected; once connected the
   connection interval (and thus notification/data latency) is unaffected. */
/* Three-tier backoff (units are 0.625ms for adv interval):
   T0 FAST 200ms -> quick (re)connect right after boot or disconnect
   T1 MID  1.2s  -> after FAST_WINDOW (10s); phone likely to return soon
   T2 SLOW 2s    -> after MID_TOTAL (10min total); long absence / overnight
   (FAST=200ms not 30ms: the phone's scan cadence bounds reconnect speed, so
    200ms reconnects about as fast; and FAST only lasts 10s so its rate is
    power-irrelevant vs the MID/SLOW hours.) */
#define ADV_INTERVAL_FAST 0x140     /* 200 ms (320 units) */
#define ADV_INTERVAL_MID  0x780     /* 1.2 s (1920 units) */
#define ADV_INTERVAL_SLOW 0xC80     /* 2 s   (3200 units) */
#define ADV_FAST_WINDOW_MS 10000UL  /* FAST -> MID after this long */
#define ADV_MID_TOTAL_MS 600000UL   /* MID -> SLOW at this total elapsed (10 min) */
static uint16_t s_adv_interval = ADV_INTERVAL_FAST;
static uint8_t s_adv_tier = 0;      /* 0=FAST 1=MID 2=SLOW */
/* rt_timer (NOT lv_timer): the backoff must (a) be safe to arm/stop from the
   BLE host thread (connect/disconnect inds run there), and (b) keep advancing
   while the screen is OFF — exactly the overnight case. LVGL v8 timers are
   unlocked (data race from the BLE thread) AND frozen by lv_timer_enable(false)
   on screen-off, so an lv_timer here would both race and never reach SLOW. A
   SOFT one-shot rt_timer is kernel-safe from any context and fires regardless
   of LVGL/screen state. Created once, then only stop/start/SET_TIME — never
   deleted while live, so no use-after-free. */
static rt_timer_t adv_backoff_timer = RT_NULL;
/* Runtime-tunable copies (live MSH tuning). */
static uint16_t s_adv_mid = ADV_INTERVAL_MID;
static uint16_t s_adv_slow = ADV_INTERVAL_SLOW;
static uint32_t s_adv_fast_window_ms = ADV_FAST_WINDOW_MS;
static uint32_t s_adv_mid_total_ms = ADV_MID_TOTAL_MS;
/* lite OS「配對電腦」期間:整段配對時間都維持 FAST + 滑鼠外觀,不走 backoff。
   原本 10 s 後就降到 MID(1.2 s)且外觀換回一般 HID,電腦「新增裝置」清單很快就
   看不到手錶,手錶卻還顯示「Stop Pairing」(founder 2026-12-08)。到期時間跟
   pc_link.c 的 PC_PAIR_TIMEOUT_MS 一致;UI 沒在輪詢時也由 backoff 計時器自己收掉。 */
#define PC_PAIR_ADV_MS (3UL * 60UL * 1000UL)
static volatile bool s_pc_pairing;
static rt_tick_t s_pc_pair_deadline;

/* One GAP peripheral link. Advertising requests come from several threads,
   but only ble_app_entry rebuilds the controller activity. */
#define BLE_APP_ADV_REQUEST 0x10000u
static bool adv_request_pending;
static bool adv_mouse_mode;
static bool adv_worker_queued;
static volatile bool adv_delete_pending;
static volatile bool bluetooth_broadcasting_status;

/* ── 手機 + 電腦雙連線(lite OS, 2026-12-05)──────────────────────────────────
   ADR-0008 起是「單一主連線」:任何一條連上就停廣播、斷線只認最後連上的那條。lite OS
   要讓電腦用 BLE HID 跟手機同時連著,所以連線改按遮罩逐條追蹤:
     - 連線數 < BLE_APP_MAX_LINKS 且允許第二條時,連上之後仍以慢速間隔繼續廣播,
       讓電腦(或斷掉的手機)連進來;
     - 斷線逐條處理,只有全部斷光才回到 DISCONNECTED。
   s_second_link_allowed 只有 lite OS 會打開 —— 非 lite 版行為與 ADR-0008 完全相同。 */
#define BLE_APP_MAX_LINKS 2
void ble_app_advertising_start(bool mouse_mode, bool pairing_mode);
static volatile uint8_t s_link_mask; /* bit n = conn_idx n 連著(conn_idx < 8) */
/* 每條連線的對方位址(連上時記)與最後一次寫 SkaiLink 自家服務的連線 —— 只有手機
   會寫這個服務,電腦(HID host)不會。雙連線時靠這兩個分出手機與電腦。 */
static uint8_t s_link_addr[8][6];
static bool s_phone_addr_known;
static volatile bool s_second_link_allowed;

uint8_t ble_app_link_count(void)
{
    uint8_t m = s_link_mask, n = 0;
    while (m)
    {
        n += m & 1u;
        m >>= 1;
    }
    return n;
}

bool ble_app_link_is_up(uint8_t conn_idx)
{
    return conn_idx < 8 && (s_link_mask & (1u << conn_idx)) != 0;
}

/* 這條連線的對方是不是已知的手機(本次開機 login/bond 過的那支)。
   手機位址還不知道時回 false,由呼叫端決定要不要保守處理。 */
extern uint8_t peer_addr[6];
bool ble_app_link_is_phone(uint8_t conn_idx)
{
    if (conn_idx >= 8 || !s_phone_addr_known)
        return false;
    return rt_memcmp(s_link_addr[conn_idx], peer_addr, 6) == 0;
}

bool ble_app_phone_addr_known(void)
{
    return s_phone_addr_known;
}

/* 每條連線目前的 connection interval(1.25 ms 單位;連上/更新時記)與「已替它要過指標用參數」。
   skaiwatch_ble_set_performance() 只調手機那條(watch_conn_id),電腦的 HID 連線原本從來沒人
   要過參數 —— 停在電腦連線時自己挑的值(常見 30-50 ms),觸控板/飛鼠就是偶爾卡卡的。 */
static uint16_t s_link_intv[8];
static uint16_t s_link_lat[8];     /* slave latency */
static uint16_t s_link_intv_max[8]; /* largest interval seen this connection */
static uint8_t s_link_upd[8];      /* parameter updates this connection (saturates) */
static rt_tick_t s_link_ptr_tick[8]; /* last parameter request, either kind (0 = none yet) */
static uint8_t s_link_ptr_cnt[8];    /* requests since the link last changed mode */
static uint8_t s_link_mode[8];       /* LINK_MODE_*: what the watch last wanted for the link */

#define LINK_MODE_NONE    0
#define LINK_MODE_POINTER 1
#define LINK_MODE_IDLE    2

/* 指標用連線參數:15 ms 固定間隔(Apple 准許 min=max=15 ms;Windows 也收),slave latency 4
   讓沒在動時手錶 radio 最多 75 ms 才醒一次省電,有報告要送時下一個 15 ms 事件就出去。
   ST 3 s > (4+1) × 15 ms × 2。 */
#define PTR_LINK_INTV    12 /* 15 ms */
#define PTR_LINK_LATENCY 4
#define PTR_LINK_TIMEOUT 300 /* 3 s */

/* 閒置用連線參數(電腦連著、但沒在用觸控板/飛鼠/聽寫):45-60 ms、latency 4,radio 最多
   300 ms 才醒一次(指標參數是 75 ms)。HID 報告是手錶往電腦送,latency 不會延遲送出;只有電腦
   往手錶的資料(工作清單、正在播放)最多晚 300 ms。Apple:min + 15 ms ≤ max、
   max × (lat+1) = 300 ms ≤ 2 s、ST 4 s > 300 ms × 3。 */
#define IDLE_LINK_INTV_MIN 36 /* 45 ms */
#define IDLE_LINK_INTV_MAX 48 /* 60 ms */
#define IDLE_LINK_LATENCY  4
#define IDLE_LINK_TIMEOUT  400 /* 4 s */

/* 同一模式內:兩次請求至少隔 PTR_REQ_GAP_MS、最多 PTR_REQ_MAX 次 —— 電腦之後把 interval
   調回去(或拒絕)時會再要,但不會狂發。切換模式(進出觸控板)時計數歸零,否則進出幾次觸控板
   後就再也要不到 15 ms;但同一條連線任兩次請求仍至少隔 LINK_REQ_MIN_GAP_MS(連續參數請求曾
   把 LCPU BLE controller 弄掛,見 skaiwalk_ble_app_update_conn_param)。被擋下的切換不記錄,
   下一次呼叫再試。pc_link worker 每秒呼叫(電腦連上滿 2 s 起,pc_link.c),進觸控板/開始聽寫
   時 GUI thread 也呼叫。 */
#define PTR_REQ_GAP_MS 10000
#define PTR_REQ_MAX 5
#define LINK_REQ_MIN_GAP_MS 1000

/* Record that a link already is where `mode` wants it, without asking the peer. */
static void link_mode_note(uint8_t conn_idx, uint8_t mode)
{
    rt_base_t level = rt_hw_interrupt_disable();
    if (s_link_mode[conn_idx] != mode)
    {
        s_link_mode[conn_idx] = mode;
        s_link_ptr_cnt[conn_idx] = 0;
    }
    rt_hw_interrupt_enable(level);
}

/* Check-and-claim one `mode` request on a link under a lock: the GUI thread and the
   pc_link worker both call. *nth = which request of this mode it is. */
static bool link_param_claim(uint8_t conn_idx, uint8_t mode, uint8_t *nth)
{
    rt_tick_t now = rt_tick_get();
    rt_base_t level = rt_hw_interrupt_disable();
    uint8_t cnt = s_link_mode[conn_idx] == mode ? s_link_ptr_cnt[conn_idx] : 0;
    rt_tick_t since = now - s_link_ptr_tick[conn_idx];
    bool skip = (s_link_ptr_tick[conn_idx] != 0 &&
                 since < rt_tick_from_millisecond(LINK_REQ_MIN_GAP_MS)) ||
                cnt >= PTR_REQ_MAX ||
                (cnt > 0 && since < rt_tick_from_millisecond(PTR_REQ_GAP_MS));
    if (!skip)
    {
        s_link_mode[conn_idx] = mode;
        s_link_ptr_cnt[conn_idx] = (uint8_t)(cnt + 1);
        s_link_ptr_tick[conn_idx] = now ? now : 1;
    }
    rt_hw_interrupt_enable(level);
    *nth = (uint8_t)(cnt + 1);
    return !skip;
}
/* Current connection interval of a link, in 1.25 ms units (0 = unknown). */
uint16_t ble_app_link_interval(uint8_t conn_idx)
{
    return conn_idx < 8 ? s_link_intv[conn_idx] : 0;
}

/* Phone link for diagnostics: conn index (0xFF none), interval / latency
   (1.25 ms units), the perf level last applied, bytes sent / received. */
void ble_app_phone_link_info(uint8_t *idx, uint16_t *intv, uint16_t *lat, uint8_t *perf,
                             uint32_t *tx_bytes, uint32_t *rx_bytes)
{
    uint8_t i = phone_device_idx;
    *idx = i;
    *intv = i < 8 ? s_link_intv[i] : 0;
    *lat = i < 8 ? s_link_lat[i] : 0;
    *perf = (uint8_t)g_ble_perf_level;
    *tx_bytes = s_phone_tx_bytes;
    *rx_bytes = s_phone_rx_bytes;
}

/* Connection parameters of a link for the Development page: current interval and
   latency, the largest interval seen and how many updates the peer made since it
   connected (a computer raising the interval later = the occasional cursor lag).
   false = link down. */
bool ble_app_link_param_info(uint8_t conn_idx, uint16_t *intv, uint16_t *lat,
                             uint16_t *intv_max, uint8_t *updates)
{
    if (conn_idx >= 8 || !ble_app_link_is_up(conn_idx))
        return false;
    *intv = s_link_intv[conn_idx];
    *lat = s_link_lat[conn_idx];
    *intv_max = s_link_intv_max[conn_idx];
    *updates = s_link_upd[conn_idx];
    return true;
}

void ble_app_link_request_pointer_params(uint8_t conn_idx)
{
    if (!ble_app_link_is_up(conn_idx))
        return;
    uint16_t cur = s_link_intv[conn_idx];
    if (cur != 0 && cur <= PTR_LINK_INTV)
    {
        link_mode_note(conn_idx, LINK_MODE_POINTER); /* already fast enough */
        return;
    }
    uint8_t nth;
    if (!link_param_claim(conn_idx, LINK_MODE_POINTER, &nth))
        return;
    LOG_W("conn %d interval %d -> request pointer params (15 ms, latency %d), #%d", conn_idx,
          cur, PTR_LINK_LATENCY, nth);
    skaiwalk_ble_app_update_conn_param(conn_idx, PTR_LINK_INTV, PTR_LINK_INTV, PTR_LINK_LATENCY,
                                       PTR_LINK_TIMEOUT);
}

/* Nothing needs the fast link any more: ask once for the idle parameters, so the
   radio stops waking every 75 ms for a computer link nobody is using. Once per
   change into idle — if the computer then picks something else, leave it. */
void ble_app_link_request_idle_params(uint8_t conn_idx)
{
    if (!ble_app_link_is_up(conn_idx) || s_link_mode[conn_idx] == LINK_MODE_IDLE)
        return;
    uint16_t cur = s_link_intv[conn_idx];
    if (cur >= IDLE_LINK_INTV_MIN)
    {
        link_mode_note(conn_idx, LINK_MODE_IDLE); /* already slow (e.g. Windows' 45 ms) */
        return;
    }
    uint8_t nth;
    if (!link_param_claim(conn_idx, LINK_MODE_IDLE, &nth))
        return;
    LOG_I("conn %d interval %d -> request idle params (45-60 ms, latency %d)", conn_idx, cur,
          IDLE_LINK_LATENCY);
    skaiwalk_ble_app_update_conn_param(conn_idx, IDLE_LINK_INTV_MIN, IDLE_LINK_INTV_MAX,
                                       IDLE_LINK_LATENCY, IDLE_LINK_TIMEOUT);
}

#ifdef RT_USING_FINSH
/* pc_diag(pc_link.c)用:dump 雙連線的辨識狀態。 */
void ble_app_link_dump(void)
{
    rt_kprintf("links mask=0x%02x phone_idx=%d custom_rx=%d phone_addr_known=%d\n",
               s_link_mask, phone_device_idx, s_custom_rx_conn, s_phone_addr_known);
    rt_kprintf("phone addr %02x:%02x:%02x:%02x:%02x:%02x\n", peer_addr[5], peer_addr[4],
               peer_addr[3], peer_addr[2], peer_addr[1], peer_addr[0]);
    for (uint8_t i = 0; i < 8; i++)
    {
        if (!ble_app_link_is_up(i))
            continue;
        const uint8_t *a = s_link_addr[i];
        rt_kprintf("  conn %d addr %02x:%02x:%02x:%02x:%02x:%02x is_phone=%d intv=%d(x1.25ms)\n",
                   i, a[5], a[4], a[3], a[2], a[1], a[0], ble_app_link_is_phone(i),
                   s_link_intv[i]);
    }
}
#endif

/* 廣播是否還有空位(呼叫端持有 critical section 或接受 race 的讀取)。 */
static bool adv_link_slot_free(void)
{
    if (SkaiWatchSys.gap_conn_state != GAP_CONN_STATE_CONNECTED)
        return true;
    return s_second_link_allowed && ble_app_link_count() < BLE_APP_MAX_LINKS;
}

static void adv_backoff_start(void);
static void adv_backoff_stop(void);

void skaiwalk_ble_gap_connected_ind(ble_gap_connect_ind_t *ind)
{
    skai_trail(TR_BLE, 1, RT_NULL);
    rt_enter_critical();
    SkaiWatchSys.gap_conn_state = GAP_CONN_STATE_CONNECTED;
    adv_request_pending = false;
    adv_mouse_mode = false;
    rt_exit_critical();
    /* A start confirmation can also arrive after this event. */
    if (bluetooth_broadcasting_status)
        sibles_advertising_stop(g_app_advertising_context);
    if (phone_device_idx == ind->conn_idx)
    {
        SkaiWatchSys.watch_conn_id = ind->conn_idx;
        SkaiWatchSys.conn_interval = ind->con_interval;
        SkaiWatchSys.conn_latency = ind->con_latency;
        SkaiWatchSys.conn_superv_tout = ind->sup_to;
        SkaiWatchSys.connected_to_phone = false; // is subscribed?
        instruction_list_link_changed(false);
        notification_reply_link(false);
        LOG_D("Connected to %d with interval=%d", ind->conn_idx,
              ind->con_interval);

        notify_provider.bluetooth_connection();
    }
    /* Connected — cancel any pending backoff and reset to FAST so the next
       disconnect starts the quick-reconnect window again. */
    adv_backoff_stop();
    s_adv_interval = ADV_INTERVAL_FAST;
    /* lite OS:還有空位 = 繼續以慢速廣播,讓第二台(電腦)連得進來。 */
    if (s_second_link_allowed && ble_app_link_count() < BLE_APP_MAX_LINKS)
    {
        s_adv_interval = s_adv_slow;
        ble_app_advertising_start(false, false);
    }
}

void skaiwalk_ble_gap_update_conn_param_ind(
    ble_gap_update_conn_param_ind_t *ind)
{
    LOG_I("conn %d updated interval: %d (%.2f ms), latency: %d, timeout: %d", ind->conn_idx,
          ind->con_interval, ind->con_interval * 1.25f, ind->con_latency,
          ind->sup_to);
    if (ind->conn_idx < 8)
        s_link_intv[ind->conn_idx] = ind->con_interval;
    SkaiWatchSys.conn_interval = ind->con_interval;
    SkaiWatchSys.conn_latency = ind->con_latency;
    SkaiWatchSys.conn_superv_tout = ind->sup_to;
}

void skaiwalk_disconnected_ind(ble_gap_disconnected_ind_t *ind)
{
    skai_trail(TR_BLE, (uint16_t)((uint16_t)ind->reason << 8), RT_NULL);
    if (!s_second_link_allowed)
    {
        /* ADR-0008 單一主連線:只認最後連上的那條。 */
        if (g_app_env.conn_idx != ind->conn_idx)
            return;
        SkaiWatchSys.gap_conn_state = GAP_CONN_STATE_DISCONNECTED;
    }
    else
    {
        /* 雙連線:遮罩已在 ble_app_event_handler 清掉這條;還有別條就仍是 CONNECTED,
           env 的「目前連線」改指向還活著的那條(RSSI/TPC 讀它)。 */
        if (ble_app_link_count() == 0)
            SkaiWatchSys.gap_conn_state = GAP_CONN_STATE_DISCONNECTED;
        else if (g_app_env.conn_idx == ind->conn_idx)
        {
            for (uint8_t i = 0; i < 8; i++)
            {
                if (ble_app_link_is_up(i))
                {
                    g_app_env.conn_idx = i;
                    break;
                }
            }
        }
    }
    if (phone_device_idx == ind->conn_idx)
    {
        LOG_I("Disconnected from %d", ind->conn_idx);
        SkaiWatchSys.connected_to_phone = false;
        instruction_list_link_changed(false);
        notification_reply_link(false);
        notify_provider.bluetooth_connection();
        /* 音樂 widget 的操作全部要送回手機 — 連線沒了就不該再擺在那裡讓人按。 */
        {
            extern void media_clear_on_link_down(void);
            media_clear_on_link_down();
        }
        /* 手機在 link teardown 時清掉 active target;錶端的去重記憶也要作廢,
           不然重連後進滑鼠頁重送同一台會被吞掉(手機沒目標、觸控板不動)。 */
        {
            extern void commu_active_device_forget(void);
            commu_active_device_forget();
        }

#ifdef USE_BLE_RSSI_CHECK_TIMER
        stop_ble_rssi_checker();
#endif
        /* Wipe TPC state so the next connection starts at tier 0 (0 dBm).
           Otherwise an old "user-walked-far" tier could persist across a
           reconnect, burning power before the first RSSI sample arrives. */
        ble_tpc_reset();
        g_ble_perf_is_fast = false;
        g_ble_perf_level = BLE_PERF_SLOW;
        g_ble_perf_dirty = true;
        g_phy_2m = false; /* a fresh link starts at 1M (D) */
        /* 雙連線:手機斷了,它的 conn_idx 之後可能被電腦重用 —— 不能讓電腦被當成手機。
           手機重連後的 LOGIN/BOND 會再設回來(set_main_phonepeer_addr)。 */
        if (s_second_link_allowed)
            phone_device_idx = 0xFF;
    }
    /* A peer can disconnect before it subscribes or becomes phone_device_idx. */
    adv_backoff_start();
    ble_app_advertising_start(false, false);
}

void skaiwalk_ble_mtu_exchange_ind(sibles_mtu_exchange_ind_t *ind)
{
    SkaiWatchSys.watch_mtu = ind->mtu;

    /* PHY is no longer forced to 2M here (D). A fresh link is 1M, which is
       exactly what the idle profile wants for margin; skaiwatch_ble_set_
       performance() now drives the PHY per tier — 2M only for FAST / ULTRA
       bulk transfer, 1M for the SLOW / MEDIUM idle tiers. */

    /* Kick off TX-power control: sample remote RSSI every 10 s while
       connected, feed ble_tpc_on_rssi_sample() to ramp TX power
       between tiers (0 / +3 / +10 dBm). Cheap (one BLE controller read
       per sample) and only runs while the watch is connected. */
    ble_tpc_reset();
    start_ble_rssi_checker(10000);
}

/* blebredr_rf_power_set extern is declared at the top of this file (near
   the TPC block) so static helpers there can call it. */
/* OTA pins the link at ULTRA; declared locally to avoid pulling
   communicate_update_image.h into main.c (matches the drv_reboot pattern). */
extern bool is_ble_dfu_thread_running(void);

/* ---- Link PHY control (D) ----
   2M PHY halves per-packet airtime (~50% less radio energy) but costs ~3 dB
   receiver sensitivity. That trade only pays off while pushing data, so 2M is
   pinned for the active tiers (FAST / ULTRA) and dropped back to 1M for the
   idle tiers (SLOW / MEDIUM): the tiny keep-alive packets save almost nothing
   at 2M, while the 3 dB margin meaningfully cuts edge-of-range stutter/drops.
   Deduped — only issues an LL_PHY_REQ when the PHY actually changes. If the
   peer doesn't support 2M the request is ignored and the link stays 1M. */
static void ble_app_set_phy(uint8_t conn_idx, bool use_2m)
{
    if (use_2m == g_phy_2m)
        return;
    uint8_t p = use_2m ? GAP_PHY_LE_2MBPS : GAP_PHY_LE_1MBPS;
    ble_gap_update_phy_t phy = {
        .conn_idx = conn_idx,
        .tx_phy   = p,
        .rx_phy   = p,
        .phy_opt  = 0,
    };
    uint8_t ret = ble_gap_update_phy(&phy);
    LOG_I("Request %s PHY for conn %d: ret=%d", use_2m ? "LE 2M" : "LE 1M",
          conn_idx, ret);
    g_phy_2m = use_2m; /* fire-and-forget; peer confirms via LE_PHY_UPDATE_IND */
}

void skaiwatch_ble_set_performance(ble_perf_level_t level)
{
    app_env_t *env = ble_app_get_env();
    if (env->is_power_on == false)
    {
        return;
    }
    /* Screen-aware idle (A): a SLOW request means "return to idle". While the
       screen is on, idle is MEDIUM — the panel dominates power, so there is no
       reason to accept SLOW's ~1.2 s latency. This single remap makes every
       op-completion set_performance(SLOW) (V2T / file / gesture / mouse / OTA
       exit) resolve correctly without threading screen state through each
       caller. Screen off → gui_is_active() false → stays SLOW. Done first so
       the guards and dedupe below all see the true intended level. */
    if (level == BLE_PERF_SLOW && gui_is_active())
    {
        level = BLE_PERF_MEDIUM;
    }
#ifdef APP_WATCH_LITE_OS
    /* lite, touchpad open with the computer linked: the phone link must not go
       FAST (15-35 ms, latency 0). A file sync to the phone at FAST was measured
       taking the radio from the computer's 15 ms HID link: cursor updates every
       ~30 ms, 55 moves dropped on a full TX queue, whole strokes lost
       (_tp_diag.ps1, 2026-12-07). The sync still runs, at MEDIUM. OTA (ULTRA)
       is not capped. */
    if (level == BLE_PERF_FAST && app_control_get_mouse_mode() && ble_app_link_count() >= 2)
    {
        level = BLE_PERF_MEDIUM;
    }
#endif
    /* While a BLE DFU (OTA) is in flight, pin the link at ULTRA: ignore any
       request to drop below it. Voice (FAST/SLOW), file transfer and gesture
       set lower levels for their own latency needs, but SLOW (slave latency=9,
       ~1.2 s effective wake) starves the OTA stream and trips the DFU 5 s
       inactivity terminate. The OTA's own ULTRA request passes (not below
       ULTRA); its SLOW on exit runs after the DFU thread loop ends, when
       is_ble_dfu_thread_running() is already false, so it isn't blocked. */
    if (level < BLE_PERF_ULTRA && is_ble_dfu_thread_running())
    {
        return;
    }
    /* Mouse mode: block DOWNGRADES only. Any conn-param switch while the
       LCPU is idle or mid-transition (mouse-entry IMU spin-up, pointer-idle
       lull) reproducibly crashes its BLE controller (BFAR 0x4068004C,
       2026-07-02 ×4 — watch- and phone-initiated alike), so unrelated
       modules (e.g. v2t teardown) must not inject switches mid-mouse.
       Raises pass: the mouse app's own delayed FAST arrives with the flag
       already set. Exit paths clear the flag before their SLOW drop. */
    if (level < g_ble_perf_level && app_control_get_mouse_mode())
    {
        return;
    }
    /* Dedupe: each call re-issues a LL_CONNECTION_PARAM_REQ over the air
       even when the params don't change, which briefly stalls data flow.
       Callers can invoke this freely (e.g. start of every received file)
       and we collapse same-level requests into a no-op here. */
    if (level == g_ble_perf_level && !g_ble_perf_dirty)
    {
        return;
    }
    /* The phone's link, never a guess: with a computer linked too (lite OS) a stale
       watch_conn_id would re-tune the computer's HID link instead. Unknown phone
       = nothing to tune yet; the level is left unapplied so it goes out later. */
    if (s_second_link_allowed &&
        (phone_device_idx >= 8 || phone_device_idx != SkaiWatchSys.watch_conn_id ||
         !ble_app_link_is_up(phone_device_idx)))
    {
        LOG_W("ble_set_performance %d: phone link unknown (phone %d, watch_conn_id %d), skipped",
              level, phone_device_idx, SkaiWatchSys.watch_conn_id);
        g_ble_perf_level = level; /* wanted; applied once the phone is known */
        g_ble_perf_dirty = true;
        return;
    }
    LOG_I("ble_set_performance %d -> %d", g_ble_perf_level, level);
    g_ble_perf_level = level;
    g_ble_perf_dirty = false;
    g_ble_perf_is_fast = (level >= BLE_PERF_FAST); /* TPC yields only to FAST/ULTRA */
    switch (level)
    {
    case BLE_PERF_ULTRA:
        /* Ultra profile (OTA only): same TX pin as FAST, but push the
           connection interval below the Apple Accessory guideline to
           maximize throughput during firmware update. iOS may clamp the
           request up to its 15 ms floor — that's fine, the negotiated
           value is still <= FAST's. Don't use outside OTA: the phone
           may reject the update or fall back to default params, and the
           tight window leaves no slack for other BLE traffic. */
        blebredr_rf_power_set(0, 10);
        // Ultra: Min=6 (7.5 ms), Max=12 (15 ms), latency=0, ST=5 s
        skaiwalk_ble_app_update_conn_param(SkaiWatchSys.watch_conn_id, 6, 12,
                                           0, 500);
        break;
    case BLE_PERF_FAST:
        /* Fast profile (V2T / file transfer / HID): hard-pin TX to +10 dBm
           regardless of TPC state — active operations can't afford a TX
           dip mid-transfer if RSSI happens to be good right then. TPC
           stays paused until we switch back to slow. */
        blebredr_rf_power_set(0, 10);
        // Apple Accessory Design Guidelines:
        //   Interval Min >= 15 ms, Interval Max - Min >= 20 ms,
        //   Slave Latency <= 30, Supervision Timeout <= 6 s
        // Fast: Min=12 (15 ms), Max=28 (35 ms), diff=20 ms, latency=0, ST=5 s
        skaiwalk_ble_app_update_conn_param(SkaiWatchSys.watch_conn_id, 12, 28,
                                           0, 500);
        break;
    case BLE_PERF_MEDIUM:
        /* Medium profile (screen-on idle): responsive but not aggressive. TX
           stays TPC-managed like SLOW — with the display on, the panel (not
           the radio) dominates power, so a tighter interval is effectively
           free while killing SLOW's ~1.2 s latency. */
        blebredr_rf_power_set(0, TPC_TIER_DBM[g_tpc_tier]);
        // Medium: Min=24 (30 ms), Max=40 (50 ms), diff=20 ms (Apple-compliant),
        //   latency=2, effective wake ~150 ms, ST=400 (4 s).
        // ST > (latency+1) * max_intv * 2 = 3 * 50ms * 2 = 300ms < 4000ms ✓
        skaiwalk_ble_app_update_conn_param(SkaiWatchSys.watch_conn_id, 24, 40,
                                           2, 400);
        break;
    case BLE_PERF_SLOW:
    default:
        /* Slow profile (screen-off idle): return TX to whichever tier TPC
           currently prefers (0 dBm if signal is good, +3 / +10 if it has been
           ramping up). Without this we'd always drop to 0 dBm on exit from
           fast, undoing TPC's escalation. */
        blebredr_rf_power_set(0, TPC_TIER_DBM[g_tpc_tier]);
        // Slow (idle): Min=80 (100 ms), Max=96 (120 ms), latency=9,
        //   effective wake ~1.2 s when idle, ST=400 (4 s).
        // Phone can still wake us within 120 ms when it has data to send.
        // ST > (latency+1) * max_intv * 2 = 10 * 120ms * 2 = 2400ms < 4000ms ✓
        skaiwalk_ble_app_update_conn_param(SkaiWatchSys.watch_conn_id, 80, 96,
                                           9, 400);
        break;
    }
    /* PHY follows the tier: 2M for the active bulk tiers (FAST / ULTRA), 1M for
       the idle tiers (SLOW / MEDIUM) to recover ~3 dB margin. Deduped in the
       helper — no LL_PHY_REQ when the PHY already matches. */
    ble_app_set_phy(SkaiWatchSys.watch_conn_id, level >= BLE_PERF_FAST);
}

/* Bounded retry on TX-queue saturation. The original implementation looped
   forever with 50 ms sleeps when sibles_write_value returned 0, which under
   silent OTA can wedge the caller — and through the shared _tx_mutex, every
   other commu_send_* caller — for tens of seconds while OTA progress acks
   and regular notifications all compete for the same BLE controller credits.
   1 s total wait is enough to ride out a normal congestion burst at MTU 247;
   beyond that, surface the failure to the caller and let them decide. */
#define BLE_NOTIFY_MAX_RETRIES        20
#define BLE_NOTIFY_RETRY_INTERVAL_MS  50
uint16_t skaiwalk_ble_app_notify(uint8_t *p_data, uint16_t data_length)
{
    if (!g_sifli_test_ble_test_hdl)
    {
        LOG_E("no service");
        return 0;
    }

    sibles_value_t value;
    value.hdl = g_sifli_test_ble_test_hdl;
    value.idx = BLE_APP_RX_VALUE;
    value.len = data_length;
    value.value = p_data;

    int ret = sibles_write_value(phone_device_idx, &value);
    if (ret == value.len)
    {
        s_phone_tx_bytes += ret;
        return ret;
    }

    for (int attempt = 0; attempt < BLE_NOTIFY_MAX_RETRIES; attempt++)
    {
        rt_thread_mdelay(BLE_NOTIFY_RETRY_INTERVAL_MS);
        ret = sibles_write_value(phone_device_idx, &value);
        if (ret == value.len)
        {
            s_phone_tx_bytes += ret;
            LOG_D("send retry success after %d attempts", attempt + 1);
            return ret;
        }
    }
    LOG_W("ble notify dropped after %d retries (%d ms), len=%u",
          BLE_NOTIFY_MAX_RETRIES,
          BLE_NOTIFY_MAX_RETRIES * BLE_NOTIFY_RETRY_INTERVAL_MS,
          data_length);
    return 0;
}
/********************** End of Skaiwalk BLE Application
 * *********************************/
/********************** Start of Skaiwalk BLE Audio Application
 * *********************************/
#define AUDIOPROFILE_SERVICE_UUID                                              \
    {0xF0, 0x00, 0xB0, 0x00, 0x04, 0x51, 0x40, 0x00,                           \
     0xB0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}
#define AUDIOPROFILE_START_UUID                                                \
    {0xF0, 0x00, 0xB0, 0x01, 0x04, 0x51, 0x40, 0x00,                           \
     0xB0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}
#define AUDIOPROFILE_AUDIO_UUID                                                \
    {0xF0, 0x00, 0xB0, 0x02, 0x04, 0x51, 0x40, 0x00,                           \
     0xB0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}

enum audio_profile_att_list
{
    AUDIOPROFILE_SVC,
    AUDIOPROFILE_START_CHAR,
    AUDIOPROFILE_START_VAL,
    AUDIOPROFILE_START_CCCD,
    AUDIOPROFILE_AUDIO_CHAR,
    AUDIOPROFILE_AUDIO_VAL,
    AUDIOPROFILE_AUDIO_CCCD,
    AUDIOPROFILE_ATT_NB
};

struct attm_desc_128 audio_profile_att_db[] = {
    [AUDIOPROFILE_SVC] = {SERIAL_UUID_16(ATT_DECL_PRIMARY_SERVICE),
                          PERM(RD, ENABLE), 0, 0},
    [AUDIOPROFILE_START_CHAR] = {SERIAL_UUID_16(ATT_DECL_CHARACTERISTIC),
                                 PERM(RD, ENABLE), 0, 0},
    [AUDIOPROFILE_START_VAL] = {AUDIOPROFILE_START_UUID,
                                PERM(RD, ENABLE) | PERM(NTF, ENABLE),
                                PERM(UUID_LEN, UUID_128) | PERM(RI, ENABLE), 1},
    [AUDIOPROFILE_START_CCCD] = {SERIAL_UUID_16(ATT_DESC_CLIENT_CHAR_CFG),
                                 PERM(RD, ENABLE) | PERM(WRITE_REQ, ENABLE),
                                 PERM(RI, ENABLE), 2},
    [AUDIOPROFILE_AUDIO_CHAR] = {SERIAL_UUID_16(ATT_DECL_CHARACTERISTIC),
                                 PERM(RD, ENABLE), 0, 0},
    [AUDIOPROFILE_AUDIO_VAL] = {AUDIOPROFILE_AUDIO_UUID,
                                PERM(RD, ENABLE) | PERM(NTF, ENABLE),
                                PERM(UUID_LEN, UUID_128) | PERM(RI, ENABLE),
                                512},
    [AUDIOPROFILE_AUDIO_CCCD] = {SERIAL_UUID_16(ATT_DESC_CLIENT_CHAR_CFG),
                                 PERM(RD, ENABLE) | PERM(WRITE_REQ, ENABLE),
                                 PERM(RI, ENABLE), 2},
};

static uint8_t g_audio_profile_svc[ATT_UUID_128_LEN] =
    AUDIOPROFILE_SERVICE_UUID;
static sibles_hdl g_audio_profile_hdl;

static uint8_t *audio_profile_get_cbk(uint8_t conn_idx, uint8_t idx,
                                      uint16_t *len)
{
    LOG_D("audio_profile_get_cbk %d", idx);
    *len = 0;
    return NULL;
}

static uint8_t audio_profile_set_cbk(uint8_t conn_idx, sibles_set_cbk_t *para)
{
    app_env_t *env = ble_app_get_env();
    switch (para->idx)
    {
    case AUDIOPROFILE_START_CCCD:
    {
        LOG_I("AUDIOPROFILE_START_CCCD %d", *(para->value));
    }
    break;
    case AUDIOPROFILE_AUDIO_CCCD:
    {
        LOG_I("AUDIOPROFILE_CCCD %d", *(para->value));
        env->data.is_audio_subscribed = *(para->value);
    }
    break;
    default:
        break;
    }
    return 0;
}

static void audio_profile_service_init()
{
    sibles_register_svc_128_t svc;

    svc.att_db = (struct attm_desc_128 *)&audio_profile_att_db;
    svc.num_entry = AUDIOPROFILE_ATT_NB;
    svc.sec_lvl = PERM(SVC_AUTH, SEC_CON) | PERM(SVC_UUID_LEN, UUID_128) |
                  PERM(SVC_MI, DISABLE);
    svc.uuid = g_audio_profile_svc;
    g_audio_profile_hdl = sibles_register_svc_128(&svc);
    if (g_audio_profile_hdl)
    {
        sibles_register_cbk(g_audio_profile_hdl, audio_profile_get_cbk,
                            audio_profile_set_cbk);
    }
}

int audio_profile_send_voice_data(uint8_t *voice_data, uint16_t voice_data_len)
{
    if (g_audio_profile_hdl)
    {
        if (ble_app_get_env()->data.is_audio_subscribed == 0)
        {
            return 0;
        }
        // ADR-0008: single primary BLE link — audio always targets the primary
        // phone's connection. (Multi-device active-target lived in the removed
        // ble_device_manager; other devices are relayed by the primary, not
        // directly connected to the watch.)
        uint8_t target_conn_idx = phone_device_idx;
        sibles_value_t value;
        value.hdl = g_audio_profile_hdl;
        value.idx = AUDIOPROFILE_AUDIO_VAL;
        value.len = voice_data_len;
        value.value = voice_data;
        int ret = sibles_write_value(target_conn_idx, &value);
        if (ret > 0)
            s_phone_tx_bytes += ret;
        return ret;
    }
    LOG_E("no service");
    return 0;
}
/********************** End of Skaiwalk BLE Audio Application
 * *********************************/

void le_disconnect(uint8_t conn_idx)
{
    ble_gap_disconnect_t disconn;
    disconn.conn_idx = conn_idx;
    disconn.reason = 0x13;
    ble_gap_disconnect(&disconn);
}

/* Enable advertise via advertising service. */
#if ENABLE_BG_ADV
static uint8_t ble_app_background_advertising_event(uint8_t event,
                                                    void *context, void *data)
{
    switch (event)
    {
    case SIBLES_ADV_EVT_ADV_STARTED:
    {
        sibles_adv_evt_startted_t *evt = (sibles_adv_evt_startted_t *)data;
        LOG_I("Broadcast ADV start resutl %d, mode %d\r", evt->status,
              evt->adv_mode);
        break;
    }
    case SIBLES_ADV_EVT_ADV_STOPPED:
    {
        sibles_adv_evt_stopped_t *evt = (sibles_adv_evt_stopped_t *)data;
        LOG_I("Broadcast ADV stopped reason %d, mode %d\r", evt->reason,
              evt->adv_mode);
        break;
    }
    default:
        break;
    }
    return 0;
}

static void ble_app_bg_advertising_start(void)
{
    sibles_advertising_para_t para = {0};
    uint8_t ret;

    char local_name[] = "Skaiwalk Air";
    uint8_t manu_additnal_data[] = {0x20, 0xC4, 0x00, 0x91};
    uint16_t manu_company_id = 0x01;

    para.own_addr_type = GAPM_GEN_NON_RSLV_ADDR;
    para.config.adv_mode = SIBLES_ADV_BROADCAST_MODE;
    /* Keep advertising till disable it or connected. */
    para.config.mode_config.broadcast_config.duration = 0x0;
    para.config.mode_config.broadcast_config.interval = 0x140; // 140
    para.config.max_tx_pwr = 0x7F;
    /* Advertising will re-start after disconnected. */
    para.config.is_auto_restart = 1;
    /* Scan rsp data is same as advertising data. */
    para.config.is_rsp_data_duplicate = 1;

    /* Prepare name filed .*/
    para.adv_data.completed_name =
        rt_malloc(rt_strlen(local_name) + sizeof(sibles_adv_type_name_t));
    para.adv_data.completed_name->name_len = rt_strlen(local_name);
    rt_memcpy(para.adv_data.completed_name->name, local_name,
              para.adv_data.completed_name->name_len);

    /* Prepare manufacturer filed .*/
    para.adv_data.manufacturer_data =
        rt_malloc(sizeof(sibles_adv_type_manufacturer_data_t) +
                  sizeof(manu_additnal_data));
    para.adv_data.manufacturer_data->company_id = manu_company_id;
    para.adv_data.manufacturer_data->data_len = sizeof(manu_additnal_data);
    rt_memcpy(para.adv_data.manufacturer_data->additional_data,
              manu_additnal_data, sizeof(manu_additnal_data));

    para.evt_handler = ble_app_background_advertising_event;

    ret = sibles_advertising_init(g_app_advertising_bg_context, &para);
    if (ret == SIBLES_ADV_NO_ERR)
    {
        sibles_advertising_start(g_app_advertising_bg_context);
    }

    rt_free(para.adv_data.completed_name);
    rt_free(para.adv_data.manufacturer_data);
}
#endif

#define NVDS_PATTERN 0x4E564453
#if defined(SOC_SF32LB58X)
    #define NVDS_BUFF_START 0x204FFD00
    #define NVDS_BUFF_SIZE 512
#elif defined(SOC_SF32LB56X)
    #define NVDS_BUFF_START 0x2041FD00
    #define NVDS_BUFF_SIZE 512
#elif defined(SOC_SF32LB52X)
    #define NVDS_BUFF_START 0x2040FE00
    #define NVDS_BUFF_SIZE 512
#else
    #define NVDS_BUFF_START 0
    #define NVDS_BUFF_SIZE 0
#endif

typedef struct
{
    uint32_t pattern;
    uint16_t used_mem;
    uint16_t writting;
} skaiwalk_nvds_mem_init_t;


bool get_bluetooth_broadcasting_status(void)
{
    return bluetooth_broadcasting_status;
}
void ble_app_advertising_start(bool mouse_mode, bool pairing_mode);

static lv_timer_t *main_phone_check_timer = NULL;

void ble_dev_mgr_stop_main_phone_check_timer(void);
static void
check_main_phone_counterpart_connection_timer_callback(lv_timer_t *timer)
{
    if (bluetooth_broadcasting_status)
    {
        // Advertising not started yet, skip check
        // LOG_I("Advertising in progress, skipping main phone check");
        return;
    }
    /* ADR-0008: single primary link — "connected" is just the GAP connection
       state; no device-manager DB lookup. */
    if (SkaiWatchSys.gap_conn_state != GAP_CONN_STATE_CONNECTED)
    {
        LOG_I(
            "Main phone counterpart not connected, restarting advertising...");
        ble_app_advertising_start(false, false);
    }
    else
    {
        ble_dev_mgr_stop_main_phone_check_timer();
    }
}

void ble_dev_mgr_start_main_phone_check_timer(uint32_t interval_ms)
{
    // Stop existing timer if any
    if (main_phone_check_timer)
    {
        lv_timer_del(main_phone_check_timer);
        main_phone_check_timer = NULL;
    }
    // LOG_D("Starting main phone counterpart check timer, interval: %d ms",
    //       interval_ms);
    main_phone_check_timer =
        lv_timer_create(check_main_phone_counterpart_connection_timer_callback,
                        interval_ms, NULL);
}

void ble_dev_mgr_stop_main_phone_check_timer(void)
{
    if (main_phone_check_timer)
    {
        lv_timer_del(main_phone_check_timer);
        main_phone_check_timer = NULL;
    }
}

/* SOFT one-shot rt_timer callback. Advances the tier;
   for FAST->MID it re-arms itself for the MID->SLOW phase, at SLOW it just
   stops (one-shot). No delete/pause of itself → no use-after-free. */
static void adv_backoff_timer_cb(void *param)
{
    (void)param;
    rt_enter_critical();
    if (s_pc_pairing)
    {
        rt_tick_t now = rt_tick_get();
        if ((rt_int32_t)(s_pc_pair_deadline - now) > 0)
        {
            /* Still pairing (some other request re-armed the 10 s window): wait
               out the rest of the pairing window at FAST. */
            rt_tick_t left = s_pc_pair_deadline - now;
            rt_timer_control(adv_backoff_timer, RT_TIMER_CTRL_SET_TIME, &left);
            rt_timer_start(adv_backoff_timer);
            rt_exit_critical();
            return;
        }
        s_pc_pairing = false;
        LOG_I("pc pairing window over: advertising backs off");
    }
    if (!adv_link_slot_free())
    {
        rt_exit_critical();
        return;
    }

    if (s_adv_tier == 0)
    {
        /* FAST -> MID, then re-arm the one-shot for the MID->SLOW transition. */
        s_adv_tier = 1;
        s_adv_interval = s_adv_mid;
        LOG_I("adv backoff -> MID (0x%x, %u ms)", s_adv_interval,
              (unsigned)(s_adv_interval * 5 / 8));
        uint32_t mid_phase =
            (s_adv_mid_total_ms > s_adv_fast_window_ms)
                ? (s_adv_mid_total_ms - s_adv_fast_window_ms)
                : 1000UL;
        rt_tick_t ticks = rt_tick_from_millisecond(mid_phase);
        rt_timer_control(adv_backoff_timer, RT_TIMER_CTRL_SET_TIME, &ticks);
        rt_timer_start(adv_backoff_timer);
    }
    else
    {
        /* MID -> SLOW (final tier); one-shot stays stopped until re-arm. */
        s_adv_tier = 2;
        s_adv_interval = s_adv_slow;
        LOG_I("adv backoff -> SLOW (0x%x, %u ms)", s_adv_interval,
              (unsigned)(s_adv_interval * 5 / 8));
    }
    ble_app_advertising_start(false, false);
    rt_exit_critical();
}

/* Create the backoff timer ONCE, at a single-threaded point (BLE power-on),
   so adv_backoff_start — which can be called from the BLE host thread, the
   ble_app thread, the LVGL thread and the soft-timer thread — never races on a
   lazy check-then-create (which could double-create + leak). */
static void adv_backoff_init(void)
{
    if (adv_backoff_timer != RT_NULL)
        return;
    adv_backoff_timer = rt_timer_create(
        "advbk", adv_backoff_timer_cb, RT_NULL,
        rt_tick_from_millisecond(s_adv_fast_window_ms),
        RT_TIMER_FLAG_ONE_SHOT | RT_TIMER_FLAG_SOFT_TIMER);
}

/* (Re)arm the backoff at FAST. Safe from any context — rt_timer stop/control/
   start are kernel-safe. Does NOT create (see adv_backoff_init); a NULL handle
   (pre-power-on) is a no-op. Re-armed via stop + SET_TIME + start. */
static void adv_backoff_start(void)
{
    s_adv_tier = 0;
    s_adv_interval = ADV_INTERVAL_FAST;
    if (adv_backoff_timer == RT_NULL)
        return;

    rt_tick_t ticks = rt_tick_from_millisecond(s_adv_fast_window_ms);
    rt_timer_stop(adv_backoff_timer);
    rt_timer_control(adv_backoff_timer, RT_TIMER_CTRL_SET_TIME, &ticks);
    rt_timer_start(adv_backoff_timer);
}

static void adv_backoff_stop(void)
{
    if (adv_backoff_timer != RT_NULL)
        rt_timer_stop(adv_backoff_timer);
    s_adv_tier = 0;
}

/* ---- MSH command: live tuning + observability for the adv backoff ---- */
#if defined(RT_USING_FINSH) && !kReleaseMode
#include <finsh.h>
#include <stdlib.h>

static void adv_backoff(int argc, char **argv)
{
    if (argc < 2)
    {
        rt_kprintf("adv_backoff <cmd>  (3-tier: FAST 200ms -> MID -> SLOW)\n");
        rt_kprintf("  state        - print current backoff state\n");
        rt_kprintf("  mid <ms>     - set MID adv interval (ms, 20..8192)\n");
        rt_kprintf("  slow <ms>    - set SLOW adv interval (ms, 20..8192)\n");
        rt_kprintf("  window <s>   - FAST->MID window (1..120 s)\n");
        rt_kprintf("  long <s>     - total elapsed for MID->SLOW (5..3600 s)\n");
        rt_kprintf("  now          - jump to SLOW immediately (test)\n");
        return;
    }

    if (rt_strcmp(argv[1], "state") == 0)
    {
        rt_kprintf("=== adv backoff ===\n");
        rt_kprintf("adv interval   : 0x%x (%u units, %u ms)\n",
                   s_adv_interval, s_adv_interval,
                   (unsigned)(s_adv_interval * 5 / 8));
        rt_kprintf("gap conn state : %s\n",
                   SkaiWatchSys.gap_conn_state == GAP_CONN_STATE_CONNECTED
                       ? "CONNECTED"
                       : "DISCONNECTED");
        rt_kprintf("backoff timer  : %s\n",
                   (adv_backoff_timer != RT_NULL &&
                    (adv_backoff_timer->parent.flag & RT_TIMER_FLAG_ACTIVATED))
                       ? "running"
                       : "stopped");
        rt_kprintf("tier           : %u (0=FAST 1=MID 2=SLOW)\n", s_adv_tier);
        rt_kprintf("mid interval   : 0x%x (%u ms)\n", s_adv_mid,
                   (unsigned)(s_adv_mid * 5 / 8));
        rt_kprintf("slow interval  : 0x%x (%u ms)\n", s_adv_slow,
                   (unsigned)(s_adv_slow * 5 / 8));
        rt_kprintf("fast window    : %u ms\n", (unsigned)s_adv_fast_window_ms);
        rt_kprintf("mid->slow at   : %u ms total\n",
                   (unsigned)s_adv_mid_total_ms);
    }
    else if (rt_strcmp(argv[1], "mid") == 0)
    {
        if (argc < 3)
        {
            rt_kprintf("usage: adv_backoff mid <ms>\n");
            return;
        }
        uint32_t units = (uint32_t)atoi(argv[2]) * 8 / 5;
        if (units < 0x20)
            units = 0x20;
        if (units > 0x4000)
            units = 0x4000;
        s_adv_mid = (uint16_t)units;
        rt_kprintf("mid interval -> 0x%x (%u ms)\n", s_adv_mid,
                   (unsigned)(s_adv_mid * 5 / 8));
    }
    else if (rt_strcmp(argv[1], "long") == 0)
    {
        if (argc < 3)
        {
            rt_kprintf("usage: adv_backoff long <s>\n");
            return;
        }
        int s = atoi(argv[2]);
        if (s < 5)
            s = 5;
        if (s > 3600)
            s = 3600;
        s_adv_mid_total_ms = (uint32_t)s * 1000u;
        rt_kprintf("mid->slow at -> %u ms total\n",
                   (unsigned)s_adv_mid_total_ms);
    }
    else if (rt_strcmp(argv[1], "slow") == 0)
    {
        if (argc < 3)
        {
            rt_kprintf("usage: adv_backoff slow <ms>\n");
            return;
        }
        /* ms -> units (0.625ms): ms * 8 / 5, bounded 0x20..0x4000 */
        uint32_t units = (uint32_t)atoi(argv[2]) * 8 / 5;
        if (units < 0x20)
            units = 0x20;
        if (units > 0x4000)
            units = 0x4000;
        s_adv_slow = (uint16_t)units;
        rt_kprintf("slow interval -> 0x%x (%u ms)\n", s_adv_slow,
                   (unsigned)(s_adv_slow * 5 / 8));
    }
    else if (rt_strcmp(argv[1], "window") == 0)
    {
        if (argc < 3)
        {
            rt_kprintf("usage: adv_backoff window <s>\n");
            return;
        }
        int s = atoi(argv[2]);
        if (s < 1)
            s = 1;
        if (s > 120)
            s = 120;
        s_adv_fast_window_ms = (uint32_t)s * 1000u;
        rt_kprintf("fast window -> %u ms\n", (unsigned)s_adv_fast_window_ms);
    }
    else if (rt_strcmp(argv[1], "now") == 0)
    {
        s_adv_tier = 2;
        s_adv_interval = s_adv_slow;
        if (adv_backoff_timer != RT_NULL)
            rt_timer_stop(adv_backoff_timer);
        rt_kprintf("adv backoff -> slow (0x%x) now\n", s_adv_interval);
        ble_app_advertising_start(false, false);
    }
    else
    {
        rt_kprintf("unknown cmd '%s'\n", argv[1]);
    }
}
MSH_CMD_EXPORT(adv_backoff, BLE advertising interval backoff control);

#endif /* RT_USING_FINSH && !kReleaseMode */

static void ble_app_wake_adv_worker(void)
{
    rt_enter_critical();
    if (adv_request_pending && !adv_worker_queued)
        adv_worker_queued =
            rt_mb_send(g_app_env.mb_handle, BLE_APP_ADV_REQUEST) == RT_EOK;
    rt_exit_critical();
}

static uint8_t ble_app_advertising_event(uint8_t event, void *context,
                                         void *data)
{
    app_env_t *env = ble_app_get_env();

    switch (event)
    {
    case SIBLES_ADV_EVT_ADV_STARTED:
    {
        sibles_adv_evt_startted_t *evt = (sibles_adv_evt_startted_t *)data;
#if ENABLE_BG_ADV
        if (evt->status == HL_ERR_NO_ERROR && !env->is_bg_adv_on)
        {
            env->is_bg_adv_on = 1;
            ble_app_bg_advertising_start();
        }
#endif
        bluetooth_broadcasting_status = evt->status == HL_ERR_NO_ERROR;
        if (bluetooth_broadcasting_status && !adv_link_slot_free())
            sibles_advertising_stop(g_app_advertising_context);
        if (!is_sleep_mode())
        {
            refresh_ble_mode_btn();
        }
        LOG_I("ADV start resutl %d, mode %d\r", evt->status, evt->adv_mode);
        break;
    }
    case SIBLES_ADV_EVT_ADV_STOPPED:
    {
        sibles_adv_evt_stopped_t *evt = (sibles_adv_evt_stopped_t *)data;
        bluetooth_broadcasting_status = false;
        if (!is_sleep_mode())
        {
            refresh_ble_mode_btn();
        }
        LOG_I("ADV stopped reason %d, mode %d\r", evt->reason, evt->adv_mode);
        break;
    }
    case SIBLES_ADV_EVT_ADV_DELETED:
        adv_delete_pending = false;
        break;
    default:
        break;
    }
    ble_app_wake_adv_worker();
    return 0;
}

uint8_t sibles_advertising_disc_mode_get()
{
    return GAPM_ADV_MODE_GEN_DISC;
}

#define USING_ADV_MANUFACTURER_DATA 1

#define DEFAULT_LOCAL_NAME "Skaiwalk Air"
#define GAP_GATT_APPEARANCE_HUMAN_INTERFACE_DEVICE 192
#define GAP_GATT_APPEARANCE_MOUSE 962
#define ENABLE_ADV_SERVICE_UUID 1
void ble_app_advertising_start(bool mouse_mode, bool pairing_mode)
{
    rt_enter_critical();
    if (g_app_env.is_power_on && adv_link_slot_free())
    {
        if (mouse_mode || pairing_mode)
            adv_backoff_start();
        adv_mouse_mode |= mouse_mode;
        adv_request_pending = true;
        ble_app_wake_adv_worker();
    }
    rt_exit_critical();
}

/* Only this worker rebuilds the activity. If a controller operation is
   outstanding, its completion wakes the worker to check the link again. */
static void ble_app_apply_adv_request(void)
{
    rt_enter_critical();
    adv_worker_queued = false;
    if (!adv_request_pending || adv_delete_pending || !adv_link_slot_free())
    {
        rt_exit_critical();
        return;
    }

    uint8_t state = g_app_advertising_context->state;
    if (state != SIBLES_ADV_STATE_IDLE)
    {
        if (state == SIBLES_ADV_STATE_READY)
            adv_delete_pending = true;
        rt_exit_critical();
        if (state == SIBLES_ADV_STATE_STARTED)
            sibles_advertising_stop(g_app_advertising_context);
        else if (state == SIBLES_ADV_STATE_READY)
            sibles_advertising_delete(g_app_advertising_context);
        return;
    }

    bool mouse_mode = adv_mouse_mode || s_pc_pairing;
    uint16_t adv_intv = s_pc_pairing ? ADV_INTERVAL_FAST : s_adv_interval;
    adv_request_pending = false;
    adv_mouse_mode = false;
    rt_exit_critical();

    sibles_advertising_para_t para = {0};
    // Local name
    // char local_name[] = DEFAULT_LOCAL_NAME;
    char local_name[32] = {0};

#if USING_ADV_MANUFACTURER_DATA
    /* Manufacturer Specific Data — carries this watch's 6 BLE MAC bytes so iOS
       (which never exposes a peripheral's MAC) can match the QR-encoded id when
       scanning to pair. forward addr[0..5] order, same bytes the QR id is built
       from in app_qrcode.c; iOS matches in any order. Pure additive AD field:
       name / service / MAC are untouched, so Android pairing is unaffected.
       Spec: watch-ble-advertising-id-spec.md 方案 A. */
    bd_addr_t adv_mac = {0};
    ble_get_public_address(&adv_mac);
    uint8_t manu_additnal_data[6];
    memcpy(manu_additnal_data, adv_mac.addr, sizeof(adv_mac.addr));
    uint16_t manu_company_id = 0x01;
#endif
    /* Fixed device name, no MAC suffix — unified to "Skaiwalk Air". */
    memcpy(local_name, DEFAULT_LOCAL_NAME, sizeof(DEFAULT_LOCAL_NAME));

    // Set name to ble service
    ble_gap_dev_name_t *dev_name =
        malloc(sizeof(ble_gap_dev_name_t) + sizeof(local_name));
    dev_name->len = sizeof(local_name);
    memcpy(dev_name->name, local_name, dev_name->len);
    ble_gap_set_dev_name(dev_name);
    free(dev_name);

    // Set advertising address as static
    para.own_addr_type = GAPM_STATIC_ADDR;

    ble_gap_addr_t bonded_addr;
    ble_app_get_bonded_device_addr(&bonded_addr);

    para.config.adv_mode = SIBLES_ADV_CONNECT_MODE;
    para.config.mode_config.conn_config.duration = 0x0;
    para.config.mode_config.conn_config.interval = adv_intv;
    para.config.max_tx_pwr = 0x7F;
    /* Disconnects request FAST advertising through the same worker. */
    para.config.is_auto_restart = 0;
    // adv data and rsp data use same data
    // para.config.is_rsp_data_duplicate = 1;

    /* Prepare name field — placed in scan-response data (not the 31-byte adv
     * packet, which carries flags/appearance/service UUID). */
    para.rsp_data.completed_name =
        rt_malloc(rt_strlen(local_name) + sizeof(sibles_adv_type_name_t));
    para.rsp_data.completed_name->name_len = rt_strlen(local_name);
    rt_memcpy(para.rsp_data.completed_name->name, local_name,
              para.rsp_data.completed_name->name_len);
#ifdef GAP_GATT_APPEARANCE_HUMAN_INTERFACE_DEVICE
    /* Prepare Appearance data filed .*/
    {
        uint16_t appearance;
        if (mouse_mode)
        {
            appearance = GAP_GATT_APPEARANCE_MOUSE;
        }
        else
        {
            appearance = GAP_GATT_APPEARANCE_HUMAN_INTERFACE_DEVICE;
        }
        LOG_D("Appearance: %d", appearance);
        para.adv_data.appearance = rt_malloc(sizeof(uint16_t));
        if (para.adv_data.appearance != NULL)
        {
            memcpy(para.adv_data.appearance, &appearance, sizeof(uint16_t));
        }
    }
#endif

#if ENABLE_ADV_SERVICE_UUID
    /* Prepare service data filed .*/
    {
        uint8_t uuid_count = 1;
        sibles_adv_uuid_t adv_uuid = {0};
        para.adv_data.completed_uuid = rt_malloc(
            sizeof(sibles_adv_type_srv_uuid_t) + sizeof(adv_uuid) * uuid_count);
        para.adv_data.completed_uuid->count = uuid_count;

        // HID service
        uint16_t uuid_hid = ATT_SVC_HID;
        // set ATT_SVC_HID to uuid_hids.uuid.uuid_16;
        adv_uuid.uuid_len = 2;
        memcpy(adv_uuid.uuid.uuid_16, &uuid_hid, adv_uuid.uuid_len);
        rt_memcpy(para.adv_data.completed_uuid->uuid_list, &adv_uuid,
                  sizeof(adv_uuid));
    }
#endif

#if USING_ADV_MANUFACTURER_DATA
    para.adv_data.manufacturer_data =
        rt_malloc(sizeof(sibles_adv_type_manufacturer_data_t) +
                  sizeof(manu_additnal_data));
    para.adv_data.manufacturer_data->company_id = manu_company_id;
    para.adv_data.manufacturer_data->data_len = sizeof(manu_additnal_data);
    rt_memcpy(para.adv_data.manufacturer_data->additional_data,
              manu_additnal_data, sizeof(manu_additnal_data));
#endif
    para.evt_handler = ble_app_advertising_event;

    if (adv_link_slot_free() &&
        sibles_advertising_init(g_app_advertising_context, &para) == SIBLES_ADV_NO_ERR)
        sibles_advertising_start(g_app_advertising_context);

    /* Name was allocated into rsp_data (scan-response), not adv_data — free the
       block we actually malloc'd or it leaks on every advertising restart. */
    rt_free(para.rsp_data.completed_name);
#if ENABLE_ADV_SERVICE_UUID
    rt_free(para.adv_data.completed_uuid);
#endif

#if USING_ADV_MANUFACTURER_DATA
    rt_free(para.adv_data.manufacturer_data);
#endif

#ifdef GAP_GATT_APPEARANCE_HUMAN_INTERFACE_DEVICE
    rt_free(para.adv_data.appearance);
#endif
}

static uint8_t g_bass_app_bas_lvl = 100;
uint8_t bass_app_callback(uint8_t conn_idx, uint8_t event)
{
    uint8_t ret = 0;
    switch (event)
    {
    case BLE_BASS_GET_BATTERY_LVL:
    {
        ret = g_bass_app_bas_lvl;
        break;
    }
    default:
        break;
    }
    LOG_I("bass callback type %d, ret %d\r", event, ret);
    return ret;
}

int get_ble_provisioning_info(uint8_t mac[6], uint8_t device_identity[6],
                              uint8_t *advertising)
{
    bd_addr_t current_addr = {0};
    bd_addr_t identity = {0};
    int ret;

    if (mac == RT_NULL || device_identity == RT_NULL ||
        advertising == RT_NULL)
    {
        return -1;
    }

    ret = bt_mac_addr_generate_via_uid(&identity);
    if (ret != 0)
    {
        return ret;
    }
    ret = ble_get_public_address(&current_addr);
    if (ret != 0)
    {
        return -10 - ret;
    }

    memcpy(mac, current_addr.addr, sizeof(current_addr.addr));
    memcpy(device_identity, identity.addr, sizeof(identity.addr));
    *advertising = get_bluetooth_broadcasting_status() ? 1 : 0;
    return 0;
}

int provision_random_public_address(uint8_t mac[6],
                                    uint8_t device_identity[6])
{
    bd_addr_t random_addr = {0};
    bd_addr_t identity = {0};
    int ret;

    if (mac == RT_NULL || device_identity == RT_NULL)
    {
        return -1;
    }
    ret = bt_mac_addr_generate_via_uid(&identity);
    if (ret != 0)
    {
        return ret;
    }
    ret = bt_mac_addr_generate_rand_addr_via_uid(&random_addr);
    if (ret != 0)
    {
        return ret;
    }

    /* This stack advertises with GAPM_STATIC_ADDR.  A static random BLE
     * address must have the two most-significant bits set.  bd_addr_t stores
     * the least-significant byte at index 0. */
    random_addr.addr[5] =
        (uint8_t)((random_addr.addr[5] & 0x3FU) | 0xC0U);

    ret = ble_nvds_update_address(&random_addr, BLE_UPDATE_ALWAYS, 1);
    if (ret != NVDS_OK)
    {
        return -100 - ret;
    }

    memcpy(mac, random_addr.addr, sizeof(random_addr.addr));
    memcpy(device_identity, identity.addr, sizeof(identity.addr));
    LOG_I("Provisioned BLE MAC: " MAC_FMT, MAC_ARG(random_addr.addr));
    return 0;
}

#ifdef RT_USING_FINSH
/* MSH:重新配一組 BLE public address(產測那條 SKAI_PROVISION 走 uart1,但 MSH 也在
   同一支 uart1 上,console 會先把輸入吃掉 —— 開發桌上唯一叫得動配號的入口就是這裡。
   跟開發者頁那顆按鈕呼叫的是同一支函式,配完會自己重開機套用。 */
static void skai_newmac(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    extern void generate_random_public_address(uint8_t device_id);
    generate_random_public_address(0);
}
MSH_CMD_EXPORT(skai_newmac, provision a new BLE public address and reboot);
#endif /* RT_USING_FINSH — 發布版沒有 console,這支就不編(否則是個沒人用的 static) */

void generate_random_public_address(uint8_t device_id)
{
    uint8_t mac[6] = {0};
    uint8_t identity[6] = {0};
    int ret;
    (void)device_id;

    ret = provision_random_public_address(mac, identity);
    if (ret == 0)
    {
        LOG_I("BLE MAC: " MAC_FMT, MAC_ARG(mac));
        LOG_I("Resetting system to apply new address...");
    }
    else
    {
        LOG_E("BLE MAC provisioning failed: %d", ret);
    }
}

#ifdef USING_BLE_SERIAL
uint8_t g_diss_conn_idx;
uint16_t g_th_total_cnt;
uint16_t g_th_interval;
uint16_t g_th_packet_size;
#endif
void ble_app_entry(void *param)
{
    app_env_t *env = ble_app_get_env();

    // Start advertising start timeout timer
    // start_ble_adv_start_timer();

    while (1)
    {
        uint32_t value;
        int ret;
        rt_mb_recv(env->mb_handle, (rt_uint32_t *)&value, RT_WAITING_FOREVER);
        if (value == BLE_POWER_ON_IND)
        {
            // Initialize device manager
            ble_dev_mgr_init();

            ble_hid_service_init(&env->hid_data);

            skaiwalk_ble_service_init();
            audio_profile_service_init();
#ifdef USING_BLE_SERIAL
            ble_serial_tran_init();
#endif
            ble_bass_init(bass_app_callback, g_bass_app_bas_lvl);
#ifdef APP_WATCH_LITE_OS
            /* 一定要最後註冊:GATT handle 依註冊順序配發。插在中間會讓後面的音訊/電量
               服務整段位移,手機沿用完整版快取的 handle 寫音訊 CCCD 被拒(status 3),
               Android app 的重試卡住寫入佇列,歌名/尋找手錶全送不到。放最後 = lite 的
               前段 handle 與完整版一致,service changed 只需宣告這一段。 */
            ble_pc_link_svc_init();
#endif

            adv_backoff_init();
            env->is_power_on = 1;
            env->conn_para.mtu = 23; /* Default value. */
            ble_app_advertising_start(false, false);
            /* Boot also backs off: FAST for quick connect to the bonded phone,
               then MID/SLOW if nothing connects (also covers an unbonded watch
               left idle — it won't advertise fast to nobody forever). */
            adv_backoff_start();
            ble_dev_mgr_start_main_phone_check_timer(5000);
        }
        else if (value == BLE_APP_ADV_REQUEST)
            ble_app_apply_adv_request();
#ifdef USING_BLE_SERIAL
        else if (value == 0xFF1F)
        {
            uint16_t total_count = g_th_total_cnt;
            LOG_I("receive throughput test!\r");
            uint8_t *array = rt_malloc(g_th_packet_size);
            while (total_count--)
            {
                ble_serial_tran_data_t rsp_header;
                rt_memset(array, (uint8_t)(total_count & 0xFF),
                          g_th_packet_size);
                rsp_header.handle = g_diss_conn_idx;
                rsp_header.cate_id = BLE_APP_CATEID;
                rsp_header.len = g_th_packet_size;
                rsp_header.data = array;
                ret = ble_serial_tran_send_data(&rsp_header);
                while (ret == 0)
                {
                    ret = ble_serial_tran_send_data(&rsp_header);
                }
                // LOG_E("Send failed");
                rt_thread_mdelay(g_th_interval);
            }
            rt_free(array);
        }
#endif
        /* Retry a wake that found the mailbox full, once a slot is free. */
        if (value != BLE_APP_ADV_REQUEST)
            ble_app_wake_adv_worker();
    }
}

#if defined(BSP_USING_SPI_NAND) && defined(RT_USING_DFS)
    #include "dfs_file.h"
    #include "dfs_posix.h"
    #include "drv_flash.h"
    #define NAND_MTD_NAME "root"
int mnt_init(void)
{
    /* Idempotent: middleware/lvgl/littlevgl2rtt.c also calls this from
       gui_lib_init() (INIT_COMPONENT) so the root FS is mounted before
       FreeType opens font files. The auto INIT_ENV invocation below is a
       safety fallback for cases where freetype isn't enabled. */
    static int mounted = 0;
    if (mounted)
        return RT_EOK;

    rt_kprintf("[mnt_init] enter, FS_REGION_START_ADDR=0x%08x size=0x%08x\n",
               FS_REGION_START_ADDR, FS_REGION_SIZE);
    register_nand_device(FS_REGION_START_ADDR & (0xFC000000),
                         FS_REGION_START_ADDR -
                             (FS_REGION_START_ADDR & (0xFC000000)),
                         FS_REGION_SIZE, NAND_MTD_NAME);
    rt_kprintf("[mnt_init] register_nand_device done, mounting...\n");
    if (dfs_mount(NAND_MTD_NAME, "/", "elm", 0, 0) == 0) // fs exist
    {
        rt_kprintf("mount fs on flash to root success\n");
        mounted = 1;
    }
    else
    {
        // auto mkfs, remove it if you want to mkfs manual
        rt_kprintf("mount fs on flash to root fail\n");
        if (dfs_mkfs("elm", NAND_MTD_NAME) == 0)
        {
            rt_kprintf("make elm fs on flash sucess, mount again\n");
            if (dfs_mount(NAND_MTD_NAME, "/", "elm", 0, 0) == 0)
            {
                rt_kprintf("mount fs on flash success\n");
                mounted = 1;
            }
            else
                rt_kprintf("mount to fs on flash fail\n");
        }
        else
            rt_kprintf("dfs_mkfs elm flash fail\n");
    }
    return RT_EOK;
}
INIT_ENV_EXPORT(mnt_init);
#endif

#ifdef BT_FINSH
/* Classic audio BT has its own name and EIR, separate from BLE advertising. */
static int audio_bt_name_event(uint16_t type, uint16_t event_id,
                               uint8_t *data, uint16_t data_len)
{
    (void)data;
    (void)data_len;
    if (type == BT_NOTIFY_COMMON && event_id == BT_NOTIFY_COMMON_BT_STACK_READY)
    {
        bt_interface_set_local_name(sizeof(DEFAULT_LOCAL_NAME) - 1,
                                     (void *)DEFAULT_LOCAL_NAME);
#ifdef APP_WATCH_LITE_OS
        /* lite OS 不用傳統藍牙:手機接聽/掛斷走 BLE(Android 經手機 App、iPhone 走
           ANCS),HFP 只有使用者自己在手機藍牙設定配過才用得到,App 不引導。它卻跟
           BLE 同名「Skaiwalk Air」可被搜尋,Windows「新增裝置」列成「音訊」排在
           滑鼠前面,點下去配成免持耳機 —— 電腦說已連線、手錶仍顯示「配對電腦」
           (founder 2026-12-08)。整個關掉:BR/EDR 不可搜尋也不可連線,只留 BLE。
           關閉狀態下 bt_cm 不會再自己打開 scan(它只在 BT_CM_OPENED 時恢復)。 */
        bt_interface_close_bt();
        LOG_I("lite OS: classic BT closed");
#endif
    }
    return 0;
}
#endif /* BT_FINSH */

int ble_app_init(void)
{
    rt_thread_t tid;
    app_env_t *env = ble_app_get_env();
    env->mb_handle = rt_mb_create("ble_app", 8, RT_IPC_FLAG_FIFO);
#ifdef BT_FINSH
    if (bt_interface_register_bt_event_notify_callback(audio_bt_name_event) !=
        BT_INTERFACE_STATUS_OK)
        LOG_W("Failed to register audio BT name callback");
#endif
    sifli_ble_enable();
    tid = rt_thread_create("ble_app", ble_app_entry, NULL, 4096, 15,
                           RT_THREAD_TICK_DEFAULT);
    rt_thread_startup(tid);
    return RT_EOK;
}
INIT_APP_EXPORT(ble_app_init);

/* lite OS:允許第二條連線(電腦)。開了就立刻補一次廣播(連線中 = 慢速)。 */
void ble_app_second_link_allow(bool on)
{
    s_second_link_allowed = on;
    if (on)
    {
        if (SkaiWatchSys.gap_conn_state == GAP_CONN_STATE_CONNECTED)
            s_adv_interval = s_adv_slow;
        ble_app_advertising_start(false, false);
    }
}

/* lite OS「配對電腦」:整段配對時間 FAST + 滑鼠外觀(見 s_pc_pairing),到期才 backoff。 */
void ble_app_pc_pairing_start(void)
{
    s_second_link_allowed = true;
    s_pc_pair_deadline = rt_tick_get() + rt_tick_from_millisecond(PC_PAIR_ADV_MS);
    s_pc_pairing = true;
    s_adv_interval = ADV_INTERVAL_FAST;
    ble_app_advertising_start(true, true);
}

/* 電腦已連上(配對自然結束):回到平常的廣播節奏。 */
void ble_app_pc_pairing_done(void)
{
    if (!s_pc_pairing)
        return;
    s_pc_pairing = false;
    adv_backoff_stop();
    if (SkaiWatchSys.gap_conn_state == GAP_CONN_STATE_CONNECTED)
        s_adv_interval = s_adv_slow;
    ble_app_advertising_start(false, false);
}

/* 「停止配對」:收掉快速廣播的 backoff,回到 lite 平常的狀態 —— 手機連著 = 慢速廣播
   (電腦的重連照樣進得來,只是新電腦不容易搜到);手機也沒連 = 一般重連廣播。 */
void ble_app_pc_pairing_stop(void)
{
    s_pc_pairing = false;
    adv_backoff_stop();
    if (SkaiWatchSys.gap_conn_state == GAP_CONN_STATE_CONNECTED)
        s_adv_interval = s_adv_slow;
    else
        adv_backoff_start();
    ble_app_advertising_start(false, false);
}

uint8_t peer_addr[6];
void set_main_phonepeer_addr(void)
{
    app_env_t *env = ble_app_get_env();
    /* 手機 = 送 login/bond 進來的那條,不是「最後連上的那條」(env->conn_idx):
       刷機重開後手機與電腦幾乎同時重連,電腦若晚一步連上,舊寫法會把電腦當成手機。 */
    uint8_t idx = s_custom_rx_conn;
    if (!ble_app_link_is_up(idx))
        idx = env->conn_idx;
    if (idx < 8 && ble_app_link_is_up(idx))
        rt_memcpy(peer_addr, s_link_addr[idx], 6);
    else
        rt_memcpy(peer_addr, env->conn_para.peer_addr.addr, 6);
    s_phone_addr_known = true;
    phone_device_idx = idx;
    /* The phone's link is only known here (login / bond), not at connect: after a
       reboot both peers reconnect before either logs in, so the connect handler's
       "phone_device_idx == conn" check never matched and watch_conn_id kept 0 —
       which in a lite dual link can be the COMPUTER. Every perf-level request then
       re-tuned the computer's HID link to the phone profiles (MEDIUM: 30-50 ms,
       latency 2 = the cursor lag, measured 2026-12-07). */
    if (idx < 8)
    {
        SkaiWatchSys.watch_conn_id = idx;
        SkaiWatchSys.conn_interval = s_link_intv[idx];
        SkaiWatchSys.conn_latency = s_link_lat[idx];
        /* Until now nothing tuned the phone's link: it sits on what the phone
           picked at reconnect (seen: 15 ms, latency 1). Two 15 ms links leave the
           computer's HID link every other radio slot (cursor updates ~30 ms), so
           put the phone on the profile it should be on (screen on = MEDIUM).
           Only while that has not reached this link yet (g_ble_perf_dirty: fresh
           link or skipped request) — login / bond messages repeat. */
        if (g_ble_perf_dirty)
            skaiwatch_ble_set_performance(g_ble_perf_level);
    }
    LOG_D("phone_device_idx: %d", phone_device_idx);
}

uint8_t get_main_phonepeer_conn_idx(void)
{
    return phone_device_idx;
}

int ble_app_event_handler(uint16_t event_id, uint8_t *data, uint16_t len,
                          uint32_t context)
{
    app_env_t *env = ble_app_get_env();
    switch (event_id)
    {
    case BLE_POWER_ON_IND:
    {
        if (env->mb_handle)
            rt_mb_send(env->mb_handle, BLE_POWER_ON_IND);
        break;
    }
    case BLE_GAP_CONNECTED_IND:
    {
        ble_gap_connect_ind_t *ind = (ble_gap_connect_ind_t *)data;
        if (ind->conn_idx < 8)
        {
            s_link_mask |= (uint8_t)(1u << ind->conn_idx);
            rt_memcpy(s_link_addr[ind->conn_idx], ind->peer_addr.addr, 6);
            s_link_intv[ind->conn_idx] = ind->con_interval;
            s_link_lat[ind->conn_idx] = ind->con_latency;
            s_link_intv_max[ind->conn_idx] = ind->con_interval;
            s_link_upd[ind->conn_idx] = 0;
            s_link_ptr_cnt[ind->conn_idx] = 0;
            s_link_ptr_tick[ind->conn_idx] = 0;
            s_link_mode[ind->conn_idx] = LINK_MODE_NONE;
        }
        env->conn_idx = ind->conn_idx;
        env->conn_para.conn_interval = ind->con_interval;
        env->conn_para.peer_addr_type = ind->peer_addr_type;
        env->conn_para.peer_addr = ind->peer_addr;
        skaiwalk_ble_gap_connected_ind(ind);
        if (ind->role == 0)
            LOG_E("Peripheral should be slave!!!");

        LOG_I("Peer device(" MAC_FMT ") connected",
              MAC_ARG(env->conn_para.peer_addr.addr));

        /* ADR-0008: the account device list is owned by the primary phone and
           streamed over SKAI_LINK into SkaiWatchSys.device_registry — the watch
           no longer keeps its own bonded-device table. Cache this peer as the
           directed-advertising target so a drop reconnects fast; device name and
           type now arrive over SKAI_LINK, so the GATT name reader is gone. */
        {
            ble_gap_addr_t target = {0};
            memcpy(target.addr.addr, env->conn_para.peer_addr.addr,
                   sizeof(target.addr.addr));
            target.addr_type = env->conn_para.peer_addr_type;
            ble_app_set_bonded_device_addr(&target);
        }

        break;
    }
    case BLE_GAP_UPDATE_CONN_PARAM_IND:
    {
        ble_gap_update_conn_param_ind_t *ind =
            (ble_gap_update_conn_param_ind_t *)data;
        env->conn_para.conn_interval = ind->con_interval;
        if (ind->conn_idx < 8)
        {
            /* Was never recorded: s_link_intv kept the connect-time value, so the
               pointer-params check and the Development page saw a stale interval. */
            uint8_t i = ind->conn_idx;
            LOG_W("conn %d params: interval %d -> %d (x1.25 ms), latency %d, to %d", i,
                  s_link_intv[i], ind->con_interval, ind->con_latency, ind->sup_to);
            s_link_intv[i] = ind->con_interval;
            s_link_lat[i] = ind->con_latency;
            if (ind->con_interval > s_link_intv_max[i])
                s_link_intv_max[i] = ind->con_interval;
            if (s_link_upd[i] < 0xFF)
                s_link_upd[i]++;
        }
        skaiwalk_ble_gap_update_conn_param_ind(ind);
        break;
    }
    case SIBLES_REMOTE_CONNECTED_IND:
    {
        // sibles_remote_connected_ind_t *ind = (sibles_remote_connected_ind_t
        // *)data;
        break;
    }
    case SIBLES_MTU_EXCHANGE_IND:
    {
        /* Negotiated MTU. */
        sibles_mtu_exchange_ind_t *ind = (sibles_mtu_exchange_ind_t *)data;
        env->conn_para.mtu = ind->mtu;
        skaiwalk_ble_mtu_exchange_ind(ind);
        LOG_I("Exchanged MTU size: %d", ind->mtu);
        break;
    }
    case BLE_GAP_DISCONNECTED_IND:
    {
        ble_gap_disconnected_ind_t *ind = (ble_gap_disconnected_ind_t *)data;
        if (ind->conn_idx < 8)
        {
            s_link_mask &= (uint8_t)~(1u << ind->conn_idx);
            s_rx_sub_mask &= (uint8_t)~(1u << ind->conn_idx);
        }
        bool was_phone = (phone_device_idx == ind->conn_idx);
        skaiwalk_disconnected_ind(ind);
        if (!s_second_link_allowed || was_phone)
            env->data.is_audio_subscribed = 0;

        // Reset HID configuration on disconnect — per link: the PC's HID
        // subscription must survive the phone dropping (and vice versa).
        commu_web_control_disconnect();
        ble_hid_on_link_down(ind->conn_idx);

        LOG_I("BLE_GAP_DISCONNECTED_IND reason:%d", ind->reason);

        /* ADR-0008: device-manager DB removed. Primary-link disconnect state is
           tracked in skaiwalk_disconnected_ind (SkaiWatchSys.gap_conn_state),
           invoked above. */

        break;
    }
    case BLE_GAP_REMOTE_RSSI_IND:
    {
        ble_gap_remote_rssi_ind_t *ind = (ble_gap_remote_rssi_ind_t *)data;
        LOG_D("BLE_GAP_REMOTE_RSSI_IND %d", ind->rssi);
        set_signal_bad(ind->rssi < -80);
        ble_tpc_on_rssi_sample(ind->rssi);
        break;
    }
    default:
        break;
    }
    return 0;
}
BLE_EVENT_REGISTER(ble_app_event_handler, NULL);

#ifdef SF32LB52X
static rt_timer_t rc10k_time_handle;
void rc10k_timeout_handler(void *parameter)
{
    if (!HAL_RTC_LXT_ENABLED())
    {
        HAL_RC_CAL_update_reference_cycle_on_48M(LXT_LP_CYCLE);
    }
    else
    {
        rt_timer_stop(rc10k_time_handle);
    }
}
#endif

#ifdef RT_USING_WDT
/**
 * @brief This function is invoked in WDT_IRQHandler.
 *        It can be overidden to do some work when WDT1 timeout occured.
 *        Ex. to store exception context and reboot immediately.
 */
void wdt_store_exception_information(void)
{
    /* Keep this first line verbatim: log parsers / dev_console alerts match it. */
    rt_kprintf("HCPU WDT1 timeout occurs.\n");

    /* WDT1 here is fed only by the idle-thread hook (rt_hw_watchdog_hook(1)),
       so a timeout means idle never ran for WDT_TIMEOUT seconds -> some thread
       monopolised the CPU (busy-spin) or the scheduler was locked. Dump enough
       to name the culprit on the NEXT crash without walking the (possibly
       mid-update) global thread list from this ISR:
         - running thread: who held the CPU at the timeout instant = the spinner
         - free_min: leading '#' fill still intact = min free stack ever; 0 (or
           tiny) means a STACK OVERFLOW, which points at a different fix
         - irq_nest:  >0 means we were stuck inside an ISR
         - sched_lock:>0 means a thread spun while holding rt_enter_critical() */
    rt_thread_t t = rt_thread_self();
    rt_kprintf("  irq_nest=%d sched_lock=%d\n",
               (int)rt_interrupt_get_nest(), (int)rt_critical_level());
    if (t != RT_NULL)
    {
        const rt_uint8_t *base = (const rt_uint8_t *)t->stack_addr;
        rt_uint32_t free_min = 0;
        while (free_min < t->stack_size && base[free_min] == '#')
            free_min++;
        rt_kprintf("  running thread='%s' pri=%u stack=%p size=%u free_min=%u%s\n",
                   t->name, (unsigned)t->current_priority, t->stack_addr,
                   (unsigned)t->stack_size, (unsigned)free_min,
                   (free_min == 0) ? "  <-- STACK OVERFLOW" : "");

        /* irq_nest==0 means the WDT exception interrupted a THREAD (Thread mode,
           running on PSP). The CPU pushed an 8-word exception frame onto PSP:
           [R0 R1 R2 R3 R12 LR PC xPSR]. The stacked PC is where the thread was
           spinning; LR is its return address (caller). Map PC/LR against the .map
           / .axf to find the exact function/loop. Guarded so a bad PSP can't
           fault inside this handler. */
        if (rt_interrupt_get_nest() == 0)
        {
            uint32_t psp;
            __asm volatile("MRS %0, psp" : "=r"(psp));
            uint32_t lo = (uint32_t)t->stack_addr;
            uint32_t hi = lo + t->stack_size;
            if (psp >= lo && psp + 32u <= hi)
            {
                const uint32_t *frame = (const uint32_t *)psp;
                rt_kprintf("  thread PC=%08x LR=%08x xPSR=%08x (psp=%08x)\n",
                           (unsigned)frame[6], (unsigned)frame[5],
                           (unsigned)frame[7], (unsigned)psp);
            }
            else
            {
                rt_kprintf("  psp=%08x outside thread stack, frame skipped\n",
                           (unsigned)psp);
            }
        }
    }
    else
    {
        rt_kprintf("  running thread=<ISR / scheduler not started>\n");
    }

    /* Mirror the culprit into the crash-log + push path — the rt_kprintf lines
     * above reach only the UART console, which a sealed field unit cannot
     * return. Recompute the essentials into a static buffer (no heap in ISR
     * context) and hand them to the log backend, which seals them into the
     * current /logs file behind a crash marker + the pre-hang RAM-ring log so
     * the boot-time scan pushes it to the phone. Kept separate from the block
     * above so the proven UART diagnostic path is left untouched. */
    {
        extern void log_file_report_wdt(const char *detail);
        static char wdt_detail[192];
        rt_thread_t ct = rt_thread_self();
        if (ct != RT_NULL)
        {
            const rt_uint8_t *sb = (const rt_uint8_t *)ct->stack_addr;
            rt_uint32_t fm = 0;
            while (fm < ct->stack_size && sb[fm] == '#')
                fm++;
            int pos = rt_snprintf(wdt_detail, sizeof(wdt_detail),
                                  "thread=%s pri=%u stack=%u free_min=%u%s\n",
                                  ct->name, (unsigned)ct->current_priority,
                                  (unsigned)ct->stack_size, (unsigned)fm,
                                  (fm == 0) ? "  <-- STACK OVERFLOW" : "");
            if (pos < 0)
                pos = 0;
            if (pos > (int)sizeof(wdt_detail) - 1)
                pos = (int)sizeof(wdt_detail) - 1;
            if (rt_interrupt_get_nest() == 0)
            {
                uint32_t psp;
                __asm volatile("MRS %0, psp" : "=r"(psp));
                uint32_t lo = (uint32_t)ct->stack_addr;
                uint32_t hi = lo + ct->stack_size;
                if (psp >= lo && psp + 32u <= hi)
                {
                    const uint32_t *fr = (const uint32_t *)psp;
                    rt_snprintf(wdt_detail + pos, sizeof(wdt_detail) - pos,
                                "PC=%08x LR=%08x xPSR=%08x\n",
                                (unsigned)fr[6], (unsigned)fr[5], (unsigned)fr[7]);
                }
            }
        }
        else
        {
            rt_snprintf(wdt_detail, sizeof(wdt_detail),
                        "thread=<ISR / scheduler not started>\n");
        }
        log_file_report_wdt(wdt_detail);
    }

    extern void drv_reboot(void);
    drv_reboot();
    return;
}

/**
 * @brief WDT ON/OFF
 * @param en 0: OFF 1: ON
 */
static void watchdog_set_status(uint8_t en)
{
    rt_hw_watchdog_set_status(en);
    /* Avoid repeated hook installation. */
    rt_hw_watchdog_hook(0);
    if (!en)
    {
        rt_hw_watchdog_deinit();
    }
    else
    {
        rt_hw_watchdog_hook(1);
    }
}
#endif

int main(void)
{
#ifdef SF32LB52X
    rc10k_time_handle =
        rt_timer_create("rc10", rc10k_timeout_handler, NULL,
                        rt_tick_from_millisecond(15 * 1000),
                        RT_TIMER_FLAG_PERIODIC | RT_TIMER_FLAG_SOFT_TIMER);
    rt_timer_start(rc10k_time_handle);
#endif

#ifdef RT_USING_WDT
    /* Diable WDT. */
    watchdog_set_status(0);
    rt_kprintf("HCPU WDT off.\n");
    /* Enable WDT. */
    watchdog_set_status(1);
    rt_kprintf("HCPU WDT on.(timeout: %d seconds)\n", WDT_TIMEOUT);
    /* Cancel feeding the dog in idle thread. */
    // rt_hw_watchdog_hook(0);
    // rt_kprintf("Unregister idle hook.\n");
#endif /* RT_USING_WDT */

    return RT_EOK;
}
