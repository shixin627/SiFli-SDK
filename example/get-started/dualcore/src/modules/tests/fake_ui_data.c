/*
 * SPDX-FileCopyrightText: 2026 SiFli / project contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * PC simulator fake data sources + MSH controls.
 *
 * Three things live here:
 *
 *   1. gesture_back / back        — post LVGL_MSG_TYPE_BACK_EVENT so the
 *                                   left-edge swipe-back gesture can be
 *                                   triggered from tshell (no hardware key).
 *
 *   2. notif_inject / clear / list — fill the notification list (bloc_notification
 *                                    is built on PC; we just call its API and
 *                                    fire LVGL_MSG_TYPE_NOTIFICATION to refresh).
 *
 *   3. dev_add / connect / disconnect / clear / list
 *      Real implementations of ble_dev_mgr_* that back an in-memory bonded
 *      devices DB. ble_device_manager.c is excluded on PC (pulls BLE host),
 *      and pc_link_stubs.c used to return NULL — UI screen saw no devices.
 *      These take over the same symbols.
 *
 * Build gate: BSP_USING_PC_SIMULATOR (see tests/SConscript). Symbols removed
 * from pc_link_stubs.c + _syms_clean.txt so a future _genstub.py run does
 * not regenerate dueling stubs.
 */
#include <rtthread.h>
#include <string.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <time.h>

#include "ble_device_manager.h"
#include "bloc_notification.h"
#include "ui_handler.h"
#include "watch_global_data.h"  /* ADR-0008 E7: SkaiWatchSys.device_registry seed (sim) */
#include "lvgl.h"               /* lv_async_call: seed commands must build UI on the LVGL thread */

#define DBG_TAG "fake_ui"
#define DBG_LVL DBG_LOG
#include <rtdbg.h>

/* ===================================================================== */
/*  Fake BLE device manager                                              */
/* ===================================================================== */

static bonded_devices_db_t fake_db;
static dev_mgr_event_cb_t  fake_cb_fn;
static void               *fake_cb_ud;

static void recount_db(void)
{
    fake_db.count = 0;
    for (int i = 0; i < MAX_BONDED_DEVICES; i++)
        if (fake_db.devices[i].is_valid) fake_db.count++;
}

static void fire_cb(dev_mgr_event_t evt, uint8_t idx)
{
    /* The registered callback (app_setting_device_list.c:dev_mgr_event_cb)
     * calls refresh_device_list() which does lv_obj_clean / lv_obj_create
     * directly — those are NOT thread-safe. Our MSH commands run on the
     * FinSH thread; calling the cb here crashes the LVGL renderer.
     *
     * Skip firing. The device list page re-reads the DB on every page open
     * (line 451 / 459 in app_setting_device_list.c), so the workflow is:
     *   1. dev_add / dev_clear / etc. from tshell
     *   2. swipe to settings → device list page (or back-and-forward to re-open)
     *   3. the page init reads our fake DB fresh
     */
    (void)evt;
    (void)idx;
    (void)fake_cb_fn;
    (void)fake_cb_ud;
}

const bonded_devices_db_t *ble_dev_mgr_get_database(void)
{
    return &fake_db;
}

int ble_dev_mgr_register_callback(dev_mgr_event_cb_t cb, void *user_data)
{
    fake_cb_fn = cb;
    fake_cb_ud = user_data;
    return 0;
}

int ble_dev_mgr_get_connected_count(void)
{
    int n = 0;
    for (int i = 0; i < MAX_BONDED_DEVICES; i++)
        if (fake_db.devices[i].is_valid && fake_db.devices[i].conn_idx != 0xFF) n++;
    return n;
}

int ble_dev_mgr_get_active_device(void)
{
    return fake_db.active_device_idx;
}

int ble_dev_mgr_clear_all(void)
{
    memset(&fake_db, 0, sizeof(fake_db));
    fire_cb(DEV_MGR_EVT_DATABASE_UPDATED, 0);
    return 0;
}

int ble_dev_mgr_set_active_device(uint8_t idx)
{
    if (idx >= MAX_BONDED_DEVICES || !fake_db.devices[idx].is_valid) return -1;
    fake_db.active_device_idx = idx;
    fire_cb(DEV_MGR_EVT_ACTIVE_DEVICE_CHANGED, idx);
    return 0;
}

int ble_dev_mgr_remove_device(uint8_t idx)
{
    if (idx >= MAX_BONDED_DEVICES) return -1;
    fake_db.devices[idx].is_valid = 0;
    recount_db();
    fire_cb(DEV_MGR_EVT_DEVICE_REMOVED, idx);
    return 0;
}

int ble_dev_mgr_connect_device(uint8_t idx)
{
    if (idx >= MAX_BONDED_DEVICES || !fake_db.devices[idx].is_valid) return -1;
    fake_db.devices[idx].conn_idx = idx;  /* any non-0xFF means connected */
    fire_cb(DEV_MGR_EVT_DEVICE_CONNECTED, idx);
    return 0;
}

int ble_dev_mgr_disconnect_device(uint8_t idx)
{
    if (idx >= MAX_BONDED_DEVICES) return -1;
    fake_db.devices[idx].conn_idx = 0xFF;
    fire_cb(DEV_MGR_EVT_DEVICE_DISCONNECTED, idx);
    return 0;
}

int ble_dev_mgr_switch_to_next_device(void)
{
    int start = (fake_db.active_device_idx + 1) % MAX_BONDED_DEVICES;
    for (int i = 0; i < MAX_BONDED_DEVICES; i++)
    {
        int idx = (start + i) % MAX_BONDED_DEVICES;
        if (fake_db.devices[idx].is_valid)
            return ble_dev_mgr_set_active_device((uint8_t)idx);
    }
    return -1;
}

int ble_dev_mgr_add_device(const uint8_t *mac_addr, uint8_t addr_type,
                           const char *device_name, ble_device_type_t device_type)
{
    /* Replace existing same-MAC entry first; else fill the first empty slot. */
    int idx = -1;
    if (mac_addr)
    {
        for (int i = 0; i < MAX_BONDED_DEVICES; i++)
        {
            if (fake_db.devices[i].is_valid &&
                memcmp(fake_db.devices[i].mac_addr, mac_addr, 6) == 0)
            {
                idx = i;
                break;
            }
        }
    }
    if (idx < 0)
    {
        for (int i = 0; i < MAX_BONDED_DEVICES; i++)
            if (!fake_db.devices[i].is_valid) { idx = i; break; }
    }
    if (idx < 0) return -1;

    bonded_device_t *d = &fake_db.devices[idx];
    if (mac_addr) memcpy(d->mac_addr, mac_addr, 6);
    else          memset(d->mac_addr, 0xAB, 6);
    d->addr_type = addr_type;
    memset(d->device_name, 0, sizeof(d->device_name));
    if (device_name)
        rt_strncpy(d->device_name, device_name, DEVICE_NAME_MAX_LEN - 1);
    d->device_type         = (uint8_t)device_type;
    d->last_connected_time = (uint32_t)(rt_tick_get() / RT_TICK_PER_SECOND);
    d->is_valid            = 1;
    d->conn_idx            = 0xFF;  /* added but not yet connected */
    recount_db();
    fire_cb(DEV_MGR_EVT_DEVICE_ADDED, (uint8_t)idx);
    return idx;
}

/* ===================================================================== */
/*  MSH commands — back gesture                                          */
/* ===================================================================== */

static int gesture_back(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    lvgl_msg_t msg = { .type = LVGL_MSG_TYPE_BACK_EVENT };
    lvgl_send_msg(msg);
    rt_kprintf("back event sent\n");
    return 0;
}
MSH_CMD_EXPORT(gesture_back, gesture_back - inject back gesture);
MSH_CMD_EXPORT_ALIAS(gesture_back, back, back - alias for gesture_back);

/* ===================================================================== */
/*  MSH commands — notification                                          */
/* ===================================================================== */

/* sim_bot_notif:做一則「內文以 Bot 卡片說明開頭、帶 2 個選項」的可回覆通知(模擬 AI 主動提醒),
   驗卡片把選項畫在 Bot 卡上。內文長度超過 msh 一行的 80 字元上限,所以不走 notif_inject。 */
extern const char *instruction_list_sim_bot_sub(void);
static int sim_bot_notif(int argc, char *argv[])
{
    const char *sub = instruction_list_sim_bot_sub();
    int slot = notification_items_amount;
    if (slot >= ITEM_AMOUNT_NOTIFICATION)
        slot = ITEM_AMOUNT_NOTIFICATION - 1;
    notification_t notif;
    memset(&notif, 0, sizeof(notif));
    notif.index = (uint8_t)(slot + 1);
    notif.state = true;
    notif.sec_time = (uint32_t)time(RT_NULL); /* wall clock, like the real arrival stamp */
    rt_snprintf(notif.id, NOTIFICATION_ID_LEN, "fake_bot_%d", slot);
    rt_strncpy(notif.title, "Skai", NOTIFICATION_TITLE_LEN - 1);
    rt_snprintf(notif.message, NOTIFICATION_MESSAGE_LEN,
                "%s\n\nmore text after the glance line: the full AI reminder keeps going for a while so the card can show several more lines when there are no options to choose from, and it should stop with an ellipsis when it runs out of room.",
                sub);
    rt_strncpy(notif.options[0], "Expand item one", NOTIFICATION_OPTION_LEN - 1);
    rt_strncpy(notif.options[1], "Read it all to me", NOTIFICATION_OPTION_LEN - 1);
    rt_strncpy(notif.options[2], "Later", NOTIFICATION_OPTION_LEN - 1);
    notif.option_count = (argc > 1) ? 0 : 3; /* sim_bot_notif plain = 沒有選項 */
    notif.can_reply = true;
    set_notification(&notif, slot);
    if (notification_items_amount < ITEM_AMOUNT_NOTIFICATION)
        notification_items_amount++;
    rt_kprintf("sim_bot_notif: slot=%d sub='%s'\n", slot, sub);
    return 0;
}
MSH_CMD_EXPORT(sim_bot_notif, sim_bot_notif - inject a replyable notification matching the Bot card (sim));

/* sim_long_glance:模擬手機推來 127B 的長 headline(不靠通知),驗 Bot 卡不被 95B 旁表截斷。 */
extern void instruction_list_sim_set_long_bot(const char *text);
static void sim_long_glance_async_cb(void *arg)
{
    (void)arg;
    instruction_list_sim_set_long_bot(
        "\xE6\x97\xA9" "\xE5\xAE\x89" "\xEF\xBC\x81" "\xE5\x8F\xB0" "\xE5\x8C\x97" "\xE6\x99\xB4" "\xEF\xBC\x8C" "\xE7\x8F\xBE" "\xE5\x9C\xA8" " 32" "\xC2\xB0" "C" "\xEF\xBC\x88" "\xE9\xAB\x94" "\xE6\x84\x9F" " 38" "\xC2\xB0" "C" "\xEF\xBC\x89" "\xEF\xBC\x8C" "\xE6\x9C\x80" "\xE9\xAB\x98" " 35" "\xC2\xB0" "C" "\xE3\x80\x81" "\xE6\x9C\x80" "\xE4\xBD\x8E" " 25" "\xC2\xB0" "C" "\xE3\x80\x82" "\xE4\xB8\x8B" "\xE5\x8D\x88" "\xE9\x99\x8D" "\xE9\x9B\xA8" "\xE6\xA9\x9F" "\xE7\x8E\x87" " 53%" "\xEF\xBC\x8C" "\xE5\xBB\xBA" "\xE8\xAD\xB0" "\xE5\xB8\xB6" "\xE5\x82\x98" "\xE3\x80\x82" "\xE7\x99\xBD" "\xE5\xA4\xA9" "\xE6\xB3\xA8" "\xE6\x84\x8F" "\xE9\x98\xB2" "\xE6\x9B\xAC" "\xE8\xA3\x9C" "\xE6\xB0\xB4" "\xEF\xBC\x8C" "\xE5\xAE\xA4" "\xE5\x85\xA7" "\xE5\x82\x99" "\xE8\x96\x84" "\xE5\xA4\x96" "\xE5\xA5\x97" "\xE3\x80\x82");
}
static int sim_long_glance(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    lv_async_call(sim_long_glance_async_cb, NULL);
    return 0;
}
MSH_CMD_EXPORT(sim_long_glance, sim_long_glance - set the Bot card long headline (sim));

/* sim_card_goto N:把整頁卡片捲到第 N 張(sim 的手指滑動一次不一定剛好一頁)。 */
#include "lv_left_cards.h"
static void sim_card_goto_async_cb(void *arg)
{
    left_cards_scroll_to((uint8_t)(uintptr_t)arg, false);
}
static int sim_card_goto(int argc, char *argv[])
{
    lv_async_call(sim_card_goto_async_cb, (void *)(uintptr_t)((argc > 1) ? atoi(argv[1]) : 0));
    return 0;
}
MSH_CMD_EXPORT(sim_card_goto, sim_card_goto N - scroll the left cards to card N (sim));

/* sim_nav N:走體感手勢翻頁的那條入口(lvgl_msg_handler.handle_nav_bar_control),驗卡片模式下手勢也推卡片。 */
static void sim_nav_async_cb(void *arg)
{
    if (lvgl_msg_handler.handle_nav_bar_control != NULL)
        lvgl_msg_handler.handle_nav_bar_control((int8_t)(intptr_t)arg);
}
static int sim_nav(int argc, char *argv[])
{
    lv_async_call(sim_nav_async_cb, (void *)(intptr_t)((argc > 1) ? atoi(argv[1]) : 0));
    return 0;
}
MSH_CMD_EXPORT(sim_nav, sim_nav N - drive the list nav the way a motion gesture does (sim));

/* sim_timer N:像左頁卡片「開始」那樣不進 app 直接倒數 N 秒(預設 5),看到點的提示畫面。 */
static int sim_timer(int argc, char *argv[])
{
    extern bool app_timer_quick_start(uint32_t seconds);
    app_timer_quick_start((argc > 1) ? (uint32_t)atoi(argv[1]) : 5u);
    return 0;
}
MSH_CMD_EXPORT(sim_timer, sim_timer N - quick-start a countdown of N seconds like the left card does (sim));

/* sim_motion_offset V [N]:模擬體感路徑同一幀送出的兩個訊號 —— 連續手腕角度 V(set_arc_stripe_external_offset),有給 N 就再送翻到第 N 頁(NAV_BAR_CONTROL)。輪盤要跟 V 走、不被卡片捲動拉走。 */
typedef struct { int v; int page; } sim_motion_arg_t;
static void sim_motion_offset_async_cb(void *arg)
{
    extern void set_arc_stripe_external_offset(int16_t offset_degrees);
    sim_motion_arg_t *a = (sim_motion_arg_t *)arg;
    set_arc_stripe_external_offset((int16_t)a->v);
    if (a->page >= 0 && lvgl_msg_handler.handle_nav_bar_control != NULL)
        lvgl_msg_handler.handle_nav_bar_control((int8_t)a->page);
    rt_free(a);
}
static int sim_motion_offset(int argc, char *argv[])
{
    sim_motion_arg_t *a = (sim_motion_arg_t *)rt_malloc(sizeof(*a));
    if (a == NULL)
        return -1;
    a->v = (argc > 1) ? atoi(argv[1]) : 0;
    a->page = (argc > 2) ? atoi(argv[2]) : -1;
    lv_async_call(sim_motion_offset_async_cb, a);
    return 0;
}
MSH_CMD_EXPORT(sim_motion_offset, sim_motion_offset V [N] - feed the motion path wheel offset V and optional page N (sim));

/* sim_filter [text]:模擬語音搜尋的文字篩選(空字串=結束搜尋)。卡片模式要退回列清單,驗「沒建列」後會補建。 */
static char s_sim_filter[32];
static void sim_filter_async_cb(void *arg)
{
    (void)arg;
    extern void instruction_list_set_text_filter(const char *text);
    instruction_list_set_text_filter(s_sim_filter);
}
static int sim_filter(int argc, char *argv[])
{
    rt_strncpy(s_sim_filter, (argc > 1) ? argv[1] : "", sizeof(s_sim_filter) - 1);
    lv_async_call(sim_filter_async_cb, NULL);
    return 0;
}
MSH_CMD_EXPORT(sim_filter, sim_filter [text] - set/clear the list text filter (sim));

/* sim_add_action [title]:模擬手機之後又新增一個 action(0x65/0x6B 推進來 = add_or_update + 分類 + refresh)。 */
static char s_sim_new_title[32];
static void sim_add_action_async_cb(void *arg)
{
    (void)arg;
    extern void add_or_update_custom_instruction(const char *id, const char *title, const char *trigger_type,
                                                 uint32_t interval_sec, bool enabled, uint32_t version,
                                                 const char *open_app);
    extern void set_instruction_category(const char *id, char cat);
    extern bool set_instruction_sub(const char *id, const char *sub);
    extern void refresh_custom_instructions(void);
    extern uint8_t return_total_list_count(void);
    add_or_update_custom_instruction("sim-new-action", s_sim_new_title, "", 0, false, 0, "");
    set_instruction_category("sim-new-action", '/');
    set_instruction_sub("sim-new-action", "added later from the phone");
    refresh_custom_instructions();
    rt_kprintf("sim_add_action: list_item_count=%u\n", (unsigned)return_total_list_count());
}
static int sim_add_action(int argc, char *argv[])
{
    rt_strncpy(s_sim_new_title, (argc > 1) ? argv[1] : "NewAction", sizeof(s_sim_new_title) - 1);
    lv_async_call(sim_add_action_async_cb, NULL);
    return 0;
}
MSH_CMD_EXPORT(sim_add_action, sim_add_action [title] - add one more action like a later phone push (sim));

static int notif_inject(int argc, char *argv[])
{
    if (argc < 3)
    {
        rt_kprintf("usage: notif_inject <title> <message> [type]\n");
        return -1;
    }

    /* Append at slot == notification_items_amount; clamp at the ring's tail.
     * get_notification(i) returns _notification_list[items_amount - i - 1]
     * (newest first), so this slot becomes get_notification(0) after the
     * count bumps — matching how the UI iterates the list. */
    int slot = notification_items_amount;
    if (slot >= ITEM_AMOUNT_NOTIFICATION) slot = ITEM_AMOUNT_NOTIFICATION - 1;

    notification_t notif;
    memset(&notif, 0, sizeof(notif));
    notif.index    = (uint8_t)(slot + 1);  /* 1-based per set_notification */
    notif.state    = true;
    notif.sec_time = (uint32_t)time(RT_NULL); /* wall clock, like the real arrival stamp */
    notif.type     = (argc >= 4) ? (uint16_t)atoi(argv[3]) : 0;
    rt_snprintf(notif.id,     NOTIFICATION_ID_LEN,     "fake_%u_%d",
                (unsigned)rt_tick_get(), slot);
    rt_strncpy(notif.title,   argv[1], NOTIFICATION_TITLE_LEN - 1);
    /* FINSH_CMD_SIZE is 80, so a long body can't come from the command line:
       "@long" expands to a multi-paragraph fixture (detail-page scroll check). */
    rt_strncpy(notif.message,
               strcmp(argv[2], "@long") == 0
                   ? "This is a long AI reply used to check that the detail page "
                     "shows the whole text instead of cutting it with an ellipsis."
                     "\n\nSecond paragraph: the watch must wrap and scroll, and the "
                     "option chips must be pushed below the full text.\nThird line "
                     "adds more words so the body grows past the old 165 px cap and "
                     "the page has to scroll before the chips come into view. More "
                     "filler text keeps going here until the end."
                   : argv[2],
               NOTIFICATION_MESSAGE_LEN - 1);
    /* msh can't carry a newline: literal "\n" in the arg becomes one. */
    for (char *p = notif.message; (p = strstr(p, "\\n")) != NULL;)
    {
        *p = '\n';
        memmove(p + 1, p + 2, strlen(p + 2) + 1);
    }
    /* Extra args = option chip titles (implies can_reply), e.g.
       notif_inject Alice "lunch?" 16 Yes No */
    for (int a = 4; a < argc && notif.option_count < NOTIFICATION_OPTION_MAX; a++)
        rt_strncpy(notif.options[notif.option_count++], argv[a], NOTIFICATION_OPTION_LEN - 1);
    notif.can_reply = notif.option_count > 0;

    set_notification(&notif, slot);
    if (notification_items_amount < ITEM_AMOUNT_NOTIFICATION)
        notification_items_amount++;

    /* PC simulator caveat: we cannot trigger an LVGL refresh after injecting.
     *
     * The dispatch path of LVGL_MSG_TYPE_NOTIFICATION calls three handlers
     * in sequence (ui_handler.c:279) — handle_notification → refresh_notification_list
     * → create_msg_indicator_dots, handle_new_notification → refresh_new_message_widget,
     * and handle_dial_header_new_notification — and ALL of them eventually hit
     * lv_img_set_src(..., icon_list[type]). On PC the underlying icon resource
     * decode fails (image cache / ROM3_IMG section mapping differs from MCU)
     * and the LVGL renderer crashes. Nulling individual handlers didn't help —
     * the indicator-dot rebuild in handle_notification also touches icon_list.
     *
     * Workaround for fake notifications:
     *   - notif_inject only stashes data into _notification_list[] + items_amount.
     *   - The watchface drawer ("No notifications") is built ONCE at boot when
     *     count was 0, so it sticks around even after injection.
     *   - To verify data lives on, use `notif_list` from tshell.
     *   - To exercise downstream UI that *reads* this data on its own resume
     *     (notification detail screen, message app deeper pages), navigate
     *     there from the launcher — those pages re-read on open.
     *
     * A proper fix needs PC-stub icon resources or a guard in the icon set
     * path; both are larger work than this MSH shim. */
    rt_kprintf("notif_inject slot=%d count=%u title='%s'\n",
               slot, notification_items_amount, argv[1]);
    return 0;
}
MSH_CMD_EXPORT(notif_inject, notif_inject title msg [type] - add fake notification);

/* Open the message detail page for the newest notification (what tapping a
 * row does), so the sim can show the options chips without the list UI. */
static int notif_open(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    notification_t *n = get_notification(0);
    if (!n) return -1;
    navigate_notification_info(n);
    return 0;
}
MSH_CMD_EXPORT(notif_open, notif_open - open message page for newest notification);

/* Fire the refresh the injection path deliberately skips. Kept separate so
 * notif_inject stays crash-free: this one exercises the icon_list path that
 * the comment above says the PC image decoder can't handle. Run it after
 * injecting to see the notification UI actually populate. */
static int notif_refresh(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    lvgl_msg_t msg;
    memset(&msg, 0, sizeof(msg));
    msg.type = LVGL_MSG_TYPE_NOTIFICATION;
    msg.data.notification = NULL;
    lvgl_send_msg(msg);
    rt_kprintf("notif_refresh sent\n");
    return 0;
}
MSH_CMD_EXPORT(notif_refresh, notif_refresh - fire LVGL notification refresh);

/* Stand-in for the wrist-motion scroll the PC has no IMU for. Mirrors what
 * navigation_bar_control_with_euler_angle emits: the raw yaw-energy offset
 * (drives the indicator icons) plus a NAV_BAR_CONTROL page index whenever the
 * 125-unit page band changes (drives the selected card). Argument is the yaw
 * energy, 0 .. 125*page_count — 0 is the last item, high is the first. */
extern uint8_t get_message_page_count(void);
static int msg_offset(int argc, char *argv[])
{
    if (argc < 2)
    {
        rt_kprintf("usage: msg_offset <yaw_energy>\n");
        return -1;
    }
    int energy = atoi(argv[1]);
    if (energy < 0) energy = 0;

    lvgl_msg_t msg;
    memset(&msg, 0, sizeof(msg));
    msg.type = LVGL_MSG_TYPE_APP_LIST_SCROLL_BAR_OFFSET;
    msg.data.scroll_offset = (int16_t)energy;
    lvgl_send_msg(msg);

    int pages = (int)get_message_page_count();
    if (pages > 0)
    {
        int page = pages - (energy / 125) - 1;
        if (page < 0) page = 0;
        if (page >= pages) page = pages - 1;
        lvgl_msg_t nav;
        memset(&nav, 0, sizeof(nav));
        nav.type = LVGL_MSG_TYPE_NAV_BAR_CONTROL;
        nav.data.action = page;
        lvgl_send_msg(nav);
        rt_kprintf("msg_offset energy=%d page=%d/%d\n", energy, page, pages);
    }
    return 0;
}
MSH_CMD_EXPORT(msg_offset, msg_offset yaw_energy - fake wrist-motion scroll);

static int notif_clear(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    notification_t empty;
    memset(&empty, 0, sizeof(empty));
    for (int i = 0; i < ITEM_AMOUNT_NOTIFICATION; i++)
        set_notification(&empty, i);
    notification_items_amount = 0;
    /* Same crash caveat as notif_inject — no live refresh. */
    rt_kprintf("notifications cleared\n");
    return 0;
}
MSH_CMD_EXPORT(notif_clear, notif_clear - clear all notifications);

static int notif_list(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    rt_kprintf("notif count=%lu\n",
               (unsigned long)notification_center_get_info_count());
    for (int i = 0; i < ITEM_AMOUNT_NOTIFICATION; i++)
    {
        notification_t *n = get_notification(i);
        if (n && n->state)
            rt_kprintf("  [%d] type=%u title='%s' msg='%s'\n",
                       i, n->type, n->title, n->message);
    }
    return 0;
}
MSH_CMD_EXPORT(notif_list, notif_list - dump notification list);

/* Mark a known id as dismissed, without touching _notification_list[] (we
 * cannot reach remove_notification from outside the unit, and going through
 * notify_provider.notification_refresh would trip the eZIP icon crash). To
 * verify the production dedup, use notif_check_dismissed on the same id. */
static int notif_dismiss(int argc, char *argv[])
{
    if (argc < 2) { rt_kprintf("usage: notif_dismiss <id>\n"); return -1; }
    bloc_notification_mark_dismissed(argv[1]);
    rt_kprintf("notif_dismiss id=%s -> marked\n", argv[1]);
    return 0;
}
MSH_CMD_EXPORT(notif_dismiss, notif_dismiss id - mark id as dismissed (ring only));

static int notif_check_dismissed(int argc, char *argv[])
{
    if (argc < 2) { rt_kprintf("usage: notif_check_dismissed <id>\n"); return -1; }
    bool d = bloc_notification_is_dismissed(argv[1]);
    rt_kprintf("notif_check_dismissed id=%s -> %s\n",
               argv[1], d ? "DISMISSED" : "not dismissed");
    return 0;
}
MSH_CMD_EXPORT(notif_check_dismissed, notif_check_dismissed id - is id in the dismissed ring?);

static int notif_dismiss_clear(int argc, char *argv[])
{
    (void)argc; (void)argv;
    bloc_notification_clear_dismissed();
    rt_kprintf("dismissed ring cleared (in-memory only -- flush with notif_dismiss_save)\n");
    return 0;
}
MSH_CMD_EXPORT(notif_dismiss_clear, notif_dismiss_clear - reset the dismissed ring);

static int notif_dismiss_save(int argc, char *argv[])
{
    (void)argc; (void)argv;
    bloc_notification_save_dismissed_to_flash();
    rt_kprintf("flush attempted (see log for result)\n");
    return 0;
}
MSH_CMD_EXPORT(notif_dismiss_save, notif_dismiss_save - manually flush ring to flash);

/* ===================================================================== */
/*  MSH commands — fake device list                                      */
/* ===================================================================== */

static int dev_add(int argc, char *argv[])
{
    if (argc < 2)
    {
        rt_kprintf("usage: dev_add <name> [type] [connected:0|1]\n"
                   "  type: 0=phone 1=computer 2=tablet 3=other\n");
        return -1;
    }
    ble_device_type_t type =
        (argc >= 3) ? (ble_device_type_t)atoi(argv[2]) : DEVICE_TYPE_PHONE;
    int connect = (argc >= 4) ? atoi(argv[3]) : 1;

    /* Derive a stable-ish MAC from the name so repeated dev_add of the same
     * name updates the same slot instead of filling new ones. */
    uint8_t mac[6] = { 0x12, 0x34, 0x56, 0, 0, 0 };
    uint32_t h = 0;
    for (const char *p = argv[1]; *p; p++) h = h * 31u + (uint32_t)(uint8_t)*p;
    mac[3] = (uint8_t)(h >> 16);
    mac[4] = (uint8_t)(h >> 8);
    mac[5] = (uint8_t)(h);

    int idx = ble_dev_mgr_add_device(mac, 0, argv[1], type);
    if (idx < 0)
    {
        rt_kprintf("dev_add: db full (max %d)\n", MAX_BONDED_DEVICES);
        return -1;
    }
    if (connect) ble_dev_mgr_connect_device((uint8_t)idx);
    rt_kprintf("dev_add idx=%d name='%s' type=%d conn=%d\n",
               idx, argv[1], (int)type, connect);
    return 0;
}
MSH_CMD_EXPORT(dev_add, dev_add name [type] [conn] - add fake bonded device);

static int dev_connect(int argc, char *argv[])
{
    if (argc < 2) { rt_kprintf("usage: dev_connect <idx>\n"); return -1; }
    int idx = atoi(argv[1]);
    if (ble_dev_mgr_connect_device((uint8_t)idx) != 0)
    {
        rt_kprintf("dev_connect: invalid idx %d\n", idx);
        return -1;
    }
    rt_kprintf("dev[%d] connected\n", idx);
    return 0;
}
MSH_CMD_EXPORT(dev_connect, dev_connect idx - mark fake device connected);

static int dev_disconnect(int argc, char *argv[])
{
    if (argc < 2) { rt_kprintf("usage: dev_disconnect <idx>\n"); return -1; }
    int idx = atoi(argv[1]);
    if (ble_dev_mgr_disconnect_device((uint8_t)idx) != 0)
    {
        rt_kprintf("dev_disconnect: invalid idx %d\n", idx);
        return -1;
    }
    rt_kprintf("dev[%d] disconnected\n", idx);
    return 0;
}
MSH_CMD_EXPORT(dev_disconnect, dev_disconnect idx - mark device disconnected);

static int dev_clear(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    ble_dev_mgr_clear_all();
    rt_kprintf("all fake devices cleared\n");
    return 0;
}
MSH_CMD_EXPORT(dev_clear, dev_clear - remove all fake devices);

static int dev_list(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    const bonded_devices_db_t *db = ble_dev_mgr_get_database();
    rt_kprintf("dev_list count=%u active=%u\n",
               db->count, db->active_device_idx);
    for (int i = 0; i < MAX_BONDED_DEVICES; i++)
    {
        const bonded_device_t *d = &db->devices[i];
        if (d->is_valid)
            rt_kprintf("  [%d] type=%u conn=%s name='%s'\n",
                       i, d->device_type,
                       (d->conn_idx != 0xFF) ? "Y" : "N",
                       d->device_name);
    }
    return 0;
}
MSH_CMD_EXPORT(dev_list, dev_list - dump fake bonded device list);

/* ===================================================================== */
/*  MSH commands — battery / heart rate / charge status                  */
/* ===================================================================== */
/*
 * These pump LVGL_MSG_TYPE_BATTERY_LEVEL / VOLTAGE / CHARGE_STATUS / HR
 * straight into the UI message queue. The handlers (registered by clock
 * status bar + battery widget) redraw on the LVGL thread. Unlike the
 * notification path these handlers do not touch icon_list[type], so the
 * eZIP-decoder crash does not apply.
 */

static int battery_set(int argc, char *argv[])
{
    if (argc < 2)
    {
        rt_kprintf("usage: battery_set <0..100>\n");
        return -1;
    }
    int pct = atoi(argv[1]);
    if (pct < 0)   pct = 0;
    if (pct > 100) pct = 100;
    SkaiWatchSys.battery_level_value = (uint8_t)pct; /* as watch_system_client does */
    lvgl_msg_t msg = { 0 };
    msg.type = LVGL_MSG_TYPE_BATTERY_LEVEL;
    msg.data.battery_level = (uint8_t)pct;
    lvgl_send_msg(msg);
    rt_kprintf("battery_set %d%%\n", pct);
    return 0;
}
MSH_CMD_EXPORT(battery_set, battery_set 0..100 - fake battery percentage);

static int battery_volt_set(int argc, char *argv[])
{
    if (argc < 2)
    {
        rt_kprintf("usage: battery_volt_set <millivolts>\n");
        return -1;
    }
    int mv = atoi(argv[1]);
    if (mv < 0)     mv = 0;
    if (mv > 65535) mv = 65535;
    lvgl_msg_t msg = { 0 };
    msg.type = LVGL_MSG_TYPE_BATTERY_VOLTAGE;
    msg.data.battery_voltage = (uint16_t)mv;
    lvgl_send_msg(msg);
    rt_kprintf("battery_volt_set %d mV\n", mv);
    return 0;
}
MSH_CMD_EXPORT(battery_volt_set, battery_volt_set mv - fake battery voltage);

static int charge_set(int argc, char *argv[])
{
    if (argc < 2)
    {
        rt_kprintf("usage: charge_set <0|1>\n");
        return -1;
    }
    bool on = atoi(argv[1]) != 0;
    /* The face header's charging lane reads the model, like on real hw. */
    SkaiWatchSys.charger_status = on ? InCharging : NoCharge;
    lvgl_msg_t msg = { 0 };
    msg.type = LVGL_MSG_TYPE_CHARGE_STATUS;
    msg.data.charge_status = on;
    lvgl_send_msg(msg);
    rt_kprintf("charge_set %d\n", (int)on);
    return 0;
}
MSH_CMD_EXPORT(charge_set, charge_set 0|1 - fake charging status);

static int hr_set(int argc, char *argv[])
{
    if (argc < 2)
    {
        rt_kprintf("usage: hr_set <bpm>\n");
        return -1;
    }
    int bpm = atoi(argv[1]);
    lvgl_msg_t msg = { 0 };
    msg.type = LVGL_MSG_TYPE_HR;
    msg.data.hr = bpm;
    lvgl_send_msg(msg);
    rt_kprintf("hr_set %d bpm\n", bpm);
    return 0;
}
MSH_CMD_EXPORT(hr_set, hr_set bpm - fake heart rate value);

/* ===================================================================== */
/*  MSH commands — instruction-list AI widget (PC sim only)              */
/*                                                                       */
/*  On real hardware the AI widget opens via wrist-raise / mic-bar tap   */
/*  with a live BLE connection. PC sim has no BT, so tap_on_ai_widget    */
/*  short-circuits at the connection check. These helpers let us drive   */
/*  the widget directly to verify layout / state behaviour.              */
/* ===================================================================== */

extern void set_is_open_instruction_list_ai(bool open);
extern void open_skai_widget_ai(bool open);
extern void refresh_ai_chat_input_message(char *text);

static int sim_skai_open(int argc, char *argv[])
{
    (void)argc; (void)argv;
    set_is_open_instruction_list_ai(true);
    open_skai_widget_ai(true);
    rt_kprintf("sim_skai_open: AI widget marked open\n");
    return 0;
}
MSH_CMD_EXPORT(sim_skai_open, sim_skai_open - force open instruction-list AI widget);

/* Open the floating mixed list in browse mode (no input box, all categories) —
   the same surface the left-edge reveal pulls in, but driven programmatically so
   the PC sim (no BLE gesture path) can screenshot it. */
static int sim_open_list(int argc, char *argv[])
{
    (void)argc; (void)argv;
    extern void instruction_list_open_browse(void);
    instruction_list_open_browse();
    rt_kprintf("sim_open_list: browse list opened\n");
    return 0;
}
MSH_CMD_EXPORT(sim_open_list, sim_open_list - open the mixed browse list (sim));

/* Persistent buffer — LVGL_MSG_TYPE_INPUT_MESSAGE carries the pointer, not a
   copy, so it must outlive the dispatch. Static storage is fine since this
   command is single-threaded from FinSH. */
static char sim_voice_text_buf[256];

static int sim_voice_say(int argc, char *argv[])
{
    if (argc < 2) {
        rt_kprintf("usage: sim_voice_say <text>...\n");
        return -1;
    }
    sim_voice_text_buf[0] = '\0';
    for (int i = 1; i < argc; i++) {
        if (i > 1) {
            strncat(sim_voice_text_buf, " ",
                       sizeof(sim_voice_text_buf) - strlen(sim_voice_text_buf) - 1);
        }
        strncat(sim_voice_text_buf, argv[i],
                   sizeof(sim_voice_text_buf) - strlen(sim_voice_text_buf) - 1);
    }
    /* The handler is normally wired by start_voice_recognition; we set it
       directly because we are bypassing v2t in PC sim. */
    lvgl_msg_handler.handle_input_message = refresh_ai_chat_input_message;
    lvgl_msg_t msg = { 0 };
    msg.type = LVGL_MSG_TYPE_INPUT_MESSAGE;
    msg.data.message = sim_voice_text_buf;
    lvgl_send_msg(msg);
    rt_kprintf("sim_voice_say sent: '%s'\n", sim_voice_text_buf);
    return 0;
}
MSH_CMD_EXPORT(sim_voice_say, sim_voice_say <text>... - inject voice transcript into skai widget);

/* ----- device_pager skaibar (right-side per-device) ------------------- */
/* Fake the "voice -> text" transcript into the device_pager skaibar input box
   (which the mic tap opens). No real ASR runs. */
static char pager_say_buf[128];
static int pager_say(int argc, char *argv[])
{
    if (argc < 2) { rt_kprintf("usage: pager_say <text>...\n"); return -1; }
    pager_say_buf[0] = '\0';
    for (int i = 1; i < argc; i++)
    {
        if (i > 1)
            strncat(pager_say_buf, " ",
                    sizeof(pager_say_buf) - strlen(pager_say_buf) - 1);
        strncat(pager_say_buf, argv[i],
                sizeof(pager_say_buf) - strlen(pager_say_buf) - 1);
    }
    extern void device_pager_skaibar_say(const char *text);
    device_pager_skaibar_say(pager_say_buf);
    rt_kprintf("pager_say: '%s'\n", pager_say_buf);
    return 0;
}
MSH_CMD_EXPORT(pager_say, pager_say <text>... - fake voice transcript into device_pager skaibar);

/* Fake the peer device returning skaibar options; they replace the instruction
   titles shown for the current device page. */
static int pager_options(int argc, char *argv[])
{
    if (argc < 2)
    {
        rt_kprintf("usage: pager_options <opt1> [opt2] ...\n");
        return -1;
    }
    extern void device_pager_skaibar_options(int n, const char *const opts[]);
    device_pager_skaibar_options(argc - 1, (const char *const *)&argv[1]);
    rt_kprintf("pager_options: applied %d option(s)\n", argc - 1);
    return 0;
}
MSH_CMD_EXPORT(pager_options, pager_options <opt1> [opt2]... - fake peer-device skaibar options);

/* Seed the account device registry (SkaiWatchSys.device_registry) so device_pager
   has devices to show in the PC sim — no phone streams the real registry here, so
   it is otherwise always empty (the QR empty state). Builds N devices (default 3)
   with ASCII placeholder names (the sim has no CJK glyphs) + a few fake actions
   each; the LAST device is left offline (status 0) so the offline branch is
   exercisable. Ends with device_pager_refresh() to re-render. */
static int pager_seed(int argc, char *argv[])
{
    int n = (argc > 1) ? atoi(argv[1]) : 3;
    if (n < 1) n = 1;
    if (n > MAX_SYNCED_DEVICES) n = MAX_SYNCED_DEVICES;

    static const char *const names[MAX_SYNCED_DEVICES] = {
        "Mac", "iPhone", "PC", "iPad", "Linux Box", "Work PC", "Tablet", "Server"
    };
    static const char *const acts[] = { "Open file", "Play music", "Lock screen" };
    const int nacts = (int)(sizeof(acts) / sizeof(acts[0]));

    T_DEVICE_REGISTRY *reg = &SkaiWatchSys.device_registry;
    memset(reg, 0, sizeof(*reg));
    reg->count = (uint8_t)n;
    for (int i = 0; i < n; i++)
    {
        T_SYNCED_DEVICE *d = &reg->devices[i];
        rt_snprintf(d->id, sizeof(d->id), "fake-device-%04d", i + 1);
        uint8_t ac = (uint8_t)nacts;
        if (ac > MAX_DEFAULT_ACTIONS) ac = MAX_DEFAULT_ACTIONS;
        for (uint8_t j = 0; j < ac; j++)
        {
            rt_strncpy(d->default_actions[j], acts[j],
                       sizeof(d->default_actions[0]) - 1);
            d->default_action_types[j] = (uint8_t)(j % 4); /* spread the category icons */
        }
        d->default_action_count = ac;

        rt_strncpy(SkaiWatchSys.device_name[i], names[i], SYNCED_DEVICE_NAME_LEN - 1);
        SkaiWatchSys.device_status[i] = (i == n - 1) ? 0 : 1; /* last device offline */
    }

    extern void device_pager_refresh(void);
    device_pager_refresh();
    rt_kprintf("pager_seed: %d fake device(s); last offline\n", n);
    return 0;
}
MSH_CMD_EXPORT(pager_seed, pager_seed [N] - seed N fake devices into device_pager (sim));

/* Seed the left-page list the way the phone does -- actions ('/') and a Bot row ('@') --
   each with a preview line (founder 2026-09-30). Then `sim_open_list` and screenshot. */
static int s_seed_sel; /* row to park on after seeding */
static bool s_seed_open = true; /* false: seed only, leave the list closed (so a real drag can open it) */

static void seed_left_async_cb(void *arg)
{
    (void)arg;
    extern void clear_custom_instructions(void);
    extern void add_or_update_custom_instruction(const char *id, const char *title,
                                                 const char *trigger_type, uint32_t interval_sec,
                                                 bool enabled, uint32_t version,
                                                 const char *open_app);
    extern void set_instruction_category(const char *id, char cat);
    extern bool set_instruction_sub(const char *id, const char *sub);
    extern void set_instruction_type_icon(const char *id, const char *ico);
    extern void refresh_custom_instructions(void);
    static const char *const icos[] = {"music", "weather", "generic", NULL};
    static const struct
    {
        const char *id, *title, *sub;
        char cat;
        const char *ico, *app; /* NULL = 沿用 icos[] / 無 openApp */
    } rows[] = {
        {"seed-music", "\xE6\x92\xAD" "\xE6\x94\xBE" "\xE9\x9F\xB3" "\xE6\xA8\x82", "\xE4\xB8\x8A" "\xE6\xAC\xA1" "\xEF\xBC\x9A" "\xE5\xA4\x9C" "\xE7\xA9\xBA" "\xE4\xB8\xAD" "\xE6\x9C\x80" "\xE4\xBA\xAE" "\xE7\x9A\x84" "\xE6\x98\x9F", '/'},
        {"seed-weather", "\xE7\x9C\x8B" "\xE5\xA4\xA9" "\xE6\xB0\xA3", "\xE5\x8F\xB0" "\xE5\x8C\x97" " 27\xC2\xB0" " \xE5\xA4\x9A" "\xE9\x9B\xB2" "\xEF\xBC\x8C" "\xE4\xB8\x8B" "\xE5\x8D\x88" "\xE5\x8F\xAF" "\xE8\x83\xBD" "\xE6\x9C\x89" "\xE9\x9B\xA8", '/'},
        {"seed-lock", "\xE9\x8E\x96" "\xE5\xAE\x9A" "\xE9\x9B\xBB" "\xE8\x85\xA6", "", '/'},
        {"seed-bot", "SkaiBot", "Good morning! Meeting at 10:30", '@', NULL, ""},
        /* 錶上的 app 列:不推描述,內容由錶自己算(步數/鬧鐘)或給一句話用途(手電筒) */
        {"seed-steps", "Steps", "", '/', "watchapp", "exercise"},
        {"seed-flash", "Flashlight", "", '/', "watchapp", "flashlight"},
        {"seed-alarm", "Alarm", "", '/', "watchapp", "alarm"},
        {"seed-timer", "Timer", "", '/', "watchapp", "timer"},
    };
    clear_custom_instructions();
    for (unsigned i = 0; i < sizeof(rows) / sizeof(rows[0]); i++)
    {
        add_or_update_custom_instruction(rows[i].id, rows[i].title, "", 0, false, 0,
                                         rows[i].app != NULL ? rows[i].app : "");
        set_instruction_category(rows[i].id, rows[i].cat);
        set_instruction_sub(rows[i].id, rows[i].sub);
        set_instruction_type_icon(rows[i].id, rows[i].ico != NULL ? rows[i].ico : (i < 4 ? icos[i] : NULL));
    }
    refresh_custom_instructions();
    rt_kprintf("sim_seed_left: %u rows seeded\n", (unsigned)(sizeof(rows) / sizeof(rows[0])));
    if (!s_seed_open)
        return;
    extern void instruction_list_open_browse(void);
    instruction_list_open_browse();
    extern void instruction_list_sim_select(uint8_t idx);
    instruction_list_sim_select((uint8_t)s_seed_sel);
}

/* FinSH runs on its own thread; refresh_custom_instructions() builds LVGL objects and the
   list_items[] array has a single owner (the LVGL thread), so hop over first. */
static int sim_seed_left(int argc, char *argv[])
{
    s_seed_sel = (argc > 1) ? atoi(argv[1]) : 0;
    s_seed_open = !(argc > 2 && strcmp(argv[2], "noopen") == 0);
    lv_async_call(seed_left_async_cb, NULL);
    return 0;
}
MSH_CMD_EXPORT(sim_seed_left, sim_seed_left [row] - seed the left-page list with previews, park on row (sim));

/* 整頁彩色卡片(lv_left_cards.c)單獨在 sim 上畫出來:`sim_cards [起始張]`。 */
#include "lv_left_cards.h"
static int s_sim_cards_start;

static void sim_card_tap(uint8_t idx) { rt_kprintf("sim_cards: tap %u\n", (unsigned)idx); }

static const left_card_t s_sim_card_tbl[] = {
        {"SkaiBot", "今天 AI 與科技新品重點：1. OpenAI 發布 GPT-6，價格只有旗艦的五分之一 2. 另一家暫緩新模型", NULL, 0x1F6F5C,
         {"展開第一項", "全部念給我聽", "晚點再說"}, 3},
        {"播放 sterben音樂", "YouTube Music — sterben音樂", NULL, 0x6B3FA0, {NULL, NULL, NULL}, 0},
        {"這是一個非常非常長的標題用來檢查超過兩行會不會被截斷收尾", "標題超過兩行時最多只留兩行，後面用刪節號", NULL, 0xB5601C, {NULL, NULL, NULL}, 0},
        {"看天氣", "台北 27° 多雲，下午可能有雨，記得帶傘出門", NULL, 0x2F6FB5, {NULL, NULL, NULL}, 0},
        {"鎖定電腦", "", NULL, 0x4A5B78, {NULL, NULL, NULL}, 0},
};
static bool sim_card_get(uint8_t i, left_card_t *out, char *subbuf)
{
    (void)subbuf;
    if (i >= sizeof(s_sim_card_tbl) / sizeof(s_sim_card_tbl[0]))
        return false;
    *out = s_sim_card_tbl[i];
    return true;
}
static void sim_cards_async_cb(void *arg)
{
    (void)arg;
    left_cards_show(lv_layer_top(), sim_card_get, sizeof(s_sim_card_tbl) / sizeof(s_sim_card_tbl[0]),
                    (uint8_t)s_sim_cards_start, sim_card_tap, NULL, NULL, NULL);
}

static int sim_cards(int argc, char *argv[])
{
    s_sim_cards_start = (argc > 1) ? atoi(argv[1]) : 0;
    lv_async_call(sim_cards_async_cb, NULL);
    return 0;
}
MSH_CMD_EXPORT(sim_cards, sim_cards [start] - show the full-page left cards on the sim);

/* Print the CJK font line height behind each font-size index (0..6) — which index is big enough for a card title. */
#include "ui_helper.h"
#include "lv_ext_resource_manager.h"
static void sim_fonts_async_cb(void *arg)
{
    (void)arg;
    rt_kprintf("sim_fonts: system font_size=%d\n", (int)SkaiWatchSys.font_size);
    for (int i = 0; i <= 6; i++)
    {
        const lv_font_t *f = LV_EXT_FONT_GET((uint16_t)i);
        rt_kprintf("sim_fonts: idx %d -> line_height %d\n", i, f ? (int)lv_font_get_line_height(f) : -1);
    }
}
static int sim_fonts(int argc, char *argv[])
{
    (void)argc; (void)argv;
    lv_async_call(sim_fonts_async_cb, NULL);
    return 0;
}
MSH_CMD_EXPORT(sim_fonts, sim_fonts - print line height per font-size index);

/* Freeze the left overlay part-way through its slide: `sim_slide -233` (half way in from the left). */
static int s_sim_slide_tx;
static void sim_slide_async_cb(void *arg)
{
    (void)arg;
    extern void instruction_list_sim_slide(int tx);
    instruction_list_sim_slide(s_sim_slide_tx);
}
static int sim_slide(int argc, char *argv[])
{
    s_sim_slide_tx = (argc > 1) ? atoi(argv[1]) : -233;
    lv_async_call(sim_slide_async_cb, NULL);
    return 0;
}
MSH_CMD_EXPORT(sim_slide, sim_slide [tx] - freeze the left overlay at translate_x (sim));

/* 模擬手機推送 0x46 媒體標題(走 media_title_defer_to_gui,跟真機同一條路)。
   用法:media_fake 歌名 [歌手];media_fake 不帶參數 = 清掉(停止播放)。 */
static int media_fake(int argc, char *argv[])
{
    extern void media_title_defer_to_gui(const uint8_t *payload, uint16_t length);
    char json[160];
    if (argc < 2)
        rt_snprintf(json, sizeof(json), "{\"title\":\"\"}");
    else
        rt_snprintf(json, sizeof(json), "{\"title\":\"%s\",\"artist\":\"%s\"}", argv[1],
                    argc > 2 ? argv[2] : "");
    media_title_defer_to_gui((const uint8_t *)json, (uint16_t)strlen(json));
    rt_kprintf("media_fake -> %s\n", json);
    return 0;
}
MSH_CMD_EXPORT(media_fake, media_fake [title] [artist] - inject phone media title (0x46));

/* ---- BLE HID mouse provider (sim) --------------------------------------
   ble_hid.c is not in the PC sim build (BSP_USING_BLE_HID off), so nothing
   registers control_provider.ble_hid_mouse_*; the PC touchpad page calls
   several of them unguarded and the first tap jumped to address 0. Fill the
   empty slots with no-ops that log button events (not motion - it floods),
   so _sim_regress / dev scripts can see a tap land as a click. */
#include "bloc_control.h"

static void sim_hid_left_press(void)    { rt_kprintf("[sim-hid] left_press\n"); }
static void sim_hid_left_release(void)  { rt_kprintf("[sim-hid] left_release\n"); }
static void sim_hid_left_click(void)    { rt_kprintf("[sim-hid] left_click\n"); }
static void sim_hid_right_press(void)   { rt_kprintf("[sim-hid] right_press\n"); }
static void sim_hid_right_release(void) { rt_kprintf("[sim-hid] right_release\n"); }
static void sim_hid_right_click(void)   { rt_kprintf("[sim-hid] right_click\n"); }
static void sim_hid_move(int8_t dx, int8_t dy) { (void)dx; (void)dy; }
static void sim_hid_scroll(int8_t delta)       { (void)delta; }

static int sim_hid_mouse_provider_init(void)
{
    ControlProvider *p = &control_provider;
    if (!p->ble_hid_mouse_left_press)    p->ble_hid_mouse_left_press = sim_hid_left_press;
    if (!p->ble_hid_mouse_left_release)  p->ble_hid_mouse_left_release = sim_hid_left_release;
    if (!p->ble_hid_mouse_left_click)    p->ble_hid_mouse_left_click = sim_hid_left_click;
    if (!p->ble_hid_mouse_right_press)   p->ble_hid_mouse_right_press = sim_hid_right_press;
    if (!p->ble_hid_mouse_right_release) p->ble_hid_mouse_right_release = sim_hid_right_release;
    if (!p->ble_hid_mouse_right_click)   p->ble_hid_mouse_right_click = sim_hid_right_click;
    if (!p->ble_hid_mouse_move)          p->ble_hid_mouse_move = sim_hid_move;
    if (!p->ble_hid_mouse_wheel_scroll)  p->ble_hid_mouse_wheel_scroll = sim_hid_scroll;
    if (!p->ble_hid_mouse_pan_scroll)    p->ble_hid_mouse_pan_scroll = sim_hid_scroll;
    return 0;
}
INIT_APP_EXPORT(sim_hid_mouse_provider_init);

