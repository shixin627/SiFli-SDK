/**
 * @file ble_pc_link_svc.c
 * @brief Lite watch OS: the PC-link GATT service (ADR-0022 §5) — the Skaiwalk
 *        desktop app's data channel on the same BLE link the computer uses for
 *        HID. Transport only: the window list JSON goes to pc_link.c, and
 *        pc_link.c's requests / picks come back out through ble_pc_link_send().
 */
#include <rtthread.h>
#include <string.h>
#include "bf0_ble_gap.h"
#include "bf0_sibles.h"
#include "bf0_ble_gatt.h"
#include "pc_link.h"

#define DBG_TAG "pc_link.svc"
#define DBG_LVL DBG_LOG
#include <rtdbg.h>

#define SERIAL_UUID_16(x) {((uint8_t)((x) & 0xff)), ((uint8_t)((x) >> 8))}

/********************** PC-link service (lite OS, ADR-0022 §5) **********************
 * The computer drives the watch as a BLE HID touchpad; HID carries no data, so
 * the Skaiwalk desktop app opens this small service on the SAME link to fill
 * the watch's computer-window page — no phone, no cloud relay.
 *   WRITE  …-1100-… desktop→watch: the window list JSON
 *          ({"name","os":"win"|"mac","t":[[title,app],…]}), in chunks:
 *          byte 0 = flags (bit0 first chunk, bit1 last chunk), then UTF-8 bytes.
 *   NOTIFY …-1200-… watch→desktop: {"req":1} = page opened, send a list;
 *          {"pick":<row>} = the wearer tapped that row.
 * Its own service (not the phone's): subscribing the phone service marks the
 * phone as connected, which the computer must never do.
 * GUIDs (as Windows/Android print them): service 00004350-0000-1000-454c-42494c464953,
 * write 00004350-0000-1100-…, notify 00004350-0000-1200-…. */
#define PC_LINK_UUID(b9)                                                       \
    {0x53, 0x49, 0x46, 0x4C, 0x49, 0x42, 0x4C, 0x45,                           \
     0x00, (b9), 0x00, 0x00, 0x50, 0x43, 0x00, 0x00}
#define PC_LINK_CHAR_MAX_LEN 512
#define PC_LINK_MSG_MAX 4096

enum pc_link_att_list
{
    PC_LINK_SVC,
    PC_LINK_WR_CHAR,
    PC_LINK_WR_VALUE,
    PC_LINK_NTF_CHAR,
    PC_LINK_NTF_VALUE,
    PC_LINK_NTF_CCCD,
    PC_LINK_ATT_NB
};

static struct attm_desc_128 pc_link_att_db[] = {
    [PC_LINK_SVC] = {SERIAL_UUID_16(ATT_DECL_PRIMARY_SERVICE), PERM(RD, ENABLE), 0, 0},
    [PC_LINK_WR_CHAR] = {SERIAL_UUID_16(ATT_DECL_CHARACTERISTIC), PERM(RD, ENABLE), 0, 0},
    [PC_LINK_WR_VALUE] = {PC_LINK_UUID(0x11),
                          PERM(WRITE_REQ, ENABLE) | PERM(WRITE_COMMAND, ENABLE),
                          PERM(UUID_LEN, UUID_128) | PERM(RI, ENABLE),
                          PC_LINK_CHAR_MAX_LEN},
    [PC_LINK_NTF_CHAR] = {SERIAL_UUID_16(ATT_DECL_CHARACTERISTIC), PERM(RD, ENABLE), 0, 0},
    [PC_LINK_NTF_VALUE] = {PC_LINK_UUID(0x12),
                           PERM(RD, ENABLE) | PERM(NTF, ENABLE),
                           PERM(UUID_LEN, UUID_128) | PERM(RI, ENABLE),
                           PC_LINK_CHAR_MAX_LEN},
    [PC_LINK_NTF_CCCD] = {SERIAL_UUID_16(ATT_DESC_CLIENT_CHAR_CFG),
                          PERM(RD, ENABLE) | PERM(WRITE_REQ, ENABLE), PERM(RI, ENABLE), 2},
};

static uint8_t g_pc_link_svc_uuid[ATT_UUID_128_LEN] = PC_LINK_UUID(0x10);
static sibles_hdl g_pc_link_hdl;
static volatile uint8_t s_pc_link_conn = 0xFF; /* the connection that subscribed */
static uint8_t *s_pc_link_buf;
static uint16_t s_pc_link_len;

static uint8_t *pc_link_get_cbk(uint8_t conn_idx, uint8_t idx, uint16_t *len)
{
    (void)conn_idx;
    (void)idx;
    *len = 0;
    return NULL;
}

static void pc_link_rx_chunk(const uint8_t *data, uint16_t len)
{
    if (len < 1)
        return;
    uint8_t flags = data[0];
    if (flags & 0x01)
        s_pc_link_len = 0; /* first chunk: start over */
    if (!s_pc_link_buf)
        s_pc_link_buf = (uint8_t *)rt_malloc(PC_LINK_MSG_MAX);
    if (!s_pc_link_buf)
        return;
    uint16_t n = len - 1;
    if (s_pc_link_len + n > PC_LINK_MSG_MAX)
    {
        LOG_W("pc-link: message over %d bytes dropped", PC_LINK_MSG_MAX);
        s_pc_link_len = 0;
        return;
    }
    rt_memcpy(s_pc_link_buf + s_pc_link_len, data + 1, n);
    s_pc_link_len += n;
    if (flags & 0x02)
    {
        pc_link_post_tasks_json(s_pc_link_buf, s_pc_link_len);
        s_pc_link_len = 0;
    }
}

static uint8_t pc_link_set_cbk(uint8_t conn_idx, sibles_set_cbk_t *para)
{
    switch (para->idx)
    {
    case PC_LINK_WR_VALUE:
        pc_link_rx_chunk(para->value, para->len);
        break;
    case PC_LINK_NTF_CCCD:
    {
        bool on = para->len >= 1 && (para->value[0] & 0x01);
        s_pc_link_conn = on ? conn_idx : 0xFF;
        LOG_I("pc-link: desktop app %s (conn %d)", on ? "subscribed" : "unsubscribed", conn_idx);
        break;
    }
    default:
        break;
    }
    return 0;
}

void ble_pc_link_svc_init(void)
{
    sibles_register_svc_128_t svc;
    svc.att_db = (struct attm_desc_128 *)&pc_link_att_db;
    svc.num_entry = PC_LINK_ATT_NB;
    /* Encrypted link required (the computer is bonded for HID anyway). */
    svc.sec_lvl = PERM(SVC_AUTH, UNAUTH) | PERM(SVC_UUID_LEN, UUID_128) | PERM(SVC_MI, DISABLE);
    svc.uuid = g_pc_link_svc_uuid;
    g_pc_link_hdl = sibles_register_svc_128(&svc);
    if (g_pc_link_hdl)
        sibles_register_cbk(g_pc_link_hdl, pc_link_get_cbk, pc_link_set_cbk);
}

/* GUI thread (pc_link.c): one JSON message to the desktop app. False when no app
   is listening — the page then keeps its "open the desktop app" line. */
bool ble_pc_link_send(const char *json)
{
    uint8_t conn = s_pc_link_conn;
    if (!g_pc_link_hdl || conn == 0xFF || json == NULL)
        return false;
    sibles_value_t value;
    value.hdl = g_pc_link_hdl;
    value.idx = PC_LINK_NTF_VALUE;
    value.len = (uint16_t)strlen(json);
    value.value = (uint8_t *)json;
    int ret = sibles_write_value(conn, &value);
    LOG_I("pc-link -> %s (%d)", json, ret);
    return ret == value.len;
}

/* Connection events for this service only. */
static int ble_pc_link_svc_event_handler(uint16_t event_id, uint8_t *data, uint16_t len,
                                         uint32_t context)
{
    (void)len;
    (void)context;
    switch (event_id)
    {
#ifdef BLE_SVC_CHG_ENABLE
    case BLE_GAP_ENCRYPT_IND:
    {
        /* A bonded computer caches our GATT table and never re-reads it, so a
           watch flashed with this service stays invisible to the desktop app.
           Announce just this service's range on every encrypted link: clients
           that already know it re-read its few attributes; the phone apps lose
           nothing they use. */
        ble_gap_encrypt_ind_t *ind = (ble_gap_encrypt_ind_t *)data;
        if (g_pc_link_hdl)
            sibles_send_svc_changed_ind(ind->conn_idx, sibles_get_gatt_handle(g_pc_link_hdl, 0),
                                        sibles_get_gatt_handle(g_pc_link_hdl, PC_LINK_ATT_NB - 1));
        break;
    }
#endif
    case BLE_GAP_DISCONNECTED_IND:
    {
        ble_gap_disconnected_ind_t *ind = (ble_gap_disconnected_ind_t *)data;
        if (ind->conn_idx == s_pc_link_conn)
            s_pc_link_conn = 0xFF; /* the desktop app's link is gone */
        break;
    }
    default:
        break;
    }
    return 0;
}
BLE_EVENT_REGISTER(ble_pc_link_svc_event_handler, NULL);
