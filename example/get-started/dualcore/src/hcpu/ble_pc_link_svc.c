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
 *          {"pick":<row>} = the wearer tapped that row;
 *          {"dict":1|0|2|3} = dictation hold / release / type it / cancel
 *          (pc_dictation.c). The desktop answers with {"dt":"text","fin":0|1}
 *          (or {"dt":"","err":"why"}) on the WRITE characteristic.
 *          The desktop also writes {"np":{"t":title,"a":artist,"p":0|1}} whenever
 *          its now-playing changes (and once on subscribe); {"np":{}} = nothing
 *          playing. The trackpad's media header shows it (lite: never the phone's).
 *   NOTIFY …-1300-… watch→desktop: dictation audio while the mic is held —
 *          [seq][prev lo][prev hi][step idx] + IMA ADPCM nibbles (16 kHz mono,
 *          low nibble first), each packet self-contained (pc_dictation.c).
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
    PC_LINK_AUD_CHAR,
    PC_LINK_AUD_VALUE,
    PC_LINK_AUD_CCCD,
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
    [PC_LINK_AUD_CHAR] = {SERIAL_UUID_16(ATT_DECL_CHARACTERISTIC), PERM(RD, ENABLE), 0, 0},
    [PC_LINK_AUD_VALUE] = {PC_LINK_UUID(0x13),
                           PERM(RD, ENABLE) | PERM(NTF, ENABLE),
                           PERM(UUID_LEN, UUID_128) | PERM(RI, ENABLE),
                           PC_LINK_CHAR_MAX_LEN},
    [PC_LINK_AUD_CCCD] = {SERIAL_UUID_16(ATT_DESC_CLIENT_CHAR_CFG),
                          PERM(RD, ENABLE) | PERM(WRITE_REQ, ENABLE), PERM(RI, ENABLE), 2},
};

static uint8_t g_pc_link_svc_uuid[ATT_UUID_128_LEN] = PC_LINK_UUID(0x10);
static sibles_hdl g_pc_link_hdl;
static volatile uint8_t s_pc_link_conn = 0xFF; /* the connection that subscribed */
static volatile bool s_pc_link_audio_on;       /* the app subscribed to the audio char */
static volatile uint16_t s_pc_link_mtu = 23;   /* that connection's ATT MTU */
static uint8_t s_mtu_conn = 0xFF;              /* last MTU exchange (may precede the CCCD) */
static uint16_t s_mtu_value = 23;
static uint8_t *s_pc_link_buf;
static uint16_t s_pc_link_len;

/* The desktop app went away: fold the computer's now-playing header. */
static void pc_link_np_clear(void)
{
    static const char empty[] = "{\"np\":{}}";
    pc_link_post_now_playing_json((const uint8_t *)empty, sizeof(empty) - 1);
}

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
        /* Dictation text ({"dt":…}), now playing ({"np":…}) vs the window list
           ({"name":…}). */
        if (s_pc_link_len >= 5 && rt_memcmp(s_pc_link_buf, "{\"dt\"", 5) == 0)
            pc_dictation_post_json(s_pc_link_buf, s_pc_link_len);
        else if (s_pc_link_len >= 5 && rt_memcmp(s_pc_link_buf, "{\"np\"", 5) == 0)
            pc_link_post_now_playing_json(s_pc_link_buf, s_pc_link_len);
        else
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
        if (on)
            s_pc_link_mtu = (conn_idx == s_mtu_conn) ? s_mtu_value : 23;
        else
        {
            s_pc_link_audio_on = false;
            pc_link_np_clear(); /* the app left: its song is no longer known */
        }
        LOG_I("pc-link: desktop app %s (conn %d, mtu %d)", on ? "subscribed" : "unsubscribed",
              conn_idx, s_pc_link_mtu);
        break;
    }
    case PC_LINK_AUD_CCCD:
        s_pc_link_audio_on = para->len >= 1 && (para->value[0] & 0x01);
        LOG_I("pc-link: audio %s (conn %d)", s_pc_link_audio_on ? "on" : "off", conn_idx);
        break;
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
#if TP_LATENCY_BENCH
    {
        extern void tp_diag_svc_init(void);
        tp_diag_svc_init();
    }
#endif
}

#if TP_LATENCY_BENCH
/* Bench builds only (pc_link.h): a second, separate service so a test script on
   the computer can use it while the desktop app holds the PC-link service open
   exclusively. GUIDs 00004350-0000-2000/2100/2200-454c-42494c464953.
     WRITE 2100: one command byte for tp_bench_cmd() ('g' run, 'x' leave pad).
     READ  2200: tp_bench_status() JSON. */
enum tp_diag_att_list
{
    TP_DIAG_SVC,
    TP_DIAG_WR_CHAR,
    TP_DIAG_WR_VALUE,
    TP_DIAG_RD_CHAR,
    TP_DIAG_RD_VALUE,
    TP_DIAG_ATT_NB
};

static struct attm_desc_128 tp_diag_att_db[] = {
    [TP_DIAG_SVC] = {SERIAL_UUID_16(ATT_DECL_PRIMARY_SERVICE), PERM(RD, ENABLE), 0, 0},
    [TP_DIAG_WR_CHAR] = {SERIAL_UUID_16(ATT_DECL_CHARACTERISTIC), PERM(RD, ENABLE), 0, 0},
    [TP_DIAG_WR_VALUE] = {PC_LINK_UUID(0x21),
                          PERM(WRITE_REQ, ENABLE) | PERM(WRITE_COMMAND, ENABLE),
                          PERM(UUID_LEN, UUID_128) | PERM(RI, ENABLE), 16},
    [TP_DIAG_RD_CHAR] = {SERIAL_UUID_16(ATT_DECL_CHARACTERISTIC), PERM(RD, ENABLE), 0, 0},
    [TP_DIAG_RD_VALUE] = {PC_LINK_UUID(0x22), PERM(RD, ENABLE),
                          PERM(UUID_LEN, UUID_128) | PERM(RI, ENABLE), 400},
};
static uint8_t g_tp_diag_uuid[ATT_UUID_128_LEN] = PC_LINK_UUID(0x20);
static sibles_hdl g_tp_diag_hdl;
static char s_tp_diag_buf[400];

static uint8_t *tp_diag_get_cbk(uint8_t conn_idx, uint8_t idx, uint16_t *len)
{
    (void)conn_idx;
    *len = 0;
    if (idx != TP_DIAG_RD_VALUE)
        return NULL;
    int n = tp_bench_status(s_tp_diag_buf, sizeof(s_tp_diag_buf));
    *len = (uint16_t)(n < 0 ? 0 : (n >= (int)sizeof(s_tp_diag_buf) ? sizeof(s_tp_diag_buf) - 1 : n));
    return (uint8_t *)s_tp_diag_buf;
}

static uint8_t tp_diag_set_cbk(uint8_t conn_idx, sibles_set_cbk_t *para)
{
    (void)conn_idx;
    if (para->idx == TP_DIAG_WR_VALUE && para->len >= 1)
        tp_bench_cmd(para->value[0]);
    return 0;
}

void tp_diag_svc_init(void)
{
    sibles_register_svc_128_t svc;
    svc.att_db = (struct attm_desc_128 *)&tp_diag_att_db;
    svc.num_entry = TP_DIAG_ATT_NB;
    svc.sec_lvl = PERM(SVC_AUTH, UNAUTH) | PERM(SVC_UUID_LEN, UUID_128) | PERM(SVC_MI, DISABLE);
    svc.uuid = g_tp_diag_uuid;
    g_tp_diag_hdl = sibles_register_svc_128(&svc);
    if (g_tp_diag_hdl)
        sibles_register_cbk(g_tp_diag_hdl, tp_diag_get_cbk, tp_diag_set_cbk);
    LOG_W("TPB diag service %s", g_tp_diag_hdl ? "up" : "FAILED");
}
#endif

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

/* Audio thread: one dictation audio packet. False when the app has not
   subscribed to the audio characteristic or the BLE TX queue is full. */
bool ble_pc_link_send_audio(const uint8_t *data, uint16_t len)
{
    uint8_t conn = s_pc_link_conn;
    if (!g_pc_link_hdl || conn == 0xFF || !s_pc_link_audio_on || data == NULL)
        return false;
    sibles_value_t value;
    value.hdl = g_pc_link_hdl;
    value.idx = PC_LINK_AUD_VALUE;
    value.len = len;
    value.value = (uint8_t *)data;
    return sibles_write_value(conn, &value) == len;
}

/* Largest notification the desktop app's link carries (ATT MTU - 3). */
uint16_t ble_pc_link_max_payload(void)
{
    uint16_t mtu = s_pc_link_mtu;
    if (mtu > PC_LINK_CHAR_MAX_LEN + 3)
        mtu = PC_LINK_CHAR_MAX_LEN + 3;
    return mtu < 23 ? 20 : (uint16_t)(mtu - 3);
}

/* The desktop app is listening (it can transcribe). Any thread. */
bool ble_pc_link_app_ready(void)
{
    return s_pc_link_conn != 0xFF && s_pc_link_audio_on;
}

/* -------------------------------------------------------------------------- */
/* computer OS — read the peer's Device Information manufacturer name           */
/* -------------------------------------------------------------------------- */
/* The multitask shortcut differs per OS (Win+Tab vs Mission Control) and a Mac
   has no desktop app to say what it is. A Mac's GATT server exposes Device
   Information with manufacturer "Apple Inc."; a Windows host exposes no DIS.
   So on every encrypted link the watch reads it: found + Apple = macOS,
   anything else = Windows. One lookup at a time (the BLE task serialises
   them; a second link that encrypts mid-lookup is simply not checked). */
static struct
{
    uint8_t conn;       /* 0xFF = idle */
    uint16_t start, end;
    uint16_t value_hdl; /* manufacturer name value */
    uint16_t remote;    /* sibles_register_remote_svc handle (index, may be 0) */
    bool registered;
} s_dis = {.conn = 0xFF};

extern bool ble_app_link_is_phone(uint8_t conn_idx);

static int dis_gattc_handler(uint16_t event_id, uint8_t *data, uint16_t len);

static void dis_done(void)
{
    if (s_dis.registered)
        sibles_unregister_remote_svc(s_dis.conn, s_dis.start, s_dis.end, dis_gattc_handler);
    rt_memset(&s_dis, 0, sizeof(s_dis));
    s_dis.conn = 0xFF;
}

static int dis_gattc_handler(uint16_t event_id, uint8_t *data, uint16_t len)
{
    (void)len;
    if (event_id == SIBLES_REGISTER_REMOTE_SVC_RSP)
    {
        sibles_register_remote_svc_rsp_t *rsp = (sibles_register_remote_svc_rsp_t *)data;
        sibles_read_remote_value_req_t req = {.read_type = SIBLES_READ, .handle = s_dis.value_hdl};
        if (rsp->status != HL_ERR_NO_ERROR ||
            sibles_read_remote_value(s_dis.remote, rsp->conn_idx, &req) != 0)
            dis_done();
    }
    else if (event_id == SIBLES_READ_REMOTE_VALUE_RSP)
    {
        sibles_read_remote_value_rsp_t *rsp = (sibles_read_remote_value_rsp_t *)data;
        if (rsp->handle != s_dis.value_hdl)
            return 0;
        bool apple = rsp->length >= 5 && rt_memcmp(rsp->value, "Apple", 5) == 0;
        LOG_I("conn %d manufacturer '%.*s' -> %s", rsp->conn_idx, (int)rsp->length, rsp->value,
              apple ? "mac" : "windows");
        pc_link_set_peer_os(rsp->conn_idx, apple ? PC_OS_MAC : PC_OS_WINDOWS);
        dis_done();
    }
    return 0;
}

static void dis_on_search_rsp(sibles_svc_search_rsp_t *rsp)
{
    uint16_t svc_uuid = ATT_SVC_DEVICE_INFO;
    if (rsp->conn_idx != s_dis.conn || rsp->search_svc_len != ATT_UUID_16_LEN ||
            rt_memcmp(rsp->search_uuid, &svc_uuid, ATT_UUID_16_LEN) != 0)
        return; /* someone else's search */
    if (rsp->result != HL_ERR_NO_ERROR || rsp->svc == NULL)
    {
        LOG_I("conn %d has no Device Information -> windows", rsp->conn_idx);
        pc_link_set_peer_os(rsp->conn_idx, PC_OS_WINDOWS);
        dis_done();
        return;
    }

    uint16_t manuf_uuid = ATT_CHAR_MANUF_NAME;
    sibles_svc_search_char_t *chara = (sibles_svc_search_char_t *)rsp->svc->att_db;
    for (uint32_t i = 0; i < rsp->svc->char_count; i++)
    {
        if (chara->uuid_len == ATT_UUID_16_LEN && rt_memcmp(chara->uuid, &manuf_uuid, ATT_UUID_16_LEN) == 0)
            s_dis.value_hdl = chara->pointer_hdl;
        chara = (sibles_svc_search_char_t *)((uint8_t *)chara + sizeof(sibles_svc_search_char_t) +
                                             chara->desc_count * sizeof(struct sibles_disc_char_desc_ind));
    }
    if (s_dis.value_hdl == 0)
    {
        dis_done();
        return;
    }
    s_dis.start = rsp->svc->hdl_start;
    s_dis.end = rsp->svc->hdl_end;
    s_dis.remote = sibles_register_remote_svc(rsp->conn_idx, s_dis.start, s_dis.end, dis_gattc_handler);
    if (s_dis.remote == SIBLES_ERROR_REMOTE_HANDLE)
        dis_done();
    else
        s_dis.registered = true;
}

static void dis_start(uint8_t conn_idx)
{
    /* The phone is not a computer; its OS never picks a shortcut. */
    if (s_dis.conn != 0xFF || ble_app_link_is_phone(conn_idx))
        return;
    uint16_t svc_uuid = ATT_SVC_DEVICE_INFO;
    s_dis.conn = conn_idx;
    if (sibles_search_service(conn_idx, ATT_UUID_16_LEN, (uint8_t *)&svc_uuid) != 0)
        dis_done();
}

/* Connection events for this service only. */
static int ble_pc_link_svc_event_handler(uint16_t event_id, uint8_t *data, uint16_t len,
                                         uint32_t context)
{
    (void)len;
    (void)context;
    switch (event_id)
    {
    case SIBLES_SEARCH_SVC_RSP:
        dis_on_search_rsp((sibles_svc_search_rsp_t *)data);
        break;
    case SIBLES_MTU_EXCHANGE_IND:
    {
        sibles_mtu_exchange_ind_t *ind = (sibles_mtu_exchange_ind_t *)data;
        s_mtu_conn = ind->conn_idx;
        s_mtu_value = ind->mtu;
        if (ind->conn_idx == s_pc_link_conn)
            s_pc_link_mtu = ind->mtu;
        break;
    }
    case BLE_GAP_ENCRYPT_IND:
    {
        dis_start(((ble_gap_encrypt_ind_t *)data)->conn_idx);
#ifdef BLE_SVC_CHG_ENABLE
        /* A bonded computer caches our GATT table and never re-reads it, so a
           watch flashed with this service stays invisible to the desktop app.
           Announce just this service's range on every encrypted link: clients
           that already know it re-read its few attributes; the phone apps lose
           nothing they use. */
        ble_gap_encrypt_ind_t *ind = (ble_gap_encrypt_ind_t *)data;
        if (g_pc_link_hdl)
            sibles_send_svc_changed_ind(ind->conn_idx, sibles_get_gatt_handle(g_pc_link_hdl, 0),
                                        sibles_get_gatt_handle(g_pc_link_hdl, PC_LINK_ATT_NB - 1));
#if TP_LATENCY_BENCH
        if (g_tp_diag_hdl)
            sibles_send_svc_changed_ind(ind->conn_idx, sibles_get_gatt_handle(g_tp_diag_hdl, 0),
                                        sibles_get_gatt_handle(g_tp_diag_hdl, TP_DIAG_ATT_NB - 1));
#endif
#endif
        break;
    }
    case BLE_GAP_DISCONNECTED_IND:
    {
        ble_gap_disconnected_ind_t *ind = (ble_gap_disconnected_ind_t *)data;
        if (ind->conn_idx == s_dis.conn)
            dis_done();
        pc_link_set_peer_os(ind->conn_idx, PC_OS_WINDOWS);
        if (ind->conn_idx == s_mtu_conn)
            s_mtu_conn = 0xFF;
        if (ind->conn_idx == s_pc_link_conn)
        {
            s_pc_link_conn = 0xFF; /* the desktop app's link is gone */
            s_pc_link_audio_on = false;
            pc_link_np_clear();
        }
        break;
    }
    default:
        break;
    }
    return 0;
}
BLE_EVENT_REGISTER(ble_pc_link_svc_event_handler, NULL);
