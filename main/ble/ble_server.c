#include "ble_server.h"
#include "ble_ota.h"
#include "ble_appchan.h"
#include "bthome.h"
#include "can_filter.h"
#include "can_manager.h"
#include "can_interface.h"
#include "vehicle_control.h"
#include "esp_app_desc.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/ble_att.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include <string.h>

// Provided by the NimBLE store/config component (NVS-backed bond storage).
void ble_store_config_init(void);

static const char *TAG = "ble";

#define DEVICE_NAME "DashKit"

// DashPilot BLE UUIDs
// Service:        CADA0000-CA00-B1E0-B0D6-C000AA0100A1
// Characteristic: CADA0001-CA00-B1E0-B0D6-C000AA0100A1
static const ble_uuid128_t s_svc_uuid = BLE_UUID128_INIT(
    0xA1, 0x00, 0x01, 0xAA, 0x00, 0xC0, 0xD6, 0xB0,
    0xE0, 0xB1, 0x00, 0xCA, 0x00, 0x00, 0xDA, 0xCA
);

static const ble_uuid128_t s_chr_uuid = BLE_UUID128_INIT(
    0xA1, 0x00, 0x01, 0xAA, 0x00, 0xC0, 0xD6, 0xB0,
    0xE0, 0xB1, 0x00, 0xCA, 0x01, 0x00, 0xDA, 0xCA
);

// CAN filter characteristic (write):
//   CADA0002-CA00-B1E0-B0D6-C000AA0100A1
// Wire format: [bus][num_addrs][addr_LE32]*  repeated per bus.
// Empty write clears the filter.
static const ble_uuid128_t s_filter_uuid = BLE_UUID128_INIT(
    0xA1, 0x00, 0x01, 0xAA, 0x00, 0xC0, 0xD6, 0xB0,
    0xE0, 0xB1, 0x00, 0xCA, 0x02, 0x00, 0xDA, 0xCA
);

// Vehicle control characteristic (write):
//   CADA0004-CA00-B1E0-B0D6-C000AA0100A1
// Wire format (one command per write):
//   [opcode][value_lo][value_hi?]
//   opcode: vehicle_control_opcode_t (see vehicle_control.h)
//   value:  1 or 2 bytes, little-endian raw signal value
static const ble_uuid128_t s_control_uuid = BLE_UUID128_INIT(
    0xA1, 0x00, 0x01, 0xAA, 0x00, 0xC0, 0xD6, 0xB0,
    0xE0, 0xB1, 0x00, 0xCA, 0x04, 0x00, 0xDA, 0xCA
);

// Firmware version characteristic (read):
//   CADA0005-CA00-B1E0-B0D6-C000AA0100A1
// Returns the running firmware version string (esp_app_desc_t.version, set
// from version.txt at build time). Plain read (no encryption) so the app can
// query the version even before bonding, to decide whether an OTA is needed.
static const ble_uuid128_t s_version_uuid = BLE_UUID128_INIT(
    0xA1, 0x00, 0x01, 0xAA, 0x00, 0xC0, 0xD6, 0xB0,
    0xE0, 0xB1, 0x00, 0xCA, 0x05, 0x00, 0xDA, 0xCA
);

// Up to MAX_CONNS phones may hold a connection so a stale link can't lock out
// a working phone. Only the "active" one gets the CAN stream and may send
// commands: see update_active for which one that is.
#define MAX_CONNS CONFIG_BT_NIMBLE_MAX_CONNECTIONS

typedef struct {
    uint16_t handle;           // BLE_HS_CONN_HANDLE_NONE = slot free
    bool     encrypted;
    bool     subscribed;
    bool     peer_was_bonded;  // peer had a stored bond at CONNECT
    bool     in_window;        // connected while a pairing window was open: may pair even if the
                               // window closes before the phone's owner taps Pair
    bool     ping_seen;
    bool     pending_connect;  // opened by PAIRING_COMPLETE before CONNECT
    uint32_t last_ping_s;      // seconds: 32-bit access is atomic on Xtensa
    uint32_t connected_s;
    uint32_t sub_seq;          // global order of the last subscribe, 0 = never
    uint32_t screen_until_s;   // Xenon on screen on this phone until then (VC_CMD_XENON_SCREEN), 0 = not
    uint32_t screen_seq;       // global order of the last "just opened", 0 = never on this link
    int8_t   rssi;             // smoothed signal, valid once rssi_known
    bool     rssi_known;
    uint8_t  stronger_checks;  // checks in a row this link was MUCH_STRONGER_DB above the active one
} conn_slot_t;

static conn_slot_t s_conns[MAX_CONNS];
static void update_pairing_policy(void);
static uint32_t    s_sub_seq_counter = 0;
static uint32_t    s_screen_seq_counter = 0;

// Which phone gets the readings (update_active). Xenon refreshes "on screen"
// every ~15 s; a phone in a bag never takes the readings by reconnecting, unless
// it stays this much nearer than the phone that has them for STRONGER_CHECKS
// link checks (the car drove off with it while the other phone stayed indoors).
// In the car phones read -39..-63 dBm, indoors -68..-92 (17 Dec 2026 logs).
#define SCREEN_HOLD_S     40
#define MUCH_STRONGER_DB  20
#define STRONGER_CHECKS   3
static volatile uint16_t s_active_handle = BLE_HS_CONN_HANDLE_NONE;
static uint16_t s_chr_val_handle;

// A connection that has not established encryption within this time is dropped,
// so an unknown device cannot squat on a connection slot.
#define SEC_TIMEOUT_S 30

// App-level keepalive: the app pings every ~15 s; after the first ping (so
// pre-ping app versions are unaffected) a link is dropped after
// KEEPALIVE_TIMEOUT_S of silence, freeing its slot from dead apps.
#define KEEPALIVE_TIMEOUT_S  60
#define CONN_CHECK_S         5
static esp_timer_handle_t s_conn_check_timer = NULL;

// CAN data gets buffers of its own (19 Dec 2026). Every small NimBLE allocation, the
// reply to a phone's write included, comes from the first msys pool (12 blocks of
// 256 B), and a CAN batch took up to 3 of them. While the radio was busy the batches
// queued up holding all 12; NimBLE then had nothing to build a reply in and sent none
// (ble_att_svr_tx_rsp), and iOS dropped the link 30 s later, its ATT timeout: 25-50
// drops a day in the logs since 15 Dec, each 30 s after a write the box never
// answered. Now a batch takes one block of this pool, and while all are queued the
// batch is skipped: the car sends each value again many times a second. The scroll
// wheel's ticks it doesn't: main.c keeps those for the next batch (wheel_hold.h).
#if MYNEWT_VAL(BLE_CONTROLLER)
#error "CAN notify buffers assume a host-only NimBLE (no ble_mbuf_hdr user header)"
#endif
#define CAN_TX_BLOCKS    4    // each also holds one msys block (the ATT header), so 8 of 12 stay free
#define CAN_TX_LEADING   32   // room for the ATT, L2CAP and HCI headers in front
#define CAN_TX_DATA_MAX  512  // ble_buf in main.c: no batch is longer
#define CAN_TX_BLOCK_SZ  (sizeof(struct os_mbuf) + sizeof(struct os_mbuf_pkthdr) \
                          + CAN_TX_LEADING + CAN_TX_DATA_MAX)
static os_membuf_t s_can_tx_mem[OS_MEMPOOL_SIZE(CAN_TX_BLOCKS, CAN_TX_BLOCK_SZ)];
static struct os_mempool s_can_tx_mempool;
static struct os_mbuf_pool s_can_tx_pool;
static bool s_can_tx_ready = false;
static volatile uint32_t s_can_tx_skipped = 0;   // batches skipped, link busy
static uint32_t s_can_tx_skipped_logged = 0;

// Pairing mode gates the creation of NEW bonds. When false, a device that is
// not already bonded cannot pair (its fresh bond is torn down at ENC_CHANGE),
// and a bonded peer may pair again only from a private address resolved with
// its stored IRK (see BLE_GAP_EVENT_REPEAT_PAIRING). It is true only when no
// bonds exist yet (first-time setup) or during a window opened on command by an
// already-paired device.
#define PAIRING_WINDOW_S   120
static bool               s_pairing_mode = false;
static esp_timer_handle_t s_pairing_timer = NULL;

// Static-random address persisted by a factory reset; applied at on_sync.
#define NVS_NS_BLE_ADDR   "ble_addr"
#define NVS_KEY_BLE_ADDR  "addr"
static uint8_t s_own_addr_type = BLE_OWN_ADDR_PUBLIC;

// ---------------------------------------------------------------------------
// GAP event handling
// ---------------------------------------------------------------------------
static void start_advertising(void);

// Number of bonds currently persisted in the NVS key store.
static int bond_count(void)
{
    int count = 0;
    ble_store_util_count(BLE_STORE_OBJ_TYPE_PEER_SEC, &count);
    return count;
}

// True if this peer identity address has a bond in the NVS key store. The
// controller resolves RPAs of bonded peers before CONNECT, so peer_id_addr is
// the identity address whenever we hold the peer's IRK.
static bool peer_is_bonded(const ble_addr_t *peer_id_addr)
{
    ble_addr_t peers[CONFIG_BT_NIMBLE_MAX_BONDS];
    int n = 0;
    if (ble_store_util_bonded_peers(peers, &n, CONFIG_BT_NIMBLE_MAX_BONDS) != 0) {
        return false;
    }
    for (int i = 0; i < n; i++) {
        if (ble_addr_cmp(&peers[i], peer_id_addr) == 0) {
            return true;
        }
    }
    return false;
}

// True if the peer connected on a resolvable private address that we resolved
// to its identity with the IRK we stored when it bonded. Making such an address
// takes that IRK, so the peer is the phone that bonded, not a copy of its
// identity address. Unresolved, the over-the-air and identity addresses match.
static bool came_in_on_resolved_rpa(const struct ble_gap_conn_desc *desc)
{
    const ble_addr_t *ota = &desc->peer_ota_addr;
    return ota->type == BLE_ADDR_RANDOM
        && (ota->val[5] & 0xc0) == 0x40
        && ble_addr_cmp(ota, &desc->peer_id_addr) != 0;
}

// Key-store overflow policy. Outside pairing mode a new bond is rejected at
// ENC_CHANGE anyway, but its keys are written before that; evicting the
// oldest bond to make room for them would let a stranger push out every
// paired phone one pairing attempt at a time. So only evict while pairing
// mode is open; otherwise the write fails and nothing is stored.
static int store_status_cb(struct ble_store_status_event *event, void *arg)
{
    if (event->event_code == BLE_STORE_EVENT_OVERFLOW && !s_pairing_mode) {
        switch (event->overflow.obj_type) {
        case BLE_STORE_OBJ_TYPE_OUR_SEC:
        case BLE_STORE_OBJ_TYPE_PEER_SEC:
        case BLE_STORE_OBJ_TYPE_PEER_ADDR:
            ESP_LOGW(TAG, "Bond store full and not in pairing mode; not evicting");
            return BLE_HS_ESTORE_CAP;
        default:
            break;
        }
    }
    return ble_store_util_status_rr(event, arg);
}

static uint32_t now_s(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000000);
}

static conn_slot_t *slot_by_handle(uint16_t handle)
{
    if (handle == BLE_HS_CONN_HANDLE_NONE) {
        return NULL;
    }
    for (int i = 0; i < MAX_CONNS; i++) {
        if (s_conns[i].handle == handle) {
            return &s_conns[i];
        }
    }
    return NULL;
}

static conn_slot_t *slot_alloc(void)
{
    for (int i = 0; i < MAX_CONNS; i++) {
        if (s_conns[i].handle == BLE_HS_CONN_HANDLE_NONE) {
            return &s_conns[i];
        }
    }
    return NULL;
}

static void slot_open(conn_slot_t *slot, uint16_t handle)
{
    struct ble_gap_conn_desc desc;
    slot->handle = handle;
    slot->encrypted = false;
    slot->subscribed = false;
    slot->peer_was_bonded = ble_gap_conn_find(handle, &desc) == 0
                         && peer_is_bonded(&desc.peer_id_addr);
    slot->in_window = s_pairing_mode;
    slot->ping_seen = false;
    slot->pending_connect = false;
    slot->last_ping_s = 0;
    slot->connected_s = now_s();
    slot->sub_seq = 0;
    slot->screen_until_s = 0;
    slot->screen_seq = 0;
    slot->rssi = 0;
    slot->rssi_known = false;
    slot->stronger_checks = 0;
}

static int conn_count(void)
{
    int n = 0;
    for (int i = 0; i < MAX_CONNS; i++) {
        if (s_conns[i].handle != BLE_HS_CONN_HANDLE_NONE) {
            n++;
        }
    }
    return n;
}

static bool slot_live(const conn_slot_t *s)
{
    return s->handle != BLE_HS_CONN_HANDLE_NONE && s->encrypted && s->subscribed;
}

static bool slot_on_screen(const conn_slot_t *s, uint32_t t)
{
    return s->screen_until_s != 0 && t < s->screen_until_s;
}

// Reads the link's signal into a running average (the radio's last packet).
static void read_rssi(conn_slot_t *s)
{
    int8_t r;
    if (s->handle == BLE_HS_CONN_HANDLE_NONE || ble_gap_conn_rssi(s->handle, &r) != 0 || r >= 0) {
        return;
    }
    s->rssi = s->rssi_known ? (int8_t)((3 * s->rssi + r) / 4) : r;
    s->rssi_known = true;
}

// a nearer than b: a known signal beats an unknown one; equal → the later subscriber.
static bool nearer(const conn_slot_t *a, const conn_slot_t *b)
{
    if (a->rssi_known != b->rssi_known) {
        return a->rssi_known;
    }
    if (a->rssi_known && a->rssi != b->rssi) {
        return a->rssi > b->rssi;
    }
    return a->sub_seq > b->sub_seq;
}

// One phone at a time gets the readings (encrypted and subscribed links only):
// 1. A phone showing Xenon beats one that isn't; between two, the one opened
//    last (value 2), so opening Xenon takes them and reconnects don't swap them.
// 2. Otherwise the phone that has them keeps them. Before 17 Dec 2026 the last
//    to subscribe won, and every reconnect resubscribes: Shanti's phone in the
//    house took the readings each time the car came home, blanking the dash
//    beside the box for 20-30 s. Only a phone much nearer for a while takes over.
// 3. When the phone with them goes, the nearest of the rest.
// An install keeps its phone: the update's status goes to the active link.
static void update_active(void)
{
    uint32_t t = now_s();
    conn_slot_t *cur = NULL, *screen_best = NULL, *near_best = NULL;
    for (int i = 0; i < MAX_CONNS; i++) {
        conn_slot_t *s = &s_conns[i];
        if (!slot_live(s)) {
            continue;
        }
        if (s->handle == s_active_handle) {
            cur = s;
        }
        if (slot_on_screen(s, t) && (!screen_best || s->screen_seq > screen_best->screen_seq
                                     || (s->screen_seq == screen_best->screen_seq
                                         && s->sub_seq > screen_best->sub_seq))) {
            screen_best = s;
        }
        if (!near_best || nearer(s, near_best)) {
            near_best = s;
        }
    }
    conn_slot_t *best;
    const char *why;
    if (cur && ble_ota_is_in_progress()) {
        best = cur;
        why = "installing";
    } else if (screen_best) {
        bool keep = cur && slot_on_screen(cur, t) && cur->screen_seq >= screen_best->screen_seq;
        best = keep ? cur : screen_best;
        why = keep ? "Xenon on screen" : (screen_best->screen_seq ? "Xenon opened on it" : "Xenon on screen on it");
    } else if (cur) {
        best = cur;
        why = "keeps them";
        if (near_best != cur && near_best->stronger_checks >= STRONGER_CHECKS) {
            best = near_best;
            why = "much nearer";
        }
    } else {
        best = near_best;
        why = "nearest";
    }
    uint16_t new_active = best ? best->handle : BLE_HS_CONN_HANDLE_NONE;
    if (new_active != s_active_handle) {
        if (best && best->rssi_known) {
            ESP_LOGI(TAG, "Active connection: %d -> %d (%s, %d dBm)", s_active_handle, new_active, why, best->rssi);
        } else {
            ESP_LOGI(TAG, "Active connection: %d -> %d (%s)", s_active_handle, new_active, why);
        }
        s_active_handle = new_active;
    }
}

// Drops links that never encrypted and links whose app stopped pinging.
static void conn_check_cb(void *arg)
{
    (void)arg;
    uint32_t t = now_s();
    for (int i = 0; i < MAX_CONNS; i++) {
        conn_slot_t *s = &s_conns[i];
        if (s->handle == BLE_HS_CONN_HANDLE_NONE) {
            continue;
        }
        // No live connection for this handle (a terminate that never produced a
        // DISCONNECT): free the slot or a full table keeps advertising off.
        if (ble_gap_conn_find(s->handle, NULL) != 0) {
            ESP_LOGW(TAG, "Reaped stale slot %d (handle=%d)", i, s->handle);
            ble_ota_on_disconnect(s->handle);
            s->handle = BLE_HS_CONN_HANDLE_NONE;
            s->in_window = false;
            update_active();
            update_pairing_policy();
            if (ble_hs_synced()) {
                start_advertising();
            }
            continue;
        }
        if (!s->encrypted && t - s->connected_s > SEC_TIMEOUT_S) {
            ESP_LOGW(TAG, "No encryption within %d s; dropping handle %d",
                     SEC_TIMEOUT_S, s->handle);
            ble_gap_terminate(s->handle, BLE_ERR_REM_USER_CONN_TERM);
            continue;
        }
        // App pings can lose the one-GATT-op-at-a-time race against OTA chunk
        // writes; never cull the updating phone mid-transfer. Refreshing the
        // ping clock also grants a fresh window after an aborted OTA.
        if (ble_ota_conn_is_updating(s->handle)) {
            s->last_ping_s = t;
            continue;
        }
        if (s->ping_seen && t - s->last_ping_s > KEEPALIVE_TIMEOUT_S) {
            ESP_LOGW(TAG, "No keepalive ping for %d s; dropping handle %d",
                     KEEPALIVE_TIMEOUT_S, s->handle);
            ble_gap_terminate(s->handle, BLE_ERR_REM_USER_CONN_TERM);
        }
    }
    // Signals, for which phone is near (update_active), then the choice again:
    // an on-screen note may have lapsed, or the car left with another phone.
    for (int i = 0; i < MAX_CONNS; i++) {
        read_rssi(&s_conns[i]);
    }
    conn_slot_t *active = slot_by_handle(s_active_handle);
    for (int i = 0; i < MAX_CONNS; i++) {
        conn_slot_t *s = &s_conns[i];
        bool stronger = active && s != active && slot_live(s) && s->rssi_known && active->rssi_known
                        && s->rssi >= active->rssi + MUCH_STRONGER_DB;
        s->stronger_checks = stronger ? (s->stronger_checks < 255 ? s->stronger_checks + 1 : 255) : 0;
    }
    update_active();

    uint32_t skipped = s_can_tx_skipped;
    if (skipped != s_can_tx_skipped_logged) {
        ESP_LOGI(TAG, "Link busy: %u CAN batches skipped in %d s (msys free %d)",
                 (unsigned)(skipped - s_can_tx_skipped_logged), CONN_CHECK_S, os_msys_num_free());
        s_can_tx_skipped_logged = skipped;
    }
}

// Timer fires when a pairing window elapses without a new device pairing.
static void pairing_timer_cb(void *arg)
{
    (void)arg;
    // Stay pairable only if there are still no bonds (first-time setup).
    s_pairing_mode = (bond_count() == 0);
    ESP_LOGI(TAG, "Pairing window elapsed (pairing_mode=%d)", s_pairing_mode);
    update_pairing_policy();
}

static void open_pairing_window(void)
{
    if (!s_pairing_timer) {
        const esp_timer_create_args_t args = {
            .callback = pairing_timer_cb,
            .name = "pair_win",
        };
        esp_timer_create(&args, &s_pairing_timer);
    }
    esp_timer_stop(s_pairing_timer);  // harmless if not running
    esp_timer_start_once(s_pairing_timer, (uint64_t)PAIRING_WINDOW_S * 1000000ULL);
    s_pairing_mode = true;
    ESP_LOGI(TAG, "Pairing window opened (%d s)", PAIRING_WINDOW_S);
    update_pairing_policy();
}

// The box answers a pairing request only when it can keep the result: a window
// is open (or there are no bonds yet), a phone that connected during a window is
// still finishing, or a known phone that hasn't encrypted yet may be re-pairing
// (the self-heal). Otherwise NimBLE replies "pairing not supported" (security
// level 1), so the phone stores nothing. Before, it paired, then the box threw
// the bond away at encryption while the phone kept its half: that phone failed
// with "Peer removed pairing information" until it forgot DashKit in iOS
// Settings (3 times on 17 Dec 2026). NimBLE builds its reply from these global
// settings when the request arrives, so this is recomputed whenever a link or
// the window changes.
static const uint8_t s_base_sec_lvl = CONFIG_BT_NIMBLE_SM_LVL;  // 0: pair with anyone

static void update_pairing_policy(void)
{
    if (s_base_sec_lvl != 0) {
        return;  // a stricter configured level: leave it alone
    }
    bool allow = s_pairing_mode;
    for (int i = 0; i < MAX_CONNS && !allow; i++) {
        const conn_slot_t *s = &s_conns[i];
        if (s->handle != BLE_HS_CONN_HANDLE_NONE && !s->encrypted
            && (s->in_window || s->peer_was_bonded)) {
            allow = true;
        }
    }
    uint8_t lvl = allow ? 0 : 1;
    if (ble_hs_cfg.sm_sec_lvl != lvl) {
        ble_hs_cfg.sm_sec_lvl = lvl;
        ESP_LOGI(TAG, "Pairing requests %s", allow ? "answered" : "refused (no window open)");
    }
}

static void close_pairing_window(void)
{
    if (s_pairing_timer) {
        esp_timer_stop(s_pairing_timer);
    }
    s_pairing_mode = (bond_count() == 0);
    // One new phone per window: once it has paired, no other link that came in during the window may.
    for (int i = 0; i < MAX_CONNS; i++) {
        s_conns[i].in_window = false;
    }
    update_pairing_policy();
}

static int gap_event_handler(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT: {
        if (event->connect.status != 0) {
            ESP_LOGW(TAG, "Connection failed, status=%d", event->connect.status);
            start_advertising();
            break;
        }
        uint16_t ch = event->connect.conn_handle;
        conn_slot_t *slot = slot_by_handle(ch);
        if (slot && slot->pending_connect) {
            slot->pending_connect = false;
        } else {
            if (!slot) {
                slot = slot_alloc();
            }
            if (!slot) {
                // Should not happen: advertising stops while every slot is taken.
                ESP_LOGW(TAG, "All %d slots taken; dropping handle %d",
                         MAX_CONNS, ch);
                ble_gap_terminate(ch, BLE_ERR_REM_USER_CONN_TERM);
                break;
            }
            slot_open(slot, ch);
        }
        ESP_LOGI(TAG, "Connected (handle=%d, peer_bonded=%d, enc=%d, sub=%d, bonds=%d, conns=%d/%d)",
                 slot->handle, slot->peer_was_bonded, slot->encrypted,
                 slot->subscribed, bond_count(), conn_count(), MAX_CONNS);
        update_pairing_policy();
        ble_att_set_preferred_mtu(512);
        // Let the phone initiate MTU exchange so it can sequence discovery.
        // ble_gattc_exchange_mtu(slot->handle, NULL, NULL);
        // Keep advertising while slots remain.
        start_advertising();
        break;
    }

    case BLE_GAP_EVENT_DISCONNECT: {
        ESP_LOGI(TAG, "Disconnected (handle=%d, reason=0x%x)",
                 event->disconnect.conn.conn_handle, event->disconnect.reason);
        // An update stops only if the link sending it went.
        ble_ota_on_disconnect(event->disconnect.conn.conn_handle);
        conn_slot_t *slot = slot_by_handle(event->disconnect.conn.conn_handle);
        if (slot) {
            slot->handle = BLE_HS_CONN_HANDLE_NONE;
            slot->encrypted = false;
            slot->subscribed = false;
            slot->peer_was_bonded = false;
            slot->in_window = false;
            slot->ping_seen = false;
            update_active();
            update_pairing_policy();
            if (conn_count() == 0) {
                // Reset the CAN filter to its default (the used_messages.txt ids) for the next client.
                can_filter_set(NULL, 0);
            }
        }
        start_advertising();
        break;
    }

    case BLE_GAP_EVENT_MTU:
        ESP_LOGI(TAG, "MTU updated: %d", event->mtu.value);
        break;

    case BLE_GAP_EVENT_SUBSCRIBE:
        if (event->subscribe.attr_handle == s_chr_val_handle) {
            conn_slot_t *slot = slot_by_handle(event->subscribe.conn_handle);
            if (slot) {
                slot->subscribed = event->subscribe.cur_notify;
                if (slot->subscribed) {
                    slot->sub_seq = ++s_sub_seq_counter;
                }
                ESP_LOGI(TAG, "Notifications %s (handle=%d)",
                         slot->subscribed ? "enabled" : "disabled",
                         event->subscribe.conn_handle);
                update_active();
            }
        }
        break;

    case BLE_GAP_EVENT_ADV_COMPLETE:
        start_advertising();
        break;

    case BLE_GAP_EVENT_PHY_UPDATE_COMPLETE: {
        uint8_t tx_phy = 0, rx_phy = 0;
        ble_gap_read_le_phy(event->phy_updated.conn_handle, &tx_phy, &rx_phy);
        ESP_LOGI(TAG, "PHY updated: TX=%sM, RX=%sM",
                 tx_phy == BLE_GAP_LE_PHY_2M ? "2" : "1",
                 rx_phy == BLE_GAP_LE_PHY_2M ? "2" : "1");
        break;
    }

    case BLE_GAP_EVENT_PARING_COMPLETE: {
        // NimBLE delivers a peripheral's CONNECT only after the remote
        // version/feature reads; an iPhone re-encrypts (and gets its CCCD
        // restored) before that. Open the slot here: this event precedes key
        // persistence, so peer_was_bonded still reflects the pre-pairing state.
        uint16_t ch = event->pairing_complete.conn_handle;
        if (event->pairing_complete.status != 0 || slot_by_handle(ch)) {
            break;
        }
        conn_slot_t *slot = slot_alloc();
        if (!slot) {
            break;
        }
        slot_open(slot, ch);
        slot->pending_connect = true;
        ESP_LOGI(TAG, "Slot opened before CONNECT (handle=%d, peer_bonded=%d)",
                 ch, slot->peer_was_bonded);
        update_pairing_policy();
        break;
    }

    case BLE_GAP_EVENT_ENC_CHANGE: {
        uint16_t ch = event->enc_change.conn_handle;
        ESP_LOGI(TAG, "Encryption change: status=%d (handle=%d)",
                 event->enc_change.status, ch);
        if (event->enc_change.status != 0) {
            // Encryption/pairing failed (e.g. a phone holding a stale bond we no
            // longer have, or a pairing we refused). Drop only this link — never
            // reboot here, or any stranger could restart the CAN bridge at will.
            ESP_LOGW(TAG, "Encryption failed (status=%d); terminating handle %d",
                     event->enc_change.status, ch);
            ble_gap_terminate(ch, BLE_ERR_REM_USER_CONN_TERM);
            break;
        }
        conn_slot_t *slot = slot_by_handle(ch);
        if (!slot) {
            break;
        }

        // The peer had no stored bond when it connected, so this encryption can
        // only come from a freshly-created bond. A phone that connected while the
        // window was open may still finish: iOS's Pair alert often flashes a few
        // times before one stays, and 17 Dec 2026 a phone paired 3 s after the
        // window closed, was thrown out, and kept its half (locked out again).
        // The 30 s encryption timeout bounds how late that can be.
        if (!slot->peer_was_bonded && !s_pairing_mode && !slot->in_window) {
            // Unsolicited pairing: a new device bonded while we are locked down.
            // Delete the fresh bond and drop the link before it can use the
            // encryption-protected characteristics.
            struct ble_gap_conn_desc desc;
            if (ble_gap_conn_find(ch, &desc) == 0) {
                ble_store_util_delete_peer(&desc.peer_id_addr);
            }
            ESP_LOGW(TAG, "Rejecting pairing (handle=%d): not in pairing mode", ch);
            ble_gap_terminate(ch, BLE_ERR_REM_USER_CONN_TERM);
            break;
        }

        slot->encrypted = true;
        update_pairing_policy();
        // A phone got an encrypted link with this image: it can still be paired
        // with and updated, so a fresh OTA image stops being on trial.
        ble_ota_confirm_running_image();

        if (!slot->peer_was_bonded) {
            // A new device paired during an open window: close it (one device
            // per window).
            if (!s_pairing_mode) {
                ESP_LOGI(TAG, "Pairing finished after the window closed, but the phone connected inside it (handle=%d): keeping it", ch);
            }
            ESP_LOGI(TAG, "New device paired; closing pairing window");
            slot->peer_was_bonded = true;
            close_pairing_window();
        }
        // Bonded peers get their CCCD restored at encryption time.
        update_active();

        // Allow 1M and 2M; the phone picks. Android pins 1M (2M caused MIC
        // failures, status 61); iOS moves to 2M.
        ble_gap_set_prefered_le_phy(ch,
                                    BLE_GAP_LE_PHY_1M_MASK | BLE_GAP_LE_PHY_2M_MASK,
                                    BLE_GAP_LE_PHY_1M_MASK | BLE_GAP_LE_PHY_2M_MASK,
                                    BLE_GAP_LE_PHY_CODED_ANY);
        break;
    }

    case BLE_GAP_EVENT_REPEAT_PAIRING: {
        struct ble_gap_conn_desc desc;
        bool have_desc = ble_gap_conn_find(event->repeat_pairing.conn_handle, &desc) == 0;
        conn_slot_t *rslot = slot_by_handle(event->repeat_pairing.conn_handle);
        if (rslot && rslot->encrypted) {
            // This link already encrypted with the stored keys, so the phone still
            // has them: it isn't a lost pairing. (iOS also pairs again when a write
            // is refused for authorization.) Deleting our half here made a
            // half-bond 17 Dec 2026: the phone dropped the new pairing and kept
            // its old keys, which we no longer had.
            ESP_LOGW(TAG, "Repeat pairing on a link already encrypted with the stored keys (handle=%d): ignored",
                     event->repeat_pairing.conn_handle);
            return BLE_GAP_REPEAT_PAIRING_IGNORE;
        }
        bool healing = !s_pairing_mode && !(rslot && rslot->in_window);
        if (healing) {
            // An already-bonded peer is trying to pair again while we are locked
            // down: it lost its half of the bond, we kept ours. Ignoring that
            // locked a phone out for good (16 Dec 2026: every link timed out on
            // pairing, and no paired phone was left to open a window). If it came
            // in on a private address we resolved with the IRK stored for it, it
            // is that phone, so let it pair again. Only someone copying the
            // phone's identity address is still ignored.
            if (!have_desc || !came_in_on_resolved_rpa(&desc)) {
                ESP_LOGW(TAG, "Repeat pairing ignored: not in pairing mode");
                return BLE_GAP_REPEAT_PAIRING_IGNORE;
            }
            ESP_LOGW(TAG, "Repeat pairing from a bonded phone (its private address resolved): re-pairing");
        }
        // Delete our stale bond and let the fresh pairing run. NimBLE asks again
        // after RETRY while the bond is still there, so retry only once it's gone.
        if (!have_desc) {
            ESP_LOGW(TAG, "Repeat pairing: conn desc not found; ignored");
            return BLE_GAP_REPEAT_PAIRING_IGNORE;
        }
        int drc = ble_store_util_delete_peer(&desc.peer_id_addr);
        if (drc != 0) {
            ESP_LOGW(TAG, "Repeat pairing: couldn't delete the stale bond (rc=%d); ignored", drc);
            return BLE_GAP_REPEAT_PAIRING_IGNORE;
        }
        ESP_LOGW(TAG, "Repeat pairing: deleted stale bond, retrying");
        if (healing) {
            // Our half is gone now, so if the owner doesn't tap Pair within iOS's
            // 30 s the phone comes back as a stranger. A window lets that late
            // tap still pair (17 Dec 2026: it needed a window from the other
            // phone). Opened only for a phone recognised by its stored keys.
            open_pairing_window();
        }
        return BLE_GAP_REPEAT_PAIRING_RETRY;
    }

    case BLE_GAP_EVENT_PASSKEY_ACTION:
        ESP_LOGI(TAG, "Passkey action: %d (Just Works, no input required)",
                 event->passkey.params.action);
        break;

    default:
        break;
    }
    return 0;
}

static void start_advertising(void)
{
    // Every slot is taken; advertise again once one frees up.
    if (conn_count() >= MAX_CONNS) {
        return;
    }

    struct ble_gap_adv_params adv_params = {
        .conn_mode = BLE_GAP_CONN_MODE_UND,
        .disc_mode = BLE_GAP_DISC_MODE_GEN,
        .itvl_min = 0x20,   // 20ms
        .itvl_max = 0x40,   // 40ms
    };

    struct ble_hs_adv_fields fields = {0};
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.name = (const uint8_t *)DEVICE_NAME;
    fields.name_len = strlen(DEVICE_NAME);
    fields.name_is_complete = 1;
    fields.tx_pwr_lvl = BLE_HS_ADV_TX_PWR_LVL_AUTO;
    fields.tx_pwr_lvl_is_present = 1;

    ble_gap_adv_set_fields(&fields);

    int rc = ble_gap_adv_start(s_own_addr_type, NULL, BLE_HS_FOREVER,
                               &adv_params, gap_event_handler, NULL);
    if (rc != 0 && rc != BLE_HS_EALREADY) {
        ESP_LOGE(TAG, "Advertising start failed: %d", rc);
    }
}

void ble_server_enter_pairing_mode(void)
{
    open_pairing_window();
    // A free slot serves the new device; only when full drop a non-active link.
    if (conn_count() >= MAX_CONNS) {
        for (int i = 0; i < MAX_CONNS; i++) {
            conn_slot_t *s = &s_conns[i];
            if (s->handle != BLE_HS_CONN_HANDLE_NONE && s->handle != s_active_handle) {
                ESP_LOGI(TAG, "Pairing mode: dropping handle %d to free a slot",
                         s->handle);
                ble_gap_terminate(s->handle, BLE_ERR_REM_USER_CONN_TERM);
                // The DISCONNECT handler restarts advertising.
                return;
            }
        }
    }
    start_advertising();
}

void ble_server_factory_reset(void)
{
    int rc = ble_store_clear();
    ESP_LOGW(TAG, "Factory reset: cleared BLE bonds (rc=%d)", rc);

    // iOS won't re-pair a fixed address it thinks it's bonded to, so a wipe
    // alone strands every phone. Rotate to a fresh static-random address.
    uint8_t addr[6];
    esp_fill_random(addr, sizeof(addr));  // hw RNG: this runs on the rx-task
    addr[5] |= 0xc0;                      // static random addr type bits
    nvs_handle_t nvs;
    esp_err_t err = nvs_open(NVS_NS_BLE_ADDR, NVS_READWRITE, &nvs);
    if (err == ESP_OK) {
        err = nvs_set_blob(nvs, NVS_KEY_BLE_ADDR, addr, sizeof(addr));
        if (err == ESP_OK) {
            err = nvs_commit(nvs);
        }
        nvs_close(nvs);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Factory reset: failed to persist rotated address (%s)",
                 esp_err_to_name(err));
    }
    esp_restart();
}

// ---------------------------------------------------------------------------
// GATT access callback
// ---------------------------------------------------------------------------
static int gatt_chr_access(uint16_t conn_handle, uint16_t attr_handle,
                           struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle;
    (void)attr_handle;
    (void)arg;

    // This characteristic is notify-only, no read/write from client
    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        // Return empty for reads
        return 0;
    }
    return BLE_ATT_ERR_UNLIKELY;
}

// Write callback for the CAN filter characteristic. Drains the mbuf chain
// into a flat buffer and hands it to can_filter_set().
static int gatt_filter_access(uint16_t conn_handle, uint16_t attr_handle,
                              struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)attr_handle;
    (void)arg;

    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) {
        return BLE_ATT_ERR_UNLIKELY;
    }

    // The filter is shared by every link; only the active one may change it.
    if (conn_handle != s_active_handle) {
        ESP_LOGW(TAG, "Filter write from non-active handle %d rejected", conn_handle);
        // Not "insufficient authorization": iOS answers that by pairing again on a link
        // that is already encrypted, and 17 Dec 2026 that cost a phone its pairing.
        return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
    }

    uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
    // 512: the largest attribute value BLE allows, about 125 ids. Static, not on the
    // NimBLE host task's stack; access callbacks only ever run on that one task.
    static uint8_t buf[512];
    if (len > sizeof(buf)) {
        ESP_LOGW(TAG, "Filter write too large (%u bytes)", len);
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }

    uint16_t out_len = 0;
    int rc = ble_hs_mbuf_to_flat(ctxt->om, buf, sizeof(buf), &out_len);
    if (rc != 0) {
        return BLE_ATT_ERR_UNLIKELY;
    }

    ESP_LOGI(TAG, "CAN filter write received (%u bytes)", out_len);
    esp_err_t err = can_filter_set(buf, out_len);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "can_filter_set failed: %s", esp_err_to_name(err));
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }
    return 0;
}

// Read callback for the firmware version characteristic. Returns the running
// image's version string (from esp_app_desc_t, populated from version.txt).
static int gatt_version_access(uint16_t conn_handle, uint16_t attr_handle,
                               struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle;
    (void)attr_handle;
    (void)arg;

    if (ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR) {
        return BLE_ATT_ERR_UNLIKELY;
    }

    const esp_app_desc_t *desc = esp_app_get_description();
    int rc = os_mbuf_append(ctxt->om, desc->version, strlen(desc->version));
    return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

// Write callback for the vehicle control characteristic. Parses a high-level
// [opcode][value] command and hands it to the vehicle control subsystem, which
// encodes and transmits the matching Tesla CAN frame.
static int gatt_control_access(uint16_t conn_handle, uint16_t attr_handle,
                               struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle;
    (void)attr_handle;
    (void)arg;

    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) {
        return BLE_ATT_ERR_UNLIKELY;
    }

    // Format: opcode(1) + value(1..2, little-endian). Commands whose value is
    // ignored may come as the opcode alone: Xenon 1.0 (20) sends "let another
    // iPhone pair" as one byte.
    uint16_t in_len = OS_MBUF_PKTLEN(ctxt->om);
    if (in_len < 1 || in_len > 3) {
        ESP_LOGW(TAG, "control write bad length (%u bytes)", in_len);
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }

    uint8_t buf[3];
    uint16_t out_len = 0;
    int rc = ble_hs_mbuf_to_flat(ctxt->om, buf, sizeof(buf), &out_len);
    if (rc != 0) {
        return BLE_ATT_ERR_UNLIKELY;
    }

    uint8_t  opcode = buf[0];
    if (out_len == 1 && opcode != VC_CMD_ENTER_PAIRING && opcode != VC_CMD_REBOOT
        && opcode != VC_CMD_PING) {
        ESP_LOGW(TAG, "control write bad length (1 byte, opcode 0x%02X)", opcode);
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }
    uint16_t value  = out_len >= 2 ? buf[1] : 0;
    if (out_len >= 3) {
        value |= (uint16_t)buf[2] << 8;
    }

    // Handled here, never queued: a full command queue must not drop a ping.
    // Accepted from every connection, not just the active one.
    if (opcode == VC_CMD_PING) {
        conn_slot_t *slot = slot_by_handle(conn_handle);
        if (slot) {
            if (!slot->ping_seen) {
                ESP_LOGI(TAG, "First keepalive ping (handle=%d); %d s timeout armed",
                         conn_handle, KEEPALIVE_TIMEOUT_S);
            } else {
                ESP_LOGI(TAG, "Keepalive ping (handle=%d)", conn_handle);
            }
            // Timestamp before flag, so the checker never sees the flag alone.
            slot->last_ping_s = now_s();
            slot->ping_seen = true;
        }
        return 0;
    }

    // Xenon on screen or not: from every phone, since it decides which phone is active.
    if (opcode == VC_CMD_XENON_SCREEN) {
        conn_slot_t *slot = slot_by_handle(conn_handle);
        if (!slot || value > 2) {
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }
        bool was = slot_on_screen(slot, now_s());
        slot->screen_until_s = value ? now_s() + SCREEN_HOLD_S : 0;
        if (value == 2) {
            slot->screen_seq = ++s_screen_seq_counter;
        }
        if (value == 2 || was != (value != 0)) {
            ESP_LOGI(TAG, "Xenon %s (handle=%d)",
                     value == 2 ? "opened" : value ? "on screen" : "off screen", conn_handle);
        }
        read_rssi(slot);
        update_active();
        return 0;
    }

    // Only the active connection may drive the vehicle.
    if (conn_handle != s_active_handle) {
        ESP_LOGW(TAG, "Control write 0x%02X from non-active handle %d rejected",
                 opcode, conn_handle);
        // Not "insufficient authorization": iOS answers that by pairing again on a link
        // that is already encrypted, and 17 Dec 2026 that cost a phone its pairing.
        return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
    }

    esp_err_t err = vehicle_control_submit(opcode, value);
    if (err == ESP_ERR_INVALID_ARG) {
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "vehicle_control_submit(0x%02X) failed: %s",
                 opcode, esp_err_to_name(err));
        return BLE_ATT_ERR_UNLIKELY;
    }
    return 0;
}

// ---------------------------------------------------------------------------
// GATT service definition
// ---------------------------------------------------------------------------
// CAN service only — OTA service is added dynamically in ble_server_init
static const struct ble_gatt_svc_def s_can_svc_def[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_svc_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &s_chr_uuid.u,
                .access_cb = gatt_chr_access,
                .val_handle = &s_chr_val_handle,
                // NOTIFY_INDICATE_ENC: subscribing (CCCD write) needs an
                // encrypted link, or the CAN stream reaches unpaired devices.
                .flags = BLE_GATT_CHR_F_NOTIFY | BLE_GATT_CHR_F_READ
                       | BLE_GATT_CHR_F_READ_ENC
                       | BLE_GATT_CHR_F_NOTIFY_INDICATE_ENC,
            },
            {
                .uuid = &s_filter_uuid.u,
                .access_cb = gatt_filter_access,
                .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_ENC,
            },
            {
                .uuid = &s_control_uuid.u,
                .access_cb = gatt_control_access,
                .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_ENC,
            },
            {
                .uuid = &s_version_uuid.u,
                .access_cb = gatt_version_access,
                .flags = BLE_GATT_CHR_F_READ,
            },
            { 0 },
        },
    },
    { 0 },
};

// Combined GATT services: CAN + OTA + app-channel + terminator
static struct ble_gatt_svc_def s_gatt_svcs[4];

// ---------------------------------------------------------------------------
// NimBLE host sync callback
// ---------------------------------------------------------------------------
static void on_sync(void)
{
    // Use best available address
    ble_hs_util_ensure_addr(0);

    // Apply the rotated address persisted by a factory reset (set_rnd needs sync).
    nvs_handle_t nvs;
    if (nvs_open(NVS_NS_BLE_ADDR, NVS_READONLY, &nvs) == ESP_OK) {
        size_t len = 6;
        uint8_t addr[6];
        if (nvs_get_blob(nvs, NVS_KEY_BLE_ADDR, addr, &len) == ESP_OK && len == 6
            && ble_hs_id_set_rnd(addr) == 0) {
            ESP_LOGW(TAG, "Using rotated BLE address");
        }
        nvs_close(nvs);
    }
    ble_hs_id_infer_auto(0, &s_own_addr_type);
    int n_bonds = bond_count();
    // With no bonds yet we are in first-time setup: stay pairable. Once a device
    // is bonded, lock down until a paired device opens a pairing window.
    s_pairing_mode = (n_bonds == 0);
    update_pairing_policy();
    start_advertising();
    bthome_scan_start();
    ESP_LOGI(TAG, "BLE host synced, advertising as \"%s\" (pairing_mode=%d, addr_type=%d, bonds=%d)",
             DEVICE_NAME, s_pairing_mode, s_own_addr_type, n_bonds);
}

static void on_reset(int reason)
{
    ESP_LOGW(TAG, "BLE host reset, reason=%d", reason);
}

static void nimble_host_task(void *param)
{
    (void)param;
    nimble_port_run();  // Returns only when nimble_port_stop() is called
    nimble_port_freertos_deinit();
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------
esp_err_t ble_server_init(void)
{
    int rc;

    rc = os_mempool_init(&s_can_tx_mempool, CAN_TX_BLOCKS, CAN_TX_BLOCK_SZ,
                         s_can_tx_mem, "can_tx");
    if (rc == 0) {
        rc = os_mbuf_pool_init(&s_can_tx_pool, &s_can_tx_mempool, CAN_TX_BLOCK_SZ,
                               CAN_TX_BLOCKS);
    }
    if (rc != 0) {
        ESP_LOGE(TAG, "CAN notify pool init failed: %d", rc);
        return ESP_FAIL;
    }
    s_can_tx_ready = true;

    // Static zero-init would leave handles at 0, which is a valid conn handle.
    for (int i = 0; i < MAX_CONNS; i++) {
        s_conns[i].handle = BLE_HS_CONN_HANDLE_NONE;
    }

    const esp_timer_create_args_t conn_check_args = {
        .callback = conn_check_cb,
        .name = "ble_conn_check",
    };
    esp_timer_create(&conn_check_args, &s_conn_check_timer);
    esp_timer_start_periodic(s_conn_check_timer,
                             (uint64_t)CONN_CHECK_S * 1000000ULL);

    rc = nimble_port_init();
    if (rc != ESP_OK) {
        ESP_LOGE(TAG, "nimble_port_init failed: %d", rc);
        return ESP_FAIL;
    }

    // Configure NimBLE host
    ble_hs_cfg.reset_cb = on_reset;
    ble_hs_cfg.sync_cb = on_sync;

    // "Just Works" pairing + bonding
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_sc = 1;  // LE Secure Connections
    ble_hs_cfg.sm_io_cap = BLE_HS_IO_NO_INPUT_OUTPUT;
    ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    // On key-store overflow, evict the oldest bond to make room for a phone
    // pairing during an open window (see store_status_cb).
    ble_hs_cfg.store_status_cb = store_status_cb;

    // Wire up the NVS-backed key store so bonds survive a reboot.
    ble_store_config_init();

    // Build combined GATT service table: CAN + OTA + app-channel
    const struct ble_gatt_svc_def *ota_svc = ble_ota_get_service_def();
    const struct ble_gatt_svc_def *appchan_svc = ble_appchan_get_service_def();
    s_gatt_svcs[0] = s_can_svc_def[0];   // CAN service
    s_gatt_svcs[1] = ota_svc[0];         // OTA service
    s_gatt_svcs[2] = appchan_svc[0];     // app-channel (Tesla state/commands)
    memset(&s_gatt_svcs[3], 0, sizeof(s_gatt_svcs[3]));  // Terminator

    // Register GATT services
    ble_svc_gap_init();
    ble_svc_gatt_init();

    rc = ble_gatts_count_cfg(s_gatt_svcs);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_gatts_count_cfg failed: %d", rc);
        return ESP_FAIL;
    }

    rc = ble_gatts_add_svcs(s_gatt_svcs);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_gatts_add_svcs failed: %d", rc);
        return ESP_FAIL;
    }

    // Set device name
    ble_svc_gap_device_name_set(DEVICE_NAME);

    ESP_LOGI(TAG, "BLE GATT server initialized");
    return ESP_OK;
}

esp_err_t ble_server_start(void)
{
    nimble_port_freertos_init(nimble_host_task);
    return ESP_OK;
}

esp_err_t ble_server_notify(const uint8_t *data, size_t len)
{
    // Pause CAN notifications during OTA to avoid BLE congestion
    if (ble_ota_is_in_progress()) {
        return ESP_ERR_INVALID_STATE;
    }

    uint16_t conn = s_active_handle;  // snapshot: host task may change it
    if (conn == BLE_HS_CONN_HANDLE_NONE) {
        return ESP_ERR_INVALID_STATE;
    }

    if (!s_can_tx_ready || len > CAN_TX_DATA_MAX) {
        return ESP_ERR_INVALID_SIZE;
    }
    // From the CAN pool, never msys (see CAN_TX_BLOCKS): all blocks still queued
    // means the radio is behind, and this batch is dropped rather than queued.
    struct os_mbuf *om = os_mbuf_get_pkthdr(&s_can_tx_pool, 0);
    if (!om) {
        s_can_tx_skipped++;
        return ESP_ERR_NO_MEM;
    }
    om->om_data += CAN_TX_LEADING;
    if (os_mbuf_append(om, data, len) != 0) {
        os_mbuf_free_chain(om);
        s_can_tx_skipped++;
        return ESP_ERR_NO_MEM;
    }
    int rc = ble_gatts_notify_custom(conn, s_chr_val_handle, om);
    if (rc != 0) {
        ESP_LOGW(TAG, "Notify failed (handle=%d): %d", conn, rc);
        return ESP_FAIL;
    }
    return ESP_OK;
}

bool ble_server_is_connected(void)
{
    return s_active_handle != BLE_HS_CONN_HANDLE_NONE;
}

size_t ble_server_notify_max(void)
{
    uint16_t conn = s_active_handle;
    if (conn == BLE_HS_CONN_HANDLE_NONE) {
        return 0;
    }
    uint16_t mtu = ble_att_mtu(conn);  // 0 if the link is gone
    // Hold CAN back until the phone has exchanged the MTU.
    return mtu > BLE_ATT_MTU_DFLT ? mtu - 3 : 0;
}

// The active connection: OTA status notifications target it.
uint16_t ble_server_get_conn_handle(void)
{
    return s_active_handle;
}
