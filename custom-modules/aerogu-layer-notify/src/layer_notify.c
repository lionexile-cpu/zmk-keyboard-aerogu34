/*
 * Aerogu34 レイヤー通知
 *
 * 現在の最上位レイヤー・有効レイヤーのビット列・左右の電池残量を PC のトレイツールへ伝える。
 *   (1) 独自 BLE GATT サービス: Read + Notify（暗号化リンクのみ）。
 *   (2) USB CDC ACM（ボード既定の予備ポート）: DTR が立っているときだけテキスト行を書く。
 *
 * フリーズ対策の方針（config/west.yml の注記にある事故の再発防止）:
 *   ・ZMK のイベントリスナーは「送信を予約するだけ」で、決して待たない・ブロックしない。
 *   ・実際の送信は専用の作業キュー（専用スレッド）だけで行う。システムワークキューや
 *     ZMK の低優先キューは使わない。GATT 通知がバッファ待ちで長く待っても、塞がるのは
 *     この専用スレッドだけで、キー入力・Studio・USB HID には影響しない。
 *   ・CDC への書き込みは uart_fifo_fill（満杯なら捨てて即戻る）だけ。uart_poll_out は使わない。
 *     ホストが読まなくなっても、リングバッファが満杯になった分を捨てるだけで何も待たない。
 *   ・DYA Studio が使う CDC ポート（zmk,studio-rpc-uart）には一切触れない。
 *
 * Copyright (c) 2026 Aerogu34 project. SPDX-License-Identifier: MIT
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/init.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/printk.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/uuid.h>

#include <zmk/event_manager.h>
#include <zmk/keymap.h>
#include <zmk/battery.h>
#include <zmk/endpoints.h>
#include <zmk/ble.h>
#include <zmk/usb.h>
#include <zmk/events/layer_state_changed.h>
#include <zmk/events/battery_state_changed.h>
#include <zmk/events/endpoint_changed.h>
#include <zmk/events/ble_active_profile_changed.h>
#include <zmk/events/usb_conn_state_changed.h>
#include <zmk/split/central.h>

#if IS_ENABLED(CONFIG_AEROGU_LAYER_NOTIFY_USB_CDC)
#include <zephyr/drivers/uart.h>
#endif

LOG_MODULE_REGISTER(aerogu_ln, CONFIG_ZMK_LOG_LEVEL);

/* ------------------------------------------------------------------------------------------
 * 状態の取り出し（作業キューのスレッドからだけ呼ぶ）
 * ---------------------------------------------------------------------------------------- */

#define UNKNOWN 0xFF
#define FRAME_VERSION 1
#define FRAME_LEN 12

/* flags */
#define FLAG_LEFT_KNOWN BIT(0)  /* 左（周辺側）の電池値が取れている */
#define FLAG_USB_POWERED BIT(1) /* USB が接続されている（給電） */
#define FLAG_USB_HID BIT(2)     /* USB HID が使える状態 */
#define FLAG_BLE_LINK BIT(3)    /* 現在の BLE プロファイルが接続中 */

struct state {
    uint8_t layer;      /* 最上位の有効レイヤー番号（0 始まり） */
    uint32_t mask;      /* 有効レイヤーのビット列 */
    uint8_t batt_c;     /* 中央（右）の電池 %。不明は 0xFF */
    uint8_t batt_l;     /* 左（周辺）の電池 %。不明は 0xFF */
    uint8_t flags;
    uint8_t profile;    /* BLE プロファイル番号 */
    uint8_t endpoint;   /* 0=なし 1=USB 2=BLE（zmk_endpoint_get_selected） */
    uint8_t seq;        /* 送信ごとに増える連番 */
};

static atomic_t seq_counter = ATOMIC_INIT(0);

static void snapshot(struct state *s) {
    s->layer = (uint8_t)zmk_keymap_highest_layer_active();
    s->mask = (uint32_t)zmk_keymap_layer_state();

    s->batt_c = UNKNOWN;
#if IS_ENABLED(CONFIG_ZMK_BATTERY_REPORTING)
    uint8_t c = zmk_battery_state_of_charge();
    s->batt_c = c > 100 ? UNKNOWN : c;
#endif

    s->flags = 0;
    s->batt_l = UNKNOWN;
#if IS_ENABLED(CONFIG_ZMK_SPLIT_BLE_CENTRAL_BATTERY_LEVEL_FETCHING)
    uint8_t lv = 0;
    if (zmk_split_central_get_peripheral_battery_level(0, &lv) == 0 && lv <= 100) {
        s->batt_l = lv;
        s->flags |= FLAG_LEFT_KNOWN;
    }
#endif

    enum zmk_usb_conn_state us = zmk_usb_get_conn_state();
    if (us != ZMK_USB_CONN_NONE) {
        s->flags |= FLAG_USB_POWERED;
    }
    if (us == ZMK_USB_CONN_HID) {
        s->flags |= FLAG_USB_HID;
    }

    int p = zmk_ble_active_profile_index();
    s->profile = p < 0 ? 0 : (uint8_t)p;
    if (zmk_ble_active_profile_is_connected()) {
        s->flags |= FLAG_BLE_LINK;
    }
    s->endpoint = (uint8_t)zmk_endpoint_get_selected().transport;
    s->seq = (uint8_t)atomic_inc(&seq_counter);
}

/* BLE: 12 バイト（リトルエンディアン）
 *  0 版(1)  1 flags  2 最上位レイヤー  3 中央(右)電池  4 左電池  5-8 レイヤービット列
 *  9 BLE プロファイル  10 使用中の接続先(0/1/2)  11 連番 */
static void encode_frame(const struct state *s, uint8_t out[FRAME_LEN]) {
    out[0] = FRAME_VERSION;
    out[1] = s->flags;
    out[2] = s->layer;
    out[3] = s->batt_c;
    out[4] = s->batt_l;
    out[5] = (uint8_t)(s->mask);
    out[6] = (uint8_t)(s->mask >> 8);
    out[7] = (uint8_t)(s->mask >> 16);
    out[8] = (uint8_t)(s->mask >> 24);
    out[9] = s->profile;
    out[10] = s->endpoint;
    out[11] = s->seq;
}

/* ------------------------------------------------------------------------------------------
 * (1) BLE GATT サービス
 * ---------------------------------------------------------------------------------------- */

/* サービス a3e10001-4d3a-4f3b-9a7e-3c2e0a1b0001 / 特性 a3e10002-... */
static struct bt_uuid_128 svc_uuid =
    BT_UUID_INIT_128(BT_UUID_128_ENCODE(0xa3e10001, 0x4d3a, 0x4f3b, 0x9a7e, 0x3c2e0a1b0001));
static struct bt_uuid_128 chr_uuid =
    BT_UUID_INIT_128(BT_UUID_128_ENCODE(0xa3e10002, 0x4d3a, 0x4f3b, 0x9a7e, 0x3c2e0a1b0001));

static void request_send(uint32_t delay_ms);

static ssize_t read_state(struct bt_conn *conn, const struct bt_gatt_attr *attr, void *buf,
                          uint16_t len, uint16_t offset) {
    struct state s;
    uint8_t d[FRAME_LEN];

    snapshot(&s);
    encode_frame(&s, d);
    return bt_gatt_attr_read(conn, attr, buf, len, offset, d, sizeof(d));
}

static void ccc_changed(const struct bt_gatt_attr *attr, uint16_t value) {
    ARG_UNUSED(attr);
    if (value & BT_GATT_CCC_NOTIFY) {
        request_send(0); /* 購読された直後に現在値を 1 回送る（予約だけ。ここでは待たない） */
    }
}

BT_GATT_SERVICE_DEFINE(aerogu_ln_svc, BT_GATT_PRIMARY_SERVICE(&svc_uuid),
                       BT_GATT_CHARACTERISTIC(&chr_uuid.uuid, BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY,
                                              BT_GATT_PERM_READ_ENCRYPT, read_state, NULL, NULL),
                       BT_GATT_CCC(ccc_changed, BT_GATT_PERM_READ_ENCRYPT | BT_GATT_PERM_WRITE_ENCRYPT));

static void ble_notify(const struct state *s) {
    const struct bt_gatt_attr *attr = bt_gatt_find_by_uuid(aerogu_ln_svc.attrs, aerogu_ln_svc.attr_count,
                                                           &chr_uuid.uuid);
    uint8_t d[FRAME_LEN];
    int err;

    if (!attr) {
        return;
    }
    encode_frame(s, d);
    /* 購読している接続すべてへ。専用スレッド上なので、バッファ待ちになってもここだけが待つ。 */
    err = bt_gatt_notify(NULL, attr, d, sizeof(d));
    if (err && err != -ENOTCONN) {
        LOG_DBG("notify: %d", err);
    }
}

/* ------------------------------------------------------------------------------------------
 * (2) USB CDC ACM（ボードの予備ポート。DYA Studio のポートではない）
 * ---------------------------------------------------------------------------------------- */

#if IS_ENABLED(CONFIG_AEROGU_LAYER_NOTIFY_USB_CDC)

#if DT_NODE_EXISTS(DT_NODELABEL(board_cdc_acm_uart))
#define CDC_NODE DT_NODELABEL(board_cdc_acm_uart)
static const struct device *const cdc_dev = DEVICE_DT_GET(CDC_NODE);
#else
#error "board_cdc_acm_uart ノードがありません（USB の予備 CDC ポートが無い）。AEROGU_LAYER_NOTIFY_USB_CDC=n にしてください"
#endif

static bool cdc_dtr(void) {
    uint32_t v = 0;

    if (!device_is_ready(cdc_dev)) {
        return false;
    }
    if (uart_line_ctrl_get(cdc_dev, UART_LINE_CTRL_DTR, &v) != 0) {
        return false;
    }
    return v != 0;
}

/* テキスト 1 行: AEL1,<layer>,<mask 16進>,<中央電池>,<左電池>,<flags 16進>,<profile>,<endpoint>,<seq>
 * 電池 255 は不明。改行は CRLF。 */
static void cdc_write(const struct state *s) {
    char line[80];
    int n = snprintk(line, sizeof(line), "AEL1,%u,%08x,%u,%u,%02x,%u,%u,%u\r\n", s->layer,
                     (unsigned int)s->mask, s->batt_c, s->batt_l, s->flags, s->profile, s->endpoint,
                     s->seq);

    if (n <= 0 || n >= (int)sizeof(line)) {
        return;
    }
    /* 待たない。リングバッファに入らなかった分は捨てる（ホストが読んでいないとき）。 */
    (void)uart_fifo_fill(cdc_dev, (const uint8_t *)line, n);
}

#endif /* CONFIG_AEROGU_LAYER_NOTIFY_USB_CDC */

/* ------------------------------------------------------------------------------------------
 * 専用の作業キュー（専用スレッド）と送信
 * ---------------------------------------------------------------------------------------- */

K_THREAD_STACK_DEFINE(ln_stack, CONFIG_AEROGU_LAYER_NOTIFY_THREAD_STACK_SIZE);
static struct k_work_q ln_work_q;
static struct k_work_delayable ln_event_work; /* 状態が変わった: BLE と CDC の両方へ送る */
#if IS_ENABLED(CONFIG_AEROGU_LAYER_NOTIFY_USB_CDC)
static struct k_work_delayable ln_usb_work; /* USB 接続中だけ: DTR の見張りと定期送信（CDC のみ） */
#endif
static bool ln_started;

#if IS_ENABLED(CONFIG_AEROGU_LAYER_NOTIFY_USB_CDC)
static void usb_watch_schedule(uint32_t delay_ms) {
    (void)k_work_reschedule_for_queue(&ln_work_q, &ln_usb_work, K_MSEC(delay_ms));
}
#endif

static void request_send(uint32_t delay_ms) {
    if (!ln_started) {
        return;
    }
    /* 予約し直す（連続した変化は最後の 1 回にまとまる）。待たない。 */
    (void)k_work_reschedule_for_queue(&ln_work_q, &ln_event_work, K_MSEC(delay_ms));
}

static void ln_event_handler(struct k_work *w) {
    struct state s;

    ARG_UNUSED(w);
    snapshot(&s);
    ble_notify(&s);
#if IS_ENABLED(CONFIG_AEROGU_LAYER_NOTIFY_USB_CDC)
    if (cdc_dtr()) {
        cdc_write(&s);
    }
    if (zmk_usb_get_conn_state() != ZMK_USB_CONN_NONE) {
        usb_watch_schedule(CONFIG_AEROGU_LAYER_NOTIFY_USB_POLL_MS); /* 見張りの開始（または継続） */
    }
#endif
}

#if IS_ENABLED(CONFIG_AEROGU_LAYER_NOTIFY_USB_CDC)
static void ln_usb_handler(struct k_work *w) {
    ARG_UNUSED(w);

    if (zmk_usb_get_conn_state() == ZMK_USB_CONN_NONE) {
        /* USB が抜かれた。見張りをやめる（次の USB 接続イベントで再開） */
        return;
    }

    bool dtr = cdc_dtr();

    if (dtr) {
        struct state s;

        /* ポートが開かれた直後と、その後は定期的に（PC 側の生存確認用）。BLE へは送らない。 */
        snapshot(&s);
        cdc_write(&s);
    }
    usb_watch_schedule(dtr ? CONFIG_AEROGU_LAYER_NOTIFY_USB_KEEPALIVE_MS
                           : CONFIG_AEROGU_LAYER_NOTIFY_USB_POLL_MS);
}
#endif

/* ------------------------------------------------------------------------------------------
 * ZMK イベント（予約するだけ。ブロックしない）
 * ---------------------------------------------------------------------------------------- */

static int ln_event_listener(const zmk_event_t *eh) {
    ARG_UNUSED(eh);
    request_send(CONFIG_AEROGU_LAYER_NOTIFY_DEBOUNCE_MS);
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(aerogu_layer_notify, ln_event_listener);
ZMK_SUBSCRIPTION(aerogu_layer_notify, zmk_layer_state_changed);
#if IS_ENABLED(CONFIG_ZMK_BATTERY_REPORTING)
ZMK_SUBSCRIPTION(aerogu_layer_notify, zmk_battery_state_changed);
ZMK_SUBSCRIPTION(aerogu_layer_notify, zmk_peripheral_battery_state_changed);
#endif
ZMK_SUBSCRIPTION(aerogu_layer_notify, zmk_endpoint_changed);
ZMK_SUBSCRIPTION(aerogu_layer_notify, zmk_ble_active_profile_changed);
#if IS_ENABLED(CONFIG_USB_DEVICE_STACK)
ZMK_SUBSCRIPTION(aerogu_layer_notify, zmk_usb_conn_state_changed);
#endif

static int ln_init(void) {
    static const struct k_work_queue_config qcfg = {.name = "aerogu_layer_notify"};

    k_work_queue_start(&ln_work_q, ln_stack, K_THREAD_STACK_SIZEOF(ln_stack),
                       K_LOWEST_APPLICATION_THREAD_PRIO, &qcfg);
    k_work_init_delayable(&ln_event_work, ln_event_handler);
#if IS_ENABLED(CONFIG_AEROGU_LAYER_NOTIFY_USB_CDC)
    k_work_init_delayable(&ln_usb_work, ln_usb_handler);
#endif
    ln_started = true;
    /* 起動後に 1 回、現在値を作る。USB が既に繋がっていれば見張りもここから始まる */
    request_send(1000);
    return 0;
}

SYS_INIT(ln_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);
