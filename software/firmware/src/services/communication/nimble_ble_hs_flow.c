/*
 * NimBLE-Arduino's nimble/nimble/host/src/ble_hs_flow.c (host flow control; the same file in
 * 2.4.0 to 2.6.1), built in the project so it replaces the library's copy at link time: this
 * file defines every external symbol of that object, so the linker never pulls it from the
 * library archive.
 *
 * Two changes:
 *
 * 1. The library reported every release of an ACL pool entry to the controller as a finished
 *    packet, even entries the host had filled itself while sending a long attribute value.
 *    Those reports let the controller believe the host had room it did not have; it then sent
 *    more packets than the pool holds, and the host reset itself (BLE_HS_ECONTROLLER),
 *    dropping every link. Here only entries that carried incoming data are reported.
 *
 * 2. When a link drops, the packets of that link the host still holds (the first half of a
 *    long write, a reply that was waiting to go out) are reported too. They are released only
 *    after the link is gone, when the library could no longer tell whose they were, and the
 *    ESP32's controller counts a packet as held until it is reported, also across links. The
 *    reports too many of point 1 used to hide that; without them each lost packet would have
 *    taken one of the 12 places away until the next restart. The count since the last report
 *    starts at zero again as well, so a remote that is back at once does not add to it.
 *
 * Both faults are still in NimBLE-Arduino 2.6.1. Delete this file once the pinned version
 * has them fixed (apache/mynewt-nimble#2480, espressif/esp-nimble#135).
 */
/*
 * Licensed to the Apache Software Foundation (ASF) under one
 * or more contributor license agreements.  See the NOTICE file
 * distributed with this work for additional information
 * regarding copyright ownership.  The ASF licenses this file
 * to you under the Apache License, Version 2.0 (the
 * "License"); you may not use this file except in compliance
 * with the License.  You may obtain a copy of the License at
 *
 *  http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing,
 * software distributed under the License is distributed on an
 * "AS IS" BASIS, WITHOUT WARRANTIES OR CONDITIONS OF ANY
 * KIND, either express or implied.  See the License for the
 * specific language governing permissions and limitations
 * under the License.
 */

#include "NimBLECppVersion.h"
#include <stdbool.h>
#include "nimble/porting/nimble/include/syscfg/syscfg.h"
#include "nimble/nimble/host/src/ble_hs_priv.h"

/* A copy must not outlive its original unnoticed. */
#if NIMBLE_CPP_VERSION != NIMBLE_CPP_VERSION_VAL(2, 6, 0)
#error "NimBLE-Arduino changed: compare its ble_hs_flow.c with this copy, then name the new version here."
#endif

#if MYNEWT_VAL(BLE_HS_FLOW_CTRL)

#define BLE_HS_FLOW_ITVL_TICKS  \
    ble_npl_time_ms_to_ticks32(MYNEWT_VAL(BLE_HS_FLOW_CTRL_ITVL))

/**
 * The number of freed buffers since the most-recent
 * number-of-completed-packets event was sent.  This is used to determine if an
 * immediate event transmission is required.
 */
static uint16_t ble_hs_flow_num_completed_pkts;

/** Periodically sends number-of-completed-packets events.  */
static struct ble_npl_callout ble_hs_flow_timer;

static ble_npl_event_fn ble_hs_flow_event_cb;

static struct ble_npl_event ble_hs_flow_ev;

/* Connection handle associated with each mbuf in ACL pool */
static uint16_t ble_hs_flow_mbuf_conn_handle[ MYNEWT_VAL(BLE_TRANSPORT_ACL_FROM_LL_COUNT) ];

/**
 * Set for a pool entry while it carries an incoming ACL packet the controller
 * has not yet been told about.  Entries the host fills with its own outgoing
 * data (a long attribute value appended to a reply) stay clear, and their
 * release is not reported.  Cleared under the host lock, so that a packet is
 * counted once: when it is released or when its link drops.
 */
static uint8_t ble_hs_flow_mbuf_rx_pending[ MYNEWT_VAL(BLE_TRANSPORT_ACL_FROM_LL_COUNT) ];

/* Bench build only: counts what passes through this file and changes nothing. */
struct ble_hs_flow_bench {
    uint32_t received;   /* packets that arrived */
    uint32_t done;       /* of these, released while their link was up */
    uint32_t late;       /* of these, released after their link was gone */
    uint32_t own;        /* entries released that the host had filled itself */
    uint32_t reported;   /* told to the controller */
    uint32_t held;       /* packets the host still held when their link dropped */
    uint32_t drops;      /* links that dropped */
    uint32_t peak;       /* highest count between two reports */
    uint32_t resets;     /* resets of the host asked for here */
    uint32_t starts;     /* starts of the host */
    uint32_t chip;       /* what the controller believes the host still holds */
    uint32_t chip_peak;
};
static struct ble_hs_flow_bench bench;
static uint8_t bench_packet[ MYNEWT_VAL(BLE_TRANSPORT_ACL_FROM_LL_COUNT) ];

int
ble_hs_flow_bench_read(uint32_t *out, int count)
{
    const uint32_t *from = (const uint32_t *)&bench;
    int i;

    for (i = 0; i < count && i < (int)(sizeof bench / sizeof *from); i++) {
        out[i] = __atomic_load_n(&from[i], __ATOMIC_RELAXED);
    }
    if (count >= 17) {
        out[12] = MYNEWT_VAL(BLE_TRANSPORT_ACL_FROM_LL_COUNT);
        out[13] = MYNEWT_VAL(BLE_TRANSPORT_ACL_SIZE);
        out[14] = MYNEWT_VAL(BLE_HS_FLOW_CTRL_ITVL);
        out[15] = MYNEWT_VAL(BLE_HS_FLOW_CTRL_THRESH);
        out[16] = MYNEWT_VAL(BLE_HS_FLOW_CTRL_TX_ON_DISCONNECT);
    }
    return i;
}

static void
bench_add(uint32_t *counter, uint32_t by)
{
    __atomic_fetch_add(counter, by, __ATOMIC_RELAXED);
}

static void
bench_max(uint32_t *counter, uint32_t value)
{
    if (value > *counter) {
        *counter = value;
    }
}

/* The controller's own count stops at zero. */
static void
bench_report(uint32_t by)
{
    uint32_t old = __atomic_load_n(&bench.chip, __ATOMIC_RELAXED);
    uint32_t left;

    bench_add(&bench.reported, by);
    do {
        left = old > by ? old - by : 0;
    } while (!__atomic_compare_exchange_n(&bench.chip, &old, left, false, __ATOMIC_RELAXED, __ATOMIC_RELAXED));
}

static inline int
ble_hs_flow_mbuf_index(const struct os_mbuf *om)
{
    const struct os_mempool *mp = om->om_omp->omp_pool;
    uintptr_t addr = (uintptr_t)om;
    int idx;

    idx = (addr - mp->mp_membuf_addr) / mp->mp_block_size;

    BLE_HS_DBG_ASSERT(mp->mp_membuf_addr + idx * mp->mp_block_size == addr);

    return idx;
}

static int
ble_hs_flow_tx_num_comp_pkts(void)
{
    uint8_t buf[
        sizeof(struct ble_hci_cb_host_num_comp_pkts_cp) +
        sizeof(struct ble_hci_cb_host_num_comp_pkts_entry)
    ];
    struct ble_hci_cb_host_num_comp_pkts_cp *cmd = (void *) buf;
    struct ble_hs_conn *conn;
    int rc;

    BLE_HS_DBG_ASSERT(ble_hs_locked_by_cur_task());

    /* For each connection with completed packets, send a separate
     * host-number-of-completed-packets command.
     */
    for (conn = ble_hs_conn_first();
         conn != NULL;
         conn = SLIST_NEXT(conn, bhc_next)) {

        if (conn->bhc_completed_pkts > 0) {
            /* Only specify one connection per command. */
            /* TODO could combine this in single HCI command */
            cmd->handles = 1;

            /* Append entry for this connection. */
            cmd->h[0].handle = htole16(conn->bhc_handle);
            cmd->h[0].count = htole16(conn->bhc_completed_pkts);

            bench_report(conn->bhc_completed_pkts);
            conn->bhc_completed_pkts = 0;

            /* The host-number-of-completed-packets command does not elicit a
             * response from the controller, so don't use the normal blocking
             * HCI API when sending it.
             */
            rc = ble_hs_hci_cmd_tx_no_rsp(
                BLE_HCI_OP(BLE_HCI_OGF_CTLR_BASEBAND,
                           BLE_HCI_OCF_CB_HOST_NUM_COMP_PKTS),
                buf, sizeof(buf));
            if (rc != 0) {
                return rc;
            }
        }
    }

    return 0;
}

static void
ble_hs_flow_event_cb(struct ble_npl_event *ev)
{
    int rc;

    ble_hs_lock();

    if (ble_hs_flow_num_completed_pkts > 0) {
        rc = ble_hs_flow_tx_num_comp_pkts();
        if (rc != 0) {
            ble_hs_sched_reset(rc);
        }

        ble_hs_flow_num_completed_pkts = 0;
    }

    ble_hs_unlock();
}

static void
ble_hs_flow_inc_completed_pkts(struct ble_hs_conn *conn)
{
    uint16_t num_free;

    int rc;

    BLE_HS_DBG_ASSERT(ble_hs_locked_by_cur_task());

    conn->bhc_completed_pkts++;
    ble_hs_flow_num_completed_pkts++;
    bench_max(&bench.peak, ble_hs_flow_num_completed_pkts);

    if (ble_hs_flow_num_completed_pkts > MYNEWT_VAL(BLE_TRANSPORT_ACL_FROM_LL_COUNT)) {
        bench_add(&bench.resets, 1);
        ble_hs_sched_reset(BLE_HS_ECONTROLLER);
        return;
    }

    /* If the number of free buffers is at or below the configured threshold,
     * send an immediate number-of-copmleted-packets event.
     */
    num_free = MYNEWT_VAL(BLE_TRANSPORT_ACL_FROM_LL_COUNT) -
               ble_hs_flow_num_completed_pkts;
    if (num_free <= MYNEWT_VAL(BLE_HS_FLOW_CTRL_THRESH)) {
        ble_npl_eventq_put(ble_hs_evq_get(), &ble_hs_flow_ev);
        ble_npl_callout_stop(&ble_hs_flow_timer);
    } else if (ble_hs_flow_num_completed_pkts == 1) {
        rc = ble_npl_callout_reset(&ble_hs_flow_timer, BLE_HS_FLOW_ITVL_TICKS);
        BLE_HS_DBG_ASSERT_EVAL(rc == 0);
    }
}

static os_error_t
ble_hs_flow_acl_free(struct os_mempool_ext *mpe, void *data, void *arg)
{
    struct ble_hs_conn *conn;
    const struct os_mbuf *om;
    uint16_t conn_handle;
    uint8_t rx_pending;
    int idx;
    int rc;
    uint8_t packet;

    om = data;

    idx = ble_hs_flow_mbuf_index(om);
    packet = __atomic_exchange_n(&bench_packet[idx], 0, __ATOMIC_RELAXED);

    /* Allow nested locks - there are too many places where acl buffers can get
     * freed.
     */
    ble_hs_lock_nested();

    conn_handle = ble_hs_flow_mbuf_conn_handle[idx];
    rx_pending = ble_hs_flow_mbuf_rx_pending[idx];
    ble_hs_flow_mbuf_rx_pending[idx] = 0;

    /* Free the mbuf back to its pool. */
    rc = os_memblock_put_from_cb(&mpe->mpe_mp, data);

    if (!packet) {
        bench_add(&bench.own, 1);
    } else {
        bench_add(rx_pending ? &bench.done : &bench.late, 1);
    }

    /* Host-owned entries go back to the pool unreported. */
    if (rc == 0 && rx_pending) {
        conn = ble_hs_conn_find(conn_handle);
        if (conn != NULL) {
            ble_hs_flow_inc_completed_pkts(conn);
        }
    }

    ble_hs_unlock_nested();

    return rc;
}
#endif /* MYNEWT_VAL(BLE_HS_FLOW_CTRL) */

void
ble_hs_flow_connection_broken(uint16_t conn_handle)
{
#if MYNEWT_VAL(BLE_HS_FLOW_CTRL) &&                 \
    MYNEWT_VAL(BLE_HS_FLOW_CTRL_TX_ON_DISCONNECT)
    struct ble_hs_conn *conn;
    int i;

    ble_hs_lock();
    bench_add(&bench.drops, 1);

    /* Count what the host still holds of this link.  The controller sent all
     * of it before it announced the disconnection, and it is released right
     * after this, when the connection can no longer be found.
     */
    conn = ble_hs_conn_find(conn_handle);
    if (conn != NULL) {
        for (i = 0; i < MYNEWT_VAL(BLE_TRANSPORT_ACL_FROM_LL_COUNT); i++) {
            if (ble_hs_flow_mbuf_rx_pending[i] &&
                ble_hs_flow_mbuf_conn_handle[i] == conn_handle) {
                ble_hs_flow_mbuf_rx_pending[i] = 0;
                conn->bhc_completed_pkts++;
                bench_add(&bench.held, 1);
            }
        }
    }

    /* This reports every connection: the count starts again. */
    if (ble_hs_flow_tx_num_comp_pkts() == 0) {
        ble_hs_flow_num_completed_pkts = 0;
    }

    ble_hs_unlock();
#endif
}

/**
 * Associates incoming data packet with a connection handle of the sender.
 *
 * If flow control is disabled, this function is a no-op.
 */
void
ble_hs_flow_track_data_mbuf(struct os_mbuf *om)
{
#if MYNEWT_VAL(BLE_HS_FLOW_CTRL)
    const struct hci_data_hdr *hdr;
    int idx = ble_hs_flow_mbuf_index(om);

    bench_add(&bench.received, 1);
    bench_add(&bench.chip, 1);
    bench_max(&bench.chip_peak, bench.chip);
    __atomic_store_n(&bench_packet[idx], 1, __ATOMIC_RELAXED);

    hdr = (void *)om->om_data;
    ble_hs_flow_mbuf_conn_handle[idx] = BLE_HCI_DATA_HANDLE(hdr->hdh_handle_pb_bc);
    ble_hs_flow_mbuf_rx_pending[idx] = 1;
#endif
}

/**
 * Sends the HCI commands to the controller required for enabling host flow
 * control.
 *
 * If flow control is disabled, this function is a no-op.
 */
int
ble_hs_flow_startup(void)
{
#if MYNEWT_VAL(BLE_HS_FLOW_CTRL)
    struct ble_hci_cb_ctlr_to_host_fc_cp enable_cmd;
    struct ble_hci_cb_host_buf_size_cp buf_size_cmd = {
            .acl_data_len = htole16(MYNEWT_VAL(BLE_TRANSPORT_ACL_SIZE)),
            .acl_num = htole16(MYNEWT_VAL(BLE_TRANSPORT_ACL_FROM_LL_COUNT)),
    };
    int rc;

    /* Remove previous event from queue, if any*/
    ble_npl_eventq_remove(ble_hs_evq_get(), &ble_hs_flow_ev);
   

#if MYNEWT_VAL(SELFTEST)
    ble_npl_callout_stop(&ble_hs_flow_timer);
#endif

    enable_cmd.enable = BLE_HCI_CTLR_TO_HOST_FC_ACL;

    rc = ble_hs_hci_cmd_tx(BLE_HCI_OP(BLE_HCI_OGF_CTLR_BASEBAND,
                                      BLE_HCI_OCF_CB_SET_CTLR_TO_HOST_FC),
                           &enable_cmd, sizeof(enable_cmd), NULL, 0);
    if (rc != 0) {
        return rc;
    }

    rc = ble_hs_hci_cmd_tx(BLE_HCI_OP(BLE_HCI_OGF_CTLR_BASEBAND,
                                      BLE_HCI_OCF_CB_HOST_BUF_SIZE),
                           &buf_size_cmd, sizeof(buf_size_cmd), NULL, 0);
    if (rc != 0) {
        enable_cmd.enable = BLE_HCI_CTLR_TO_HOST_FC_OFF;
        ble_hs_hci_cmd_tx(BLE_HCI_OP(BLE_HCI_OGF_CTLR_BASEBAND,
                                     BLE_HCI_OCF_CB_SET_CTLR_TO_HOST_FC),
                          &enable_cmd, sizeof(enable_cmd), NULL, 0);
        return rc;
    }

    bench_add(&bench.starts, 1);
    __atomic_store_n(&bench.chip, 0, __ATOMIC_RELAXED);

    /* Flow control successfully enabled. */
    ble_hs_flow_num_completed_pkts = 0;
#if SOC_ESP_NIMBLE_CONTROLLER && CONFIG_BT_CONTROLLER_ENABLED
    ble_hci_trans_set_acl_free_cb(ble_hs_flow_acl_free, NULL);
#else
    ble_transport_register_put_acl_from_ll_cb(ble_hs_flow_acl_free);
#endif
    ble_npl_callout_init(&ble_hs_flow_timer, ble_hs_evq_get(),
                         ble_hs_flow_event_cb, NULL);
#endif

    return 0;
}

void
ble_hs_flow_stop(void)
{
#if MYNEWT_VAL(BLE_HS_FLOW_CTRL)
    ble_npl_callout_deinit(&ble_hs_flow_timer);
#endif
}

void
ble_hs_flow_init(void)
{
#if MYNEWT_VAL(BLE_HS_FLOW_CTRL)
    ble_npl_event_init(&ble_hs_flow_ev, ble_hs_flow_event_cb, NULL);
    ble_npl_callout_init(&ble_hs_flow_timer, ble_hs_evq_get(),
                         ble_hs_flow_event_cb, NULL);
#endif //MYNEWT_VAL(BLE_HS_FLOW_CTRL)
}

void
ble_hs_flow_deinit(void)
{
#if MYNEWT_VAL(BLE_HS_FLOW_CTRL)
    ble_npl_event_deinit(&ble_hs_flow_ev);
    ble_npl_callout_deinit(&ble_hs_flow_timer);
#endif //MYNEWT_VAL(BLE_HS_FLOW_CTRL)
}
