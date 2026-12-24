#pragma once

// The part of NimBLE's host that ble_hs_flow.c uses. main.cpp plays the rest:
// the pool of packet buffers, the event queue, the timer and the controller.

#include <assert.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BLE_HS_ECONTROLLER 12
#define BLE_HS_DBG_ASSERT(x) assert(x)
#define BLE_HS_DBG_ASSERT_EVAL(x) assert(x)
#define SLIST_NEXT(elm, field) ((elm)->field.sle_next)
#define htole16(x) ((uint16_t)(x))

// Host controller interface
#define BLE_HCI_OP(ogf, ocf) (((ogf) << 10) | (ocf))
#define BLE_HCI_OGF_CTLR_BASEBAND 0x03
#define BLE_HCI_OCF_CB_SET_CTLR_TO_HOST_FC 0x0031
#define BLE_HCI_OCF_CB_HOST_BUF_SIZE 0x0033
#define BLE_HCI_OCF_CB_HOST_NUM_COMP_PKTS 0x0035
#define BLE_HCI_CTLR_TO_HOST_FC_OFF 0
#define BLE_HCI_CTLR_TO_HOST_FC_ACL 1
#define BLE_HCI_DATA_HANDLE(handle_pb_bc) ((handle_pb_bc) & 0x0fff)

struct hci_data_hdr {
    uint16_t hdh_handle_pb_bc;
    uint16_t hdh_len;
};
struct ble_hci_cb_ctlr_to_host_fc_cp {
    uint8_t enable;
};
struct ble_hci_cb_host_buf_size_cp {
    uint16_t acl_data_len;
    uint8_t sco_data_len;
    uint16_t acl_num;
    uint16_t sco_num;
};
struct ble_hci_cb_host_num_comp_pkts_entry {
    uint16_t handle;
    uint16_t count;
};
struct ble_hci_cb_host_num_comp_pkts_cp {
    uint8_t handles;
    struct ble_hci_cb_host_num_comp_pkts_entry h[];
};
int ble_hs_hci_cmd_tx(uint16_t opcode, const void *cmd, uint8_t cmd_len,
                      void *rsp, uint8_t rsp_len);
int ble_hs_hci_cmd_tx_no_rsp(uint16_t opcode, const void *cmd,
                             uint8_t cmd_len);

// Packet buffers
typedef int os_error_t;
struct os_mempool {
    uint32_t mp_block_size;
    uintptr_t mp_membuf_addr;
};
struct os_mempool_ext {
    struct os_mempool mpe_mp;
};
struct os_mbuf_pool {
    struct os_mempool *omp_pool;
};
struct os_mbuf {
    uint8_t *om_data;
    struct os_mbuf_pool *om_omp;
};
typedef os_error_t os_mempool_put_fn(struct os_mempool_ext *mpe, void *data,
                                     void *arg);
os_error_t os_memblock_put_from_cb(struct os_mempool *mp, void *block);
void ble_transport_register_put_acl_from_ll_cb(os_mempool_put_fn *cb);

// Events and the timer
struct ble_npl_event;
typedef void ble_npl_event_fn(struct ble_npl_event *ev);
struct ble_npl_event {
    ble_npl_event_fn *fn;
};
struct ble_npl_eventq;
struct ble_npl_callout {
    ble_npl_event_fn *fn;
};
struct ble_npl_eventq *ble_hs_evq_get(void);
void ble_npl_event_init(struct ble_npl_event *ev, ble_npl_event_fn *fn,
                        void *arg);
void ble_npl_event_deinit(struct ble_npl_event *ev);
void ble_npl_eventq_put(struct ble_npl_eventq *evq, struct ble_npl_event *ev);
void ble_npl_eventq_remove(struct ble_npl_eventq *evq,
                           struct ble_npl_event *ev);
int ble_npl_callout_init(struct ble_npl_callout *timer,
                         struct ble_npl_eventq *evq, ble_npl_event_fn *fn,
                         void *arg);
int ble_npl_callout_reset(struct ble_npl_callout *timer, uint32_t ticks);
void ble_npl_callout_stop(struct ble_npl_callout *timer);
void ble_npl_callout_deinit(struct ble_npl_callout *timer);
uint32_t ble_npl_time_ms_to_ticks32(uint32_t ms);

// Connections and the host lock
struct ble_hs_conn {
    struct {
        struct ble_hs_conn *sle_next;
    } bhc_next;
    uint16_t bhc_handle;
    uint16_t bhc_completed_pkts;
};
struct ble_hs_conn *ble_hs_conn_first(void);
struct ble_hs_conn *ble_hs_conn_find(uint16_t conn_handle);
void ble_hs_lock(void);
void ble_hs_unlock(void);
void ble_hs_lock_nested(void);
void ble_hs_unlock_nested(void);
int ble_hs_locked_by_cur_task(void);
void ble_hs_sched_reset(int reason);

// ble_hs_flow.c
void ble_hs_flow_init(void);
int ble_hs_flow_startup(void);
void ble_hs_flow_track_data_mbuf(struct os_mbuf *om);
void ble_hs_flow_connection_broken(uint16_t conn_handle);
void ble_hs_flow_stop(void);
void ble_hs_flow_deinit(void);

#ifdef __cplusplus
}
#endif
