#include <unity.h>

#include <vector>

#include "nimble/nimble/host/src/ble_hs_priv.h"

// services/communication/nimble_ble_hs_flow.c with the two sides it stands
// between: the ESP32's Bluetooth controller, which sends at most 12 packets
// that nobody has reported to it as done, and the host, whose 12 buffers hold
// those packets and also the long replies it builds itself.

namespace {

constexpr int ROOM = 12;
constexpr uint16_t REMOTE = 0;
constexpr uint16_t PHONE = 1;

struct Buffer {
    os_mbuf om;
    uint8_t data[32];
};

Buffer buffers[ROOM];
bool taken[ROOM];
os_mempool_ext pool;
os_mbuf_pool mbufPool;
os_mempool_put_fn *onFree;

std::vector<ble_hs_conn *> links;
int lockDepth;
ble_npl_event *queued;
ble_npl_callout *armed;

// The controller's side
int unreported;   // packets it sent that were not reported as done
int reportedTooMany;
int hostResets;

ble_hs_conn *linkUp(uint16_t handle) {
    auto *link = new ble_hs_conn{};
    link->bhc_handle = handle;
    link->bhc_next.sle_next = links.empty() ? nullptr : links.back();
    links.push_back(link);
    return link;
}

os_mbuf *takeBuffer() {
    for (int i = 0; i < ROOM; ++i) {
        if (taken[i]) continue;
        taken[i] = true;
        buffers[i].om.om_data = buffers[i].data;
        buffers[i].om.om_omp = &mbufPool;
        return &buffers[i].om;
    }
    TEST_FAIL_MESSAGE("no buffer left: the controller was told of room that is not there");
    return nullptr;
}

bool controllerMaySend() { return unreported < ROOM; }

// A packet arrives: the controller's task hands it to the host.
os_mbuf *receive(uint16_t handle) {
    TEST_ASSERT_TRUE_MESSAGE(controllerMaySend(), "the controller has no room left to send into");
    ++unreported;
    os_mbuf *packet = takeBuffer();
    reinterpret_cast<hci_data_hdr *>(packet->om_data)->hdh_handle_pb_bc =
        0x2000 | handle;
    ble_hs_flow_track_data_mbuf(packet);
    return packet;
}

void release(os_mbuf *buffer) {
    TEST_ASSERT_EQUAL(0, onFree(&pool, buffer, nullptr));
}

// A long read: the reply grows in the request's buffer and needs one more.
void readLongValue(uint16_t handle) {
    os_mbuf *request = receive(handle);
    os_mbuf *more = takeBuffer();
    release(request);
    release(more);
}

// The host task gets to its queued event, or a second passes.
void hostTurn() {
    if (ble_npl_event *event = queued) {
        queued = nullptr;
        event->fn(event);
    }
}
void aSecondPasses() {
    hostTurn();
    if (ble_npl_callout *timer = armed) {
        armed = nullptr;
        timer->fn(nullptr);
    }
}

// As ble_gap_conn_broken(): the link's packets are reported first, then the
// connection goes, and only then what the host still held of it.
void linkDrops(uint16_t handle, const std::vector<os_mbuf *> &held = {}) {
    ble_hs_flow_connection_broken(handle);
    for (auto it = links.begin(); it != links.end(); ++it) {
        if ((*it)->bhc_handle != handle) continue;
        for (ble_hs_conn *other : links)
            if (other->bhc_next.sle_next == *it)
                other->bhc_next.sle_next = (*it)->bhc_next.sle_next;
        delete *it;
        links.erase(it);
        break;
    }
    for (os_mbuf *buffer : held) release(buffer);
}

}  // namespace

extern "C" {
int ble_hs_hci_cmd_tx(uint16_t, const void *, uint8_t, void *, uint8_t) { return 0; }
int ble_hs_hci_cmd_tx_no_rsp(uint16_t, const void *cmd, uint8_t) {
    const auto *report = static_cast<const ble_hci_cb_host_num_comp_pkts_cp *>(cmd);
    unreported -= report->h[0].count;
    if (unreported < 0) {  // the controller stops at zero
        reportedTooMany -= unreported;
        unreported = 0;
    }
    return 0;
}
os_error_t os_memblock_put_from_cb(os_mempool *, void *block) {
    for (int i = 0; i < ROOM; ++i)
        if (block == &buffers[i].om) taken[i] = false;
    return 0;
}
void ble_transport_register_put_acl_from_ll_cb(os_mempool_put_fn *cb) { onFree = cb; }

ble_npl_eventq *ble_hs_evq_get(void) { return nullptr; }
void ble_npl_event_init(ble_npl_event *ev, ble_npl_event_fn *fn, void *) { ev->fn = fn; }
void ble_npl_event_deinit(ble_npl_event *) {}
void ble_npl_eventq_put(ble_npl_eventq *, ble_npl_event *ev) { queued = ev; }
void ble_npl_eventq_remove(ble_npl_eventq *, ble_npl_event *) { queued = nullptr; }
int ble_npl_callout_init(ble_npl_callout *timer, ble_npl_eventq *, ble_npl_event_fn *fn, void *) {
    timer->fn = fn;
    return 0;
}
int ble_npl_callout_reset(ble_npl_callout *timer, uint32_t) {
    armed = timer;
    return 0;
}
void ble_npl_callout_stop(ble_npl_callout *) { armed = nullptr; }
void ble_npl_callout_deinit(ble_npl_callout *) { armed = nullptr; }
uint32_t ble_npl_time_ms_to_ticks32(uint32_t ms) { return ms; }

ble_hs_conn *ble_hs_conn_first(void) { return links.empty() ? nullptr : links.back(); }
ble_hs_conn *ble_hs_conn_find(uint16_t handle) {
    TEST_ASSERT_GREATER_THAN(0, lockDepth);
    for (ble_hs_conn *link : links)
        if (link->bhc_handle == handle) return link;
    return nullptr;
}
void ble_hs_lock(void) { ++lockDepth; }
void ble_hs_unlock(void) { --lockDepth; }
void ble_hs_lock_nested(void) { ++lockDepth; }
void ble_hs_unlock_nested(void) { --lockDepth; }
int ble_hs_locked_by_cur_task(void) { return lockDepth > 0; }
void ble_hs_sched_reset(int) { ++hostResets; }
}

void setUp() {
    for (ble_hs_conn *link : links) delete link;
    links.clear();
    for (bool &one : taken) one = false;
    pool.mpe_mp.mp_block_size = sizeof(Buffer);
    pool.mpe_mp.mp_membuf_addr = reinterpret_cast<uintptr_t>(&buffers[0]);
    mbufPool.omp_pool = &pool.mpe_mp;
    lockDepth = unreported = reportedTooMany = hostResets = 0;
    queued = nullptr;
    armed = nullptr;
    ble_hs_flow_init();
    TEST_ASSERT_EQUAL(0, ble_hs_flow_startup());
}

void tearDown() {
    TEST_ASSERT_EQUAL_MESSAGE(0, lockDepth, "the host lock was not given back");
    ble_hs_flow_deinit();
}

void test_a_packet_is_reported_within_a_second() {
    linkUp(REMOTE);
    release(receive(REMOTE));
    TEST_ASSERT_EQUAL(1, unreported);
    aSecondPasses();
    TEST_ASSERT_EQUAL(0, unreported);
}

void test_a_long_reply_is_not_reported_as_a_packet() {
    linkUp(REMOTE);
    readLongValue(REMOTE);
    aSecondPasses();
    TEST_ASSERT_EQUAL(0, unreported);
    TEST_ASSERT_EQUAL(0, reportedTooMany);
}

// This is what took every link down: eight reads of the state counted as
// sixteen packets, more than there is room for, and the host reset itself.
void test_a_burst_of_long_reads_does_not_reset_the_host() {
    linkUp(REMOTE);
    for (int i = 0; i < 8; ++i) readLongValue(REMOTE);
    TEST_ASSERT_EQUAL(0, hostResets);
    aSecondPasses();
    TEST_ASSERT_EQUAL(0, unreported);
    TEST_ASSERT_EQUAL(0, reportedTooMany);
}

void test_all_the_room_may_be_used_at_once() {
    linkUp(REMOTE);
    std::vector<os_mbuf *> packets;
    while (controllerMaySend()) packets.push_back(receive(REMOTE));
    TEST_ASSERT_EQUAL(ROOM, static_cast<int>(packets.size()));
    for (os_mbuf *packet : packets) release(packet);
    hostTurn();
    TEST_ASSERT_EQUAL(0, hostResets);
    TEST_ASSERT_EQUAL(0, unreported);
}

// The first half of a long write, a reply that waited to go out, or a packet
// the host had not read yet when the link went.
void test_what_a_dropped_link_leaves_behind_is_reported_once() {
    linkUp(REMOTE);
    release(receive(REMOTE));
    const std::vector<os_mbuf *> held = {receive(REMOTE), receive(REMOTE)};
    linkDrops(REMOTE, held);
    TEST_ASSERT_EQUAL(0, unreported);
    aSecondPasses();
    TEST_ASSERT_EQUAL(0, reportedTooMany);
}

void test_the_buffers_of_the_host_are_not_reported_at_a_drop() {
    linkUp(REMOTE);
    const std::vector<os_mbuf *> held = {receive(REMOTE), takeBuffer()};
    linkDrops(REMOTE, held);
    aSecondPasses();
    TEST_ASSERT_EQUAL(0, unreported);
    TEST_ASSERT_EQUAL(0, reportedTooMany);
}

void test_lost_links_do_not_use_up_the_room() {
    for (int i = 0; i < 100; ++i) {
        linkUp(REMOTE);
        const std::vector<os_mbuf *> held = {receive(REMOTE)};
        linkDrops(REMOTE, held);
    }
    TEST_ASSERT_EQUAL(0, unreported);
}

void test_another_link_keeps_its_packets_through_a_drop() {
    linkUp(REMOTE);
    linkUp(PHONE);
    os_mbuf *phones = receive(PHONE);
    const std::vector<os_mbuf *> held = {receive(REMOTE)};
    linkDrops(REMOTE, held);
    TEST_ASSERT_EQUAL(1, unreported);
    release(phones);
    aSecondPasses();
    TEST_ASSERT_EQUAL(0, unreported);
    TEST_ASSERT_EQUAL(0, reportedTooMany);
}

// Nine packets wait for their report when the link drops, and the remote is
// back with nine more before the second is over.
void test_a_remote_that_is_back_at_once_starts_counting_at_zero() {
    linkUp(REMOTE);
    for (int i = 0; i < 9; ++i) release(receive(REMOTE));
    linkDrops(REMOTE);
    TEST_ASSERT_EQUAL(0, unreported);
    linkUp(REMOTE);
    for (int i = 0; i < 9; ++i) release(receive(REMOTE));
    TEST_ASSERT_EQUAL(0, hostResets);
    aSecondPasses();
    TEST_ASSERT_EQUAL(0, unreported);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_a_packet_is_reported_within_a_second);
    RUN_TEST(test_a_long_reply_is_not_reported_as_a_packet);
    RUN_TEST(test_a_burst_of_long_reads_does_not_reset_the_host);
    RUN_TEST(test_all_the_room_may_be_used_at_once);
    RUN_TEST(test_what_a_dropped_link_leaves_behind_is_reported_once);
    RUN_TEST(test_the_buffers_of_the_host_are_not_reported_at_a_drop);
    RUN_TEST(test_lost_links_do_not_use_up_the_room);
    RUN_TEST(test_another_link_keeps_its_packets_through_a_drop);
    RUN_TEST(test_a_remote_that_is_back_at_once_starts_counting_at_zero);
    return UNITY_END();
}
