// The control lease between a controller (a phone, a page) and the OSSM, with
// several clients connected: a controller that goes quiet, and a stop from a
// client that doesn't hold the lease (researchanddesire/rad-app#3631, #3641).
// Also here, because it needs the same server: what a client reads as the
// OSSM's state when that text is long (state_json.hpp).
//
// Real here: the RAD BLE server that the image runs (RadBle.cpp of the pinned
// library, on the library's own stand-ins for the device), and the firmware's
// rules for whose motion it is, which speeds count and what happens when a
// controller goes. The OSSM around them is a stand-in: what its state machine
// does with a menu request or a stop is in test_state_table, and how a drawn
// pattern brakes in test_drawn_controller.

// ArduinoFake comes first in the include path, so <Arduino.h> is always its
// header. It is read here, and the names that the library's stand-ins define
// as well get another name after it.
#include <Arduino.h>
#undef min
#undef max
#undef abs
#undef round
#undef constrain
#define String DeviceString
#define Serial deviceSerial
#define millis deviceMillis
#define delay deviceDelay
#define ARDUINOJSON_ENABLE_ARDUINO_STRING 1

#include "../tests/native/host/HostDevice.h"
#include "RadBle.cpp"
#include "RadBleResponse.cpp"

#include <unity.h>

#include <optional>
#include <string>
#include <vector>

#include "../../src/services/communication/controller_loss.h"
#include "../../src/services/communication/leased_speed.h"
#include "../../src/services/communication/remote_request.h"
#include "../../src/services/communication/text_commands.h"
#include "../../src/utils/bounded_queue.h"

// The builder of the state text writes a position with two decimals, which the
// library's stand-in for String can't.
struct StateString : DeviceString {
    using DeviceString::DeviceString;
    StateString(const DeviceString &text) : DeviceString(text) {}
    StateString(float value, int decimals) {
        char text[24];
        std::snprintf(text, sizeof(text), "%.*f", decimals, value);
        *this += text;
    }
};
#undef String
#define String StateString
#include "../../src/ossm/state_json.hpp"
#undef String
#define String DeviceString

namespace {

constexpr uint16_t PAGE = 1;    // drives
constexpr uint16_t REMOTE = 2;  // also connected

constexpr uint16_t STOP = radble::RESOURCE_READABLE | radble::RESOURCE_WRITABLE |
                          radble::RESOURCE_AVAILABLE | radble::RESOURCE_SAFETY_CRITICAL;
constexpr uint16_t LEASED = STOP | radble::RESOURCE_LEASE_REQUIRED;

const radble::Resource RESOURCES[] = {
    {"emergency", "target.emergencyStop", "target", "event", "", STOP, ""},
    {"menu", "target.menu", "target", "event", "", LEASED, ""},
    {"home", "target.home", "target", "event", "", LEASED, ""},
    {"stroke_engine", "target.strokeEngine", "target", "event", "", LEASED, ""},
    {"speed", "motion.speed", "setting", "int", "percent", LEASED, ""},
    {"depth", "motion.depth", "setting", "int", "percent", LEASED, ""},
};

// One at a time: the library's stand-ins hold one device.
class Ossm {
public:
    std::string state = "menu.idle";
    std::string stateText = R"({"state":"test"})";  // what the firmware hands to the library
    std::optional<float> speedBLE;
    bool homed = true;
    bool drawnMoves = false;   // a client's drawing plays, or still brakes
    bool menuAfterBrake = false;
    int menuRequests = 0;
    uint32_t menuRequestedAt = 0;
    uint32_t commandMs = 0;  // how long the OSSM takes for a command
    motion_link::Owner owner;
    motion_link::DisconnectSpeed ramp;
    // The speed knob's side (app_speed.h, knob_limit.h).
    app_speed::Limit limit;
    knob_limit::Requests requestsWithoutKnob;
    bool capped = true;
    BoundedQueue<std::string, 64> queue;

    Ossm() {
        host::clients.clear();
        host::answers.clear();
        radble::Config config{};
        config.identity = {"OSSM", "OSSM", radble::OSSM_SERVICE_UUID, "1.0.0", "test", nullptr};
        config.resources = RESOURCES;
        config.resourceCount = std::size(RESOURCES);
        config.callbacks.commandHandler = [](JsonObjectConst request, void *self) {
            return static_cast<Ossm *>(self)->command(request);
        };
        config.callbacks.snapshotHandler = [](radble::Surface surface, void *self) -> String {
            if (surface != radble::Surface::State) return "{}";
            return static_cast<Ossm *>(self)->stateText.c_str();
        };
        config.callbacks.leaseStopHandler = [](uint16_t connection, void *self) {
            // As stopForExpiredLease(): this client is still linked.
            static_cast<Ossm *>(self)->controllerGone(motion_link::Gone::LeaseRanOut, connection,
                                                      host::clients.size() - 1);
        };
        config.context = this;
        config.security = radble::Security::Open;
        TEST_ASSERT_TRUE(server.begin(&gatt, config));
        NimBLEService *service = gatt.getServiceByUUID(radble::OSSM_SERVICE_UUID);
        requests = service->getCharacteristic("522b443a-4f53-534d-1000-420badbabe69");
        states = service->getCharacteristic("522b443a-4f53-534d-2000-420badbabe69");
        connect(PAGE);
    }
    ~Ossm() { server.end(); }

    bool strokes() const { return state == "strokeEngine.pattern" && speedBLE.value_or(0) > 0; }
    bool rests() const { return speedBLE.value_or(0) == 0 && !remote_request::isPlayMode(state); }

    void connect(uint16_t connection) {
        host::clients[connection] = {};
        server.onConnect(connection);
        host::runServerTask();
    }
    void drop(uint16_t connection) {
        host::clients.erase(connection);
        controllerGone(motion_link::Gone::LinkDropped, connection, host::clients.size());
        server.onDisconnect(connection);
        host::runServerTask();
    }
    // Time passes in steps, as the server task wakes up.
    void wait(uint32_t ms) {
        for (uint32_t gone = 0; gone < ms; gone += 50) {
            host::nowMs += 50;
            host::runServerTask();
            if (auto next = ramp.next(host::nowMs, speedBLE)) speedBLE = *next;
        }
    }

    // What a client gets that reads the state.
    std::string readState() const {
        const auto value = states->getValue();
        return {reinterpret_cast<const char *>(value.data()), value.size()};
    }

    // Queues a request, until the server task wakes up; returns its id.
    uint32_t write(uint16_t connection, const std::string &fields) {
        const uint32_t id = ++lastId;
        requests->clientWrites(connection,
                               R"({"v":1,"id":)" + std::to_string(id) + "," + fields + "}");
        return id;
    }
    // Sends a request; returns "ok" or the error's code.
    std::string send(uint16_t connection, const std::string &fields) {
        const uint32_t id = write(connection, fields);
        host::runServerTask();
        return codeOf(connection, id);
    }
    std::string codeOf(uint16_t connection, uint32_t id) {
        std::string code = "no answer";
        for (const auto &received : host::answers) {
            JsonDocument json;
            if (received.connection != connection || deserializeJson(json, received.json) ||
                json["id"] != id || json["stage"] == "accepted")
                continue;
            code = json["code"] | "ok";
            answer = json;
        }
        return code;
    }
    std::string set(uint16_t connection, const std::string &path, const std::string &more = "") {
        return send(connection, R"("op":"target.set","path":"target.)" + path + "\"" + more);
    }
    std::string speed(uint16_t connection, const std::string &value, const std::string &more = "") {
        return send(connection, R"("op":"setting.write","path":"motion.speed","args":{"value":)" +
                                    value + "}" + more);
    }
    // Takes the lease; returns the field that names it in a request.
    std::string acquire(uint16_t connection, int seconds, bool stopOnExpiry) {
        TEST_ASSERT_EQUAL_STRING(
            "ok", send(connection, R"("op":"control.acquire","args":{"ttl":)" + std::to_string(seconds) +
                                       (stopOnExpiry ? R"(,"onExpiry":"stop"})" : "}")).c_str());
        // The answer says whether this firmware stops: a page can rely on it.
        TEST_ASSERT_TRUE(answer["result"]["onExpiry"] == "stop" || !stopOnExpiry);
        return R"(,"lease":)" + std::to_string(answer["result"]["lease"].as<uint32_t>());
    }
    std::string renew(uint16_t connection, const std::string &lease) {
        return send(connection, R"("op":"control.renew","args":{"ttl":5})" + lease);
    }
    // The client strokes at 40 % under its lease.
    void drive(uint16_t connection, const std::string &lease) {
        TEST_ASSERT_EQUAL_STRING("ok", set(connection, "strokeEngine", lease).c_str());
        TEST_ASSERT_EQUAL_STRING("ok", speed(connection, "40", lease).c_str());
        TEST_ASSERT_TRUE(strokes());
        TEST_ASSERT_EQUAL_UINT16(connection, owner.owner());
    }
    // A client that speaks the text commands drives; it takes no lease.
    void text(uint16_t connection, const std::string &command) {
        queueText(connection, command);
        runText();
    }
    // The commands wait until the Bluetooth loop looks at them.
    void queueText(uint16_t connection, const std::string &command) {
        TEST_ASSERT_TRUE(motion_link::enqueueText<std::string>(
            owner, queue, connection, command, [this](float value) { speedBLE = value; }));
        if (owner.takeCommand(connection, command, [] {})) ramp.cancel();
    }
    void runText() {
        std::string command;
        while (queue.pop(command)) {
            if (command == "go:strokeEngine") state = "strokeEngine.pattern";
            else if (command.rfind("set:speed:", 0) == 0) speedBLE = std::stof(command.substr(10));
        }
    }

    // What the state machine makes of these events (test_state_table).
    void requestMenu() {
        ++menuRequests;
        menuRequestedAt = host::nowMs;
        if (remote_request::menuRequest(state) == remote_request::MenuRequest::Leave &&
            state != "menu.beltSlipped")
            state = "menu.idle";
    }
    void stop() {
        speedBLE = 0;
        homed = false;
        state = "menu.idle";
    }

    void controllerGone(motion_link::Gone how, uint16_t connection, int others) {
        struct Machine {
            Ossm &ossm;
            bool dropQueuedSpeeds() { return motion_link::dropWaitingSpeeds(ossm.queue); }
            void setSpeed(float value) { ossm.speedBLE = value; }
            std::optional<float> remoteSpeed() { return ossm.speedBLE; }
            float speed() { return ossm.speedBLE.value_or(0); }
            bool brakeDrawnPattern() {
                if (ossm.drawnMoves) ossm.speedBLE = 0;
                return ossm.drawnMoves;
            }
        };
        const auto next = motion_link::controllerGone(owner, ramp, connection, others,
                                                      host::nowMs, Machine{*this});
        motion_link::forgetSpeedRules(how, connection, limit, requestsWithoutKnob);
        if (next != motion_link::AfterLoss::MenuAfterBrake && requestsWithoutKnob.comesBack()) capped = true;
        if (next == motion_link::AfterLoss::Menu) requestMenu();
        menuAfterBrake = next == motion_link::AfterLoss::MenuAfterBrake;
    }

private:
    radble::Result command(JsonObjectConst request) {
        host::nowMs += commandMs;
        const uint16_t connection = server.currentRequestConnection();
        const std::string path = request["path"] | "";
        const auto speed = motion_link::dispatchLeasedSpeed(
            path.c_str(), request["args"]["value"], connection,
            [this](uint16_t from, float value, bool) {
                speedBLE = value;
                owner.onSpeed(from, value);
                ramp.cancel();
                return true;
            });
        if (speed == motion_link::SpeedWrite::Applied) return radble::Result::success();
        if (speed == motion_link::SpeedWrite::Invalid)
            return radble::Result::failure("invalid_value", "Speed must be a valid 0..100 percentage");
        if (path == "target.emergencyStop") stop();
        else if (path == "target.menu") requestMenu();
        else if (path == "target.home") state = "homing.forward";
        else if (path == "target.strokeEngine") {
            owner.onMotionCommand(connection);
            state = "strokeEngine.pattern";
        }
        return radble::Result::success();
    }

    NimBLEServer gatt;
    radble::Server server;
    NimBLECharacteristic *requests = nullptr;
    NimBLECharacteristic *states = nullptr;
    JsonDocument answer;
    uint32_t lastId = 0;
};

#define EXPECT_CODE(wanted, code) TEST_ASSERT_EQUAL_STRING(wanted, (code).c_str())

}  // namespace

void setUp() {}
void tearDown() {}

// A page freezes while its connection stands: nothing renews the lease.
void test_a_frozen_page_stops_the_ossm() {
    Ossm ossm;
    const std::string lease = ossm.acquire(PAGE, 5, true);
    ossm.drive(PAGE, lease);
    ossm.wait(4900);
    TEST_ASSERT_TRUE(ossm.strokes());
    ossm.wait(200);
    TEST_ASSERT_EQUAL_STRING("menu.idle", ossm.state.c_str());
    ossm.wait(3000);  // the remote speed eases out behind the stop
    TEST_ASSERT_TRUE(ossm.rests());
    TEST_ASSERT_EQUAL_UINT32(1, host::clients.size());
    TEST_ASSERT_TRUE(ossm.homed);  // it stops as for the menu, not as for an emergency
    // Once is enough: nothing asks for the menu again and again.
    ossm.wait(60000);
    TEST_ASSERT_EQUAL_INT(1, ossm.menuRequests);
}

// The page comes back: its old lease is gone, a new one drives again at once,
// also while the old speed would still have eased out.
void test_the_page_can_drive_again_after_it_wakes_up() {
    for (const uint32_t asleep : {5100, 6500, 60000}) {
        Ossm ossm;
        const std::string old = ossm.acquire(PAGE, 5, true);
        ossm.drive(PAGE, old);
        ossm.wait(asleep);
        EXPECT_CODE("lease_required", ossm.speed(PAGE, "40", old));
        EXPECT_CODE("lease_required", ossm.set(PAGE, "strokeEngine", old));
        TEST_ASSERT_EQUAL_STRING("menu.idle", ossm.state.c_str());
        const std::string lease = ossm.acquire(PAGE, 5, true);
        ossm.drive(PAGE, lease);
        ossm.wait(4000);
        TEST_ASSERT_TRUE(ossm.strokes());
        TEST_ASSERT_EQUAL_FLOAT(40, *ossm.speedBLE);
    }
}

void test_a_page_that_renews_goes_on() {
    Ossm ossm;
    const std::string lease = ossm.acquire(PAGE, 5, true);
    ossm.drive(PAGE, lease);
    for (int second = 0; second < 60; second += 2) {
        ossm.wait(2000);
        EXPECT_CODE("ok", ossm.renew(PAGE, lease));
        TEST_ASSERT_TRUE(ossm.strokes());
    }
    TEST_ASSERT_EQUAL_INT(0, ossm.menuRequests);
}

// The page goes quiet with slow commands still in the queue. The one that runs
// is finished; the others are refused and don't put off the stop.
void test_commands_left_in_the_queue_do_not_put_off_the_stop() {
    Ossm ossm;
    const std::string lease = ossm.acquire(PAGE, 5, true);
    const uint32_t end = host::nowMs + 5000;
    ossm.drive(PAGE, lease);
    ossm.wait(4000);
    ossm.commandMs = 1500;
    const std::string faster =
        R"("op":"setting.write","path":"motion.speed","args":{"value":60})" + lease;
    const uint32_t running = ossm.write(PAGE, faster);
    std::vector<uint32_t> waiting;
    for (int command = 0; command < 8; ++command) waiting.push_back(ossm.write(PAGE, faster));
    host::runServerTask();
    EXPECT_CODE("ok", ossm.codeOf(PAGE, running));
    for (const uint32_t id : waiting) EXPECT_CODE("lease_required", ossm.codeOf(PAGE, id));
    TEST_ASSERT_EQUAL_STRING("menu.idle", ossm.state.c_str());
    TEST_ASSERT_LESS_OR_EQUAL_UINT32(1000, ossm.menuRequestedAt - end);
    ossm.wait(3000);
    TEST_ASSERT_TRUE(ossm.rests());
}

// The page is there and renews in time: its slow commands before that don't
// cost it the lease, and all of them count.
void test_a_renewal_behind_slow_commands_keeps_the_ossm_going() {
    Ossm ossm;
    const std::string lease = ossm.acquire(PAGE, 5, true);
    ossm.drive(PAGE, lease);
    ossm.wait(4000);
    ossm.commandMs = 1500;
    std::vector<uint32_t> sent;
    for (const char *value : {"50", "60"})
        sent.push_back(ossm.write(
            PAGE, R"("op":"setting.write","path":"motion.speed","args":{"value":)" +
                      std::string(value) + "}" + lease));
    sent.push_back(ossm.write(PAGE, R"("op":"control.renew","args":{"ttl":5})" + lease));
    host::runServerTask();
    for (const uint32_t id : sent) EXPECT_CODE("ok", ossm.codeOf(PAGE, id));
    ossm.wait(4000);
    TEST_ASSERT_TRUE(ossm.strokes());
    TEST_ASSERT_EQUAL_FLOAT(60, *ossm.speedBLE);
    TEST_ASSERT_EQUAL_INT(0, ossm.menuRequests);
}

// Every app that is out there today: it doesn't ask for the stop.
void test_without_the_argument_the_ossm_goes_on_as_before() {
    Ossm ossm;
    ossm.drive(PAGE, ossm.acquire(PAGE, 5, false));
    ossm.wait(60000);
    TEST_ASSERT_TRUE(ossm.strokes());
    TEST_ASSERT_EQUAL_FLOAT(40, *ossm.speedBLE);
    TEST_ASSERT_EQUAL_INT(0, ossm.menuRequests);
}

void test_a_lease_that_its_page_gives_back_stops_nothing() {
    Ossm ossm;
    const std::string lease = ossm.acquire(PAGE, 5, true);
    ossm.drive(PAGE, lease);
    EXPECT_CODE("ok", ossm.send(PAGE, R"("op":"control.release")" + lease));
    ossm.wait(60000);
    TEST_ASSERT_TRUE(ossm.strokes());
}

// Homing is the OSSM's own calibration. It ends in the menu, at rest.
void test_homing_goes_on_when_the_page_freezes() {
    Ossm ossm;
    const std::string lease = ossm.acquire(PAGE, 5, true);
    EXPECT_CODE("ok", ossm.set(PAGE, "home", lease));
    ossm.wait(6000);
    TEST_ASSERT_EQUAL_STRING("homing.forward", ossm.state.c_str());
    TEST_ASSERT_EQUAL_INT(1, ossm.menuRequests);
}

// After a belt slip the rod moves only at the OSSM's own button.
void test_the_page_after_a_belt_slip_stays() {
    Ossm ossm;
    ossm.acquire(PAGE, 5, true);
    ossm.state = "menu.beltSlipped";
    ossm.wait(6000);
    TEST_ASSERT_EQUAL_STRING("menu.beltSlipped", ossm.state.c_str());
}

// A drawing brakes along its path before the menu.
void test_a_drawing_brakes_first() {
    Ossm ossm;
    const std::string lease = ossm.acquire(PAGE, 5, true);
    ossm.drive(PAGE, lease);
    ossm.state = "streaming.idle";
    ossm.drawnMoves = true;
    ossm.wait(5100);
    TEST_ASSERT_TRUE(ossm.menuAfterBrake);
    TEST_ASSERT_EQUAL_FLOAT(0, *ossm.speedBLE);
    TEST_ASSERT_EQUAL_STRING("streaming.idle", ossm.state.c_str());
}

// Another client is connected: the frozen page's motion stops all the same.
void test_a_frozen_page_stops_while_another_client_watches() {
    Ossm ossm;
    ossm.connect(REMOTE);
    ossm.drive(PAGE, ossm.acquire(PAGE, 5, true));
    ossm.wait(5100);
    TEST_ASSERT_EQUAL_STRING("menu.idle", ossm.state.c_str());
}

// Motion that another client has taken over since then isn't the frozen page's.
void test_motion_that_another_client_took_over_goes_on() {
    Ossm ossm;
    ossm.connect(REMOTE);
    ossm.drive(PAGE, ossm.acquire(PAGE, 5, true));
    ossm.text(REMOTE, "go:strokeEngine");
    ossm.text(REMOTE, "set:speed:30");
    ossm.wait(6000);
    TEST_ASSERT_TRUE(ossm.strokes());
    TEST_ASSERT_EQUAL_FLOAT(30, *ossm.speedBLE);
}

// A connection that drops takes the same way, once, and its lease can't stop
// the next client that gets the same connection number.
void test_a_dropped_connection_stops_once() {
    Ossm ossm;
    ossm.drive(PAGE, ossm.acquire(PAGE, 5, true));
    ossm.wait(1000);
    ossm.drop(PAGE);
    TEST_ASSERT_EQUAL_STRING("menu.idle", ossm.state.c_str());
    TEST_ASSERT_EQUAL_INT(1, ossm.menuRequests);
    ossm.connect(PAGE);
    ossm.drive(PAGE, ossm.acquire(PAGE, 30, false));
    ossm.wait(20000);
    TEST_ASSERT_TRUE(ossm.strokes());
    TEST_ASSERT_EQUAL_INT(1, ossm.menuRequests);
}

// The page holds the control. A stop from the remote counts, ends a stroke and
// a homing, and the page still has its lease afterwards.
void test_a_stop_counts_from_a_client_without_the_lease() {
    for (const bool homing : {false, true}) {
        for (const bool emergency : {true, false}) {
            if (homing && !emergency) continue;  // a speed doesn't end a homing
            Ossm ossm;
            ossm.connect(REMOTE);
            const std::string lease = ossm.acquire(PAGE, 30, true);
            if (homing) EXPECT_CODE("ok", ossm.set(PAGE, "home", lease));
            else ossm.drive(PAGE, lease);
            EXPECT_CODE("lease_conflict", ossm.send(REMOTE, R"("op":"control.acquire")"));

            EXPECT_CODE("ok", emergency ? ossm.set(REMOTE, "emergencyStop") : ossm.speed(REMOTE, "0"));
            TEST_ASSERT_FALSE(ossm.strokes());
            TEST_ASSERT_FALSE(remote_request::isHoming(ossm.state));
            TEST_ASSERT_EQUAL_FLOAT(0, ossm.speedBLE.value_or(0));

            EXPECT_CODE("ok", ossm.renew(PAGE, lease));
            EXPECT_CODE("lease_conflict", ossm.send(REMOTE, R"("op":"control.acquire")"));
            ossm.drive(PAGE, lease);
        }
    }
}

// The remote only stopped the motion. It doesn't drive now: when it leaves, the
// page's motion goes on, and when the page goes, the OSSM still stops.
void test_a_client_that_only_stops_does_not_take_the_motion() {
    for (const bool legacy : {false, true}) {
        Ossm ossm;
        ossm.connect(REMOTE);
        const std::string lease = ossm.acquire(PAGE, 5, true);
        ossm.drive(PAGE, lease);
        if (legacy) ossm.text(REMOTE, "set:speed:0");
        else EXPECT_CODE("ok", ossm.speed(REMOTE, "0"));
        TEST_ASSERT_EQUAL_FLOAT(0, *ossm.speedBLE);
        TEST_ASSERT_EQUAL_UINT16(PAGE, ossm.owner.owner());
        EXPECT_CODE("ok", ossm.speed(PAGE, "40", lease));
        ossm.drop(REMOTE);
        TEST_ASSERT_TRUE(ossm.strokes());
        TEST_ASSERT_EQUAL_INT(0, ossm.menuRequests);

        ossm.connect(REMOTE);
        if (legacy) ossm.text(REMOTE, "set:speed:0");
        else EXPECT_CODE("ok", ossm.speed(REMOTE, "0"));
        EXPECT_CODE("ok", ossm.speed(PAGE, "40", lease));
        ossm.wait(5100);
        TEST_ASSERT_EQUAL_STRING("menu.idle", ossm.state.c_str());
    }
}

// The remote stops the page's motion as text, with its next commands right
// behind. The stop counts, and the remote drives only from its mode on.
void test_a_text_stop_counts_with_commands_right_behind_it() {
    for (const bool takesOver : {false, true}) {
        Ossm ossm;
        ossm.connect(REMOTE);
        ossm.drive(PAGE, ossm.acquire(PAGE, 5, true));
        ossm.queueText(REMOTE, "set:speed:0");
        ossm.queueText(REMOTE, "set:depth:40");
        ossm.queueText(REMOTE, "set:stroke:30");
        if (takesOver) ossm.queueText(REMOTE, "go:strokeEngine");
        ossm.runText();
        TEST_ASSERT_EQUAL_FLOAT(0, *ossm.speedBLE);
        TEST_ASSERT_EQUAL_UINT16(takesOver ? REMOTE : PAGE, ossm.owner.owner());
    }
}

// The remote only changed the depth. The speed is still the frozen page's.
void test_a_frozen_page_stops_although_another_client_changed_the_depth() {
    Ossm ossm;
    ossm.connect(REMOTE);
    ossm.drive(PAGE, ossm.acquire(PAGE, 5, true));
    ossm.text(REMOTE, "set:depth:40");
    TEST_ASSERT_TRUE(ossm.strokes());
    ossm.wait(5100);
    TEST_ASSERT_EQUAL_STRING("menu.idle", ossm.state.c_str());
}

// Whatever isn't a stop still needs the lease, also when nobody holds it.
void test_everything_else_needs_the_lease() {
    for (const bool held : {true, false}) {
        Ossm ossm;
        ossm.connect(REMOTE);
        if (held) ossm.drive(PAGE, ossm.acquire(PAGE, 30, true));
        for (const char *value : {"1", "40", "100", "0.5", "-1", "null", "\"0\"", "false"})
            EXPECT_CODE("lease_required", ossm.speed(REMOTE, value));
        for (const char *path : {"menu", "home", "strokeEngine"})
            EXPECT_CODE("lease_required", ossm.set(REMOTE, path));
        EXPECT_CODE("lease_required",
                    ossm.send(REMOTE, R"("op":"setting.write","path":"motion.depth","args":{"value":0})"));
        TEST_ASSERT_EQUAL(held, ossm.strokes());
        for (const char *value : {"0", "0.0"}) EXPECT_CODE("ok", ossm.speed(REMOTE, value));
        TEST_ASSERT_FALSE(ossm.strokes());
    }
}

// With the lease a speed is still a whole percentage.
void test_the_holder_sets_whole_percentages() {
    Ossm ossm;
    const std::string lease = ossm.acquire(PAGE, 30, false);
    ossm.drive(PAGE, lease);
    for (const char *value : {"0.5", "32.5", "101", "-1", "\"0\"", "null"})
        EXPECT_CODE("invalid_value", ossm.speed(PAGE, value, lease));
    TEST_ASSERT_EQUAL_FLOAT(40, *ossm.speedBLE);
    EXPECT_CODE("ok", ossm.speed(PAGE, "0.0", lease));
    TEST_ASSERT_EQUAL_FLOAT(0, *ossm.speedBLE);
}

// A remote switches the knob's cap off once, when it connects. Its page freezes
// and wakes up on the same connection: it has the speed alone again, as before.
// When the connection goes, the cap is back.
void test_a_frozen_page_keeps_its_choice_about_the_knob() {
    Ossm ossm;
    ossm.requestsWithoutKnob.switchOff(PAGE);
    ossm.capped = false;
    ossm.drive(PAGE, ossm.acquire(PAGE, 5, true));
    ossm.wait(9000);
    TEST_ASSERT_TRUE(ossm.rests());
    TEST_ASSERT_FALSE(ossm.capped);
    ossm.drive(PAGE, ossm.acquire(PAGE, 5, true));
    ossm.drop(PAGE);
    ossm.wait(4000);
    TEST_ASSERT_TRUE(ossm.rests());
    TEST_ASSERT_TRUE(ossm.capped);
}

// An app has limited the knob to 40 % and freezes. The person may go on with
// the knob, and still gets no more than that: the app is connected.
void test_a_frozen_app_keeps_the_limit_it_set() {
    Ossm ossm;
    ossm.limit.set(PAGE, 40, ossm.capped);
    ossm.drive(PAGE, ossm.acquire(PAGE, 5, true));
    ossm.wait(9000);
    TEST_ASSERT_TRUE(ossm.rests());
    TEST_ASSERT_EQUAL_FLOAT(40, ossm.limit.atModeStart(ossm.capped).value_or(100));
    ossm.drop(PAGE);
    TEST_ASSERT_FALSE(ossm.limit.atModeStart(ossm.capped).has_value());
}

// The cap waits until the drawing of a lost controller has braked, so the
// drawing keeps the speed it brakes from.
void test_the_cap_waits_for_the_brake() {
    Ossm ossm;
    ossm.requestsWithoutKnob.switchOff(PAGE);
    ossm.capped = false;
    ossm.drive(PAGE, ossm.acquire(PAGE, 5, true));
    ossm.drawnMoves = true;
    ossm.drop(PAGE);
    TEST_ASSERT_TRUE(ossm.menuAfterBrake);
    TEST_ASSERT_FALSE(ossm.capped);
    TEST_ASSERT_TRUE(ossm.requestsWithoutKnob.comingBack());
}

// Every key at its longest: a paired OSSM on a weak supply whose update failed
// while it showed a pairing code, and a lease that has just begun.
void test_the_longest_state_reaches_a_client_whole() {
    const uint32_t before = host::nowMs;
    host::nowMs = 4000000000UL;
    {
        Ossm ossm;
        ossm.acquire(PAGE, 30, false);
        StateJsonInput in;
        in.timestamp = 4294967295UL;
        in.state = "simplePenetration.preflight";
        in.speed = in.stroke = in.sensation = in.depth = in.buffer = 100;
        in.pattern = 10;
        in.position = -1234.56f;
        in.sessionId = "01234567-89ab-cdef-0123-456789abcdef";
        in.firmwareProvenanceId = "0123456789012345678901234567890123456789012";
        in.error = "update_failed";
        in.pairingCode = "ABC123";
        in.isPaired = true;
        in.targetVersion = "10.20.300";
        in.hat = true;
        in.stiffness = in.tempC = 100;
        in.guard = "lowSupply";
        in.alarm = 0x15;
        ossm.stateText = buildStateJson(in).c_str();
        host::log.clear();
        host::notifications.clear();
        ossm.wait(3000);

        const std::string read = ossm.readState();
        TEST_ASSERT_LESS_OR_EQUAL(kStateMessageBytes, read.size());
        // Long enough to say something: no key gave way without need.
        TEST_ASSERT_GREATER_THAN(kStateMessageBytes - 40, read.size());
        JsonDocument json;
        TEST_ASSERT_FALSE(deserializeJson(json, read));
        TEST_ASSERT_EQUAL_STRING("simplePenetration.preflight", json["state"]);
        TEST_ASSERT_EQUAL_STRING("update_failed", json["error"]);
        TEST_ASSERT_EQUAL_STRING("ABC123", json["pairingCode"]);
        TEST_ASSERT_TRUE(json["lease"]["active"].as<bool>());
        TEST_ASSERT_GREATER_THAN(0, std::count(host::notifications.begin(), host::notifications.end(), read));
        TEST_ASSERT_TRUE_MESSAGE(host::log.find("not sent") == std::string::npos, host::log.c_str());
    }
    host::nowMs = before;
}

// The builder doesn't write such a text. If a change makes one, the client
// keeps the whole state before it, and the log says so once.
void test_a_state_that_is_too_long_is_told_in_the_log() {
    Ossm ossm;
    ossm.stateText = R"({"state":"menu.idle"})";
    ossm.wait(3000);
    const auto stateRead = [&] {
        JsonDocument json;
        TEST_ASSERT_FALSE(deserializeJson(json, ossm.readState()));
        return std::string(json["state"] | "");
    };
    TEST_ASSERT_EQUAL_STRING("menu.idle", stateRead().c_str());

    host::log.clear();
    host::notifications.clear();
    ossm.stateText = R"({"state":")" + std::string(kStateMessageBytes, 'x') + "\"}";
    ossm.wait(30000);
    TEST_ASSERT_EQUAL_STRING("menu.idle", stateRead().c_str());
    TEST_ASSERT_EQUAL_UINT(0, host::notifications.size());
    const std::string warning = "[RAD BLE] warning: state not sent";
    const size_t first = host::log.find(warning);
    TEST_ASSERT_TRUE_MESSAGE(first != std::string::npos, host::log.c_str());
    TEST_ASSERT_TRUE_MESSAGE(host::log.find(warning, first + 1) == std::string::npos, host::log.c_str());

    // A text that fits is sent again.
    ossm.stateText = R"({"state":"strokeEngine.pattern"})";
    ossm.wait(3000);
    TEST_ASSERT_EQUAL_STRING("strokeEngine.pattern", stateRead().c_str());
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_a_frozen_page_stops_the_ossm);
    RUN_TEST(test_the_page_can_drive_again_after_it_wakes_up);
    RUN_TEST(test_a_page_that_renews_goes_on);
    RUN_TEST(test_commands_left_in_the_queue_do_not_put_off_the_stop);
    RUN_TEST(test_a_renewal_behind_slow_commands_keeps_the_ossm_going);
    RUN_TEST(test_without_the_argument_the_ossm_goes_on_as_before);
    RUN_TEST(test_a_lease_that_its_page_gives_back_stops_nothing);
    RUN_TEST(test_homing_goes_on_when_the_page_freezes);
    RUN_TEST(test_the_page_after_a_belt_slip_stays);
    RUN_TEST(test_a_drawing_brakes_first);
    RUN_TEST(test_a_frozen_page_stops_while_another_client_watches);
    RUN_TEST(test_motion_that_another_client_took_over_goes_on);
    RUN_TEST(test_a_dropped_connection_stops_once);
    RUN_TEST(test_a_stop_counts_from_a_client_without_the_lease);
    RUN_TEST(test_a_client_that_only_stops_does_not_take_the_motion);
    RUN_TEST(test_a_text_stop_counts_with_commands_right_behind_it);
    RUN_TEST(test_a_frozen_page_stops_although_another_client_changed_the_depth);
    RUN_TEST(test_everything_else_needs_the_lease);
    RUN_TEST(test_the_holder_sets_whole_percentages);
    RUN_TEST(test_a_frozen_page_keeps_its_choice_about_the_knob);
    RUN_TEST(test_a_frozen_app_keeps_the_limit_it_set);
    RUN_TEST(test_the_cap_waits_for_the_brake);
    RUN_TEST(test_the_longest_state_reaches_a_client_whole);
    RUN_TEST(test_a_state_that_is_too_long_is_told_in_the_log);
    return UNITY_END();
}
