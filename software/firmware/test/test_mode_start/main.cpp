// A mode that opens while internal RAM is short (rad-app#2972).
//
// The stroke engine runs here as it is in the firmware, on a FreeRTOS that
// only notes what was asked of it and has no memory when the test says so.

#include "stroke_points_logic.h"  // before Arduino's abs()

#include <ArduinoFake.h>
#include <unity.h>

#include <vector>

#include "Strings.h"
#include "mode_start.h"
#include "ui.h"

using mode_start::State;

// ---------------------------------------------------------------------------
// FreeRTOS and the log, as far as StrokeEngine.cpp needs them
// ---------------------------------------------------------------------------
#define ESP_LOGE(tag, format, ...) ++errorsLogged
#define portENTER_CRITICAL(mux) (void)(mux)
#define portEXIT_CRITICAL(mux) (void)(mux)
#define portMUX_INITIALIZER_UNLOCKED 0
#define pdMS_TO_TICKS(ms) (ms)
#define portTICK_PERIOD_MS 1
#define portMAX_DELAY 0xffffffffu
#define pdTRUE 1
#define pdFALSE 0
#define pdPASS 1

using portMUX_TYPE = int;
using TickType_t = uint32_t;
using BaseType_t = int;
using UBaseType_t = unsigned;
using TaskFunction_t = void (*)(void *);
using TaskHandle_t = void *;
using SemaphoreHandle_t = void *;

namespace {
int errorsLogged = 0;
bool memoryFree = true;
struct Created {
    TaskFunction_t run;
    void *context;
    uint32_t stack;
};
std::vector<Created> tasks;
int refused = 0;
int notified = 0;

// The task went to sleep.
struct Asleep {};
}  // namespace

inline SemaphoreHandle_t xSemaphoreCreateMutex() { return reinterpret_cast<void *>(1); }
inline BaseType_t xSemaphoreTake(SemaphoreHandle_t, TickType_t) { return pdTRUE; }
inline BaseType_t xSemaphoreGive(SemaphoreHandle_t) { return pdTRUE; }
inline void vTaskDelay(TickType_t) {}
inline void vTaskSuspend(TaskHandle_t) { throw Asleep{}; }
inline TickType_t xTaskGetTickCount() { return 0; }
inline uint32_t ulTaskNotifyTake(BaseType_t, TickType_t) { throw Asleep{}; }
inline void xTaskNotifyGive(TaskHandle_t task) {
    TEST_ASSERT_NOT_NULL(task);
    ++notified;
}
inline BaseType_t xTaskCreatePinnedToCore(TaskFunction_t run, const char *, uint32_t stack,
                                          void *context, UBaseType_t, TaskHandle_t *handle,
                                          BaseType_t) {
    if (!memoryFree) {
        ++refused;
        return pdFALSE;
    }
    tasks.push_back({run, context, stack});
    *handle = reinterpret_cast<void *>(tasks.size());
    return pdPASS;
}

#include "../../lib/StrokeEngine/src/StrokeEngine.cpp"

namespace {

struct Servo : MotionAxis {
    void setDirectionPin(uint8_t, bool) override {}
    bool directionPinHighCountsUp() override { return true; }
    void setEnablePin(uint8_t, bool) override {}
    void setAutoEnable(bool) override {}
    bool enableOutputs() override { return true; }
    bool disableOutputs() override { return true; }
    int8_t setSpeedInHz(uint32_t) override { return 0; }
    int8_t setAcceleration(int32_t) override { return 0; }
    uint32_t getAcceleration() override { return 0; }
    uint32_t getSpeedInMilliHz() override { return 0; }
    void applySpeedAcceleration() override {}
    int8_t moveTo(int32_t, bool) override { return 0; }
    int8_t move(int32_t, bool) override { return 0; }
    bool isRunning() override { return false; }
    int32_t getCurrentPosition() override { return 0; }
    void setCurrentPosition(int32_t) override {}
    void stopMove() override {}
    void forceStop() override {}
    void forceStopAndNewPosition(int32_t) override {}
};

Servo servo;
machineGeometry machine{.physicalTravel = 180, .keepoutBoundary = 6};
motorProperties motorLimits{.maxSpeed = 900, .maxAcceleration = 10000, .stepsPerMillimeter = 20};
constexpr uint64_t session = 7;
bool allowed(uint64_t revision) { return revision == session; }
bool outputsOn = true;

// What stroke_engine.cpp does when the mode opens.
void open(StrokeEngine &engine) {
    outputsOn = true;
    TEST_ASSERT_TRUE(engine.bindMotionOwner(session, allowed));
    engine.begin(&machine, &motorLimits, &servo);
    engine.thisIsHome(5, true);
    TEST_ASSERT_EQUAL(READY, engine.getState());
}
void outputGuard(StrokeEngine &engine) {
    engine.setOutputGuard([] { return outputsOn; }, [] { return true; });
}
}  // namespace

void setUp() {
    errorsLogged = refused = notified = 0;
    memoryFree = true;
    tasks.clear();
    ArduinoFakeReset();
    fakeit::When(Method(ArduinoFake(), millis)).AlwaysReturn(0);
    fakeit::When(Method(ArduinoFake(), map)).AlwaysReturn(0);
    // Patterns print their settings (DEBUG_PATTERN).
    fakeit::When(OverloadedMethod(ArduinoFake(Serial), println, size_t(const String &))).AlwaysReturn(0);
    fakeit::When(OverloadedMethod(ArduinoFake(Serial), println, size_t(const char[]))).AlwaysReturn(0);
}
void tearDown() {}

// ---------------------------------------------------------------------------
// Stroke Engine
// ---------------------------------------------------------------------------

void test_a_pattern_starts_at_once_without_any_memory_left() {
    StrokeEngine engine;
    outputGuard(engine);
    TEST_ASSERT_TRUE(engine.prepare());  // at boot
    TEST_ASSERT_EQUAL(1, tasks.size());
    memoryFree = false;
    open(engine);
    TEST_ASSERT_TRUE(engine.startPatternForOwner(session));
    TEST_ASSERT_EQUAL(PATTERN, engine.getState());
    TEST_ASSERT_EQUAL(1, notified);
    TEST_ASSERT_EQUAL(0, refused);
    TEST_ASSERT_EQUAL(1, tasks.size());
}

// At boot there is no servo and the motor's outputs are off: the task that
// waits for the first pattern must not reach for either.
void test_the_task_sleeps_until_the_first_pattern() {
    StrokeEngine engine;
    outputGuard(engine);
    outputsOn = false;
    engine.prepare();
    bool asleep = false;
    try {
        tasks[0].run(tasks[0].context);
    } catch (const Asleep &) {
        asleep = true;
    }
    TEST_ASSERT_TRUE(asleep);
    TEST_ASSERT_EQUAL(0, notified);
}

void test_preparing_twice_makes_one_task() {
    StrokeEngine engine;
    TEST_ASSERT_TRUE(engine.prepare());
    TEST_ASSERT_TRUE(engine.prepare());
    TEST_ASSERT_EQUAL(1, tasks.size());
    TEST_ASSERT_EQUAL(2304, tasks[0].stack);  // radPerfTasks.h lists it
}

// Should there be no room at boot, a start still makes the task itself.
void test_a_start_that_finds_no_memory_can_be_tried_again() {
    StrokeEngine engine;
    outputGuard(engine);
    memoryFree = false;
    TEST_ASSERT_FALSE(engine.prepare());
    open(engine);
    TEST_ASSERT_FALSE(engine.startPatternForOwner(session));
    TEST_ASSERT_EQUAL(READY, engine.getState());
    TEST_ASSERT_EQUAL(0, notified);
    memoryFree = true;
    TEST_ASSERT_TRUE(engine.startPatternForOwner(session));
    TEST_ASSERT_EQUAL(PATTERN, engine.getState());
    TEST_ASSERT_EQUAL(1, notified);
}

// ---------------------------------------------------------------------------
// The control task asks again
// ---------------------------------------------------------------------------

// The knob may be up before the task looks for the first time: it then sees no
// change, and the pattern would wait for the next one.
void test_the_first_look_counts_as_a_change() {
    mode_start::PatternStart start;
    TEST_ASSERT_TRUE(start.due(false));
    TEST_ASSERT_TRUE(start.tried(true) == State::Ready);
    TEST_ASSERT_FALSE(start.due(false));
}

void test_a_failed_start_is_asked_for_again_with_the_knob_left_alone() {
    mode_start::PatternStart start;
    start.tried(true);  // the mode opened with the knob down
    TEST_ASSERT_FALSE(start.due(false));
    TEST_ASSERT_TRUE(start.due(true));  // the knob is turned up
    TEST_ASSERT_TRUE(start.tried(false) == State::Waiting);
    TEST_ASSERT_TRUE(start.due(false));  // and stays there
    TEST_ASSERT_TRUE(start.tried(true) == State::Ready);
    TEST_ASSERT_FALSE(start.due(false));
}

// ---------------------------------------------------------------------------
// A mode's own task
// ---------------------------------------------------------------------------

struct Shown {
    std::vector<State> states;
    int pauses = 0;
    int tries = 0;
    bool start(int attempts, int freeAtTry) {
        return mode_start::start(
            attempts, [&] { return ++tries >= freeAtTry; }, [&] { ++pauses; },
            [&](State state) { states.push_back(state); });
    }
};

void test_a_mode_with_memory_says_nothing() {
    Shown shown;
    TEST_ASSERT_TRUE(shown.start(20, 1));
    TEST_ASSERT_EQUAL(0, shown.pauses);
    for (const State state : shown.states) TEST_ASSERT_TRUE(state == State::Ready);
}

void test_a_mode_without_memory_says_so_until_it_starts() {
    Shown shown;
    TEST_ASSERT_TRUE(shown.start(20, 4));
    TEST_ASSERT_EQUAL(3, shown.pauses);
    // The first Ready takes away what the last mode left there.
    TEST_ASSERT_TRUE((shown.states == std::vector<State>{State::Ready, State::Waiting, State::Ready}));
}

void test_a_mode_that_never_gets_memory_says_what_to_do() {
    Shown shown;
    TEST_ASSERT_FALSE(shown.start(20, 1000));
    TEST_ASSERT_EQUAL(20, shown.tries);
    TEST_ASSERT_EQUAL(19, shown.pauses);
    TEST_ASSERT_TRUE((shown.states == std::vector<State>{State::Ready, State::Waiting, State::GaveUp}));
}

// ---------------------------------------------------------------------------
// The words on the screen
// ---------------------------------------------------------------------------

static uint8_t noBus(u8x8_t *, uint8_t, uint8_t, void *) { return 1; }

void test_the_messages_fit_beside_the_header_icons() {
    u8g2_t display;
    u8g2_Setup_ssd1306_128x64_noname_f(&display, U8G2_R0, noBus, noBus);
    u8g2_InitDisplay(&display);
    for (const char *text : {ui::strings::modeWaiting, ui::strings::modeGaveUp,
                             ui::strings::speedKnobToZero, ui::strings::speedChange}) {
        ui::PlayControlsData data{};
        data.isStrokeEngine = true;
        data.activeControl = ui::PlayControl::DEPTH;
        data.headerText = text;
        ui::drawPlayControls(&display, data);
        TEST_ASSERT_LESS_OR_EQUAL_MESSAGE(ui::ICON_AREA_X, 5 * strlen(text), text);
        int last = 0;
        for (int x = 0; x < 128; ++x)
            for (int y = 0; y < 8; ++y)
                if (u8g2_GetBufferPtr(&display)[x] >> y & 1) last = x;
        // Every letter is there, and none under the icons.
        TEST_ASSERT_GREATER_THAN_MESSAGE(5 * static_cast<int>(strlen(text)) - 5, last, text);
        TEST_ASSERT_LESS_THAN_MESSAGE(ui::ICON_AREA_X, last, text);
    }
}

// The pages that stand there while there is no memory for the page itself.
void test_the_pages_without_a_play_page_fit() {
    u8g2_t display;
    u8g2_Setup_ssd1306_128x64_noname_f(&display, U8G2_R0, noBus, noBus);
    u8g2_InitDisplay(&display);
    for (const ui::TextPage &page : {ui::pages::pageWaitingPage, ui::pages::modeGaveUpPage}) {
        TEST_ASSERT_NOT_NULL(page.title);
        TEST_ASSERT_NOT_NULL(page.body);
        u8g2_SetFont(&display, ui::Font::bold);
        TEST_ASSERT_LESS_OR_EQUAL_MESSAGE(128, u8g2_GetUTF8Width(&display, page.title), page.title);
        ui::drawTextPage(&display, page);
        int lit = 0, bottom = 0;
        for (int i = 0; i < 1024; ++i) {
            const uint8_t column = u8g2_GetBufferPtr(&display)[i];
            lit += column != 0;
            if (column != 0) bottom = i / 128;
        }
        TEST_ASSERT_GREATER_THAN(40, lit);
        // The last line ends above the lowest 8 pixels, so nothing is cut off.
        TEST_ASSERT_LESS_THAN_MESSAGE(7, bottom, page.body);
    }
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_a_pattern_starts_at_once_without_any_memory_left);
    RUN_TEST(test_the_task_sleeps_until_the_first_pattern);
    RUN_TEST(test_preparing_twice_makes_one_task);
    RUN_TEST(test_a_start_that_finds_no_memory_can_be_tried_again);
    RUN_TEST(test_the_first_look_counts_as_a_change);
    RUN_TEST(test_a_failed_start_is_asked_for_again_with_the_knob_left_alone);
    RUN_TEST(test_a_mode_with_memory_says_nothing);
    RUN_TEST(test_a_mode_without_memory_says_so_until_it_starts);
    RUN_TEST(test_a_mode_that_never_gets_memory_says_what_to_do);
    RUN_TEST(test_the_messages_fit_beside_the_header_icons);
    RUN_TEST(test_the_pages_without_a_play_page_fit);
    return UNITY_END();
}
