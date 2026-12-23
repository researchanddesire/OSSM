// BENCH ONLY, never part of a release or a pull request.
#include "pretendedWall.h"

#include <Arduino.h>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "bench_fence_logic.h"
#include "constants/Pins.h"
#include "ossm/Events.h"
#include "ossm/play_controls/play_controls.h"
#include "ossm/state/ble.h"
#include "ossm/state/calibration.h"
#include "ossm/state/menu.h"
#include "ossm/state/session.h"
#include "ossm/state/settings.h"
#include "ossm/state/state.h"
#include "ossm/streaming/drawn_pattern.h"
#include "pretended_wall_logic.h"
#include "services/board.h"
#include "services/forceLimit.h"
#include "services/motorSafety.h"

namespace sml = boost::sml;
using namespace sml;

namespace pretended_wall {
namespace {

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
Wall wanted;            // under mux
Pretender pretender;    // esp_timer task only
std::atomic<bool> touchingNow{false}, overNow{false};
std::atomic<uint32_t> touchCount{0};
std::atomic<float> realNow{NAN}, saidNow{NAN};

// The fence and the steps: the timer looks, a task of its own acts, the console
// tells.
bench_fence::Fence fence;     // esp_timer task only
bench_fence::Range range;     // under mux
bench_fence::Trip tripped;    // under mux
enum class Tripped : uint8_t { No, Stopping, Stopped };
std::atomic<Tripped> tripState{Tripped::No};
std::atomic<uint32_t> tripUs{0}, stopTookUs{0}, longestGapMs{0};
std::atomic<float> mostOut{0}, mostBack{0};  // the command's top speeds since they were last asked for
TaskHandle_t fenceTask = nullptr;
Steps steps;                  // under mux
Sequence sequence;            // esp_timer task only
std::atomic<Act> due{Act::None};
struct Done { Act act; uint32_t atMs; float realMm, commandMm; };
Done done[2];                 // under mux, with the number of them
unsigned doneCount = 0;

void setSteps(uint32_t offMs, Act then, uint32_t thenMs) {
    portENTER_CRITICAL(&mux);
    steps = {offMs, then, thenMs, steps.number + 1};
    doneCount = 0;
    portEXIT_CRITICAL(&mux);
}

// Console task only.
uint32_t streamIntervalMs = 0, streamedAtMs = 0, lastWordMs = 0;
bool playing = false, announced = false;
// The one who plays has to keep talking: a play ends this long after the last
// word over USB.
constexpr uint32_t nobodyThereMs = 2000;

void set(Kind kind, float fromMm, uint32_t holdMs, float creepMmS) {
    portENTER_CRITICAL(&mux);
    wanted = {kind, fromMm, holdMs, creepMmS, wanted.number + 1};
    portEXIT_CRITICAL(&mux);
}

// The fence: as a second press of Stop. The pulses already sent out run dry (at
// most 25 ms) and the carriage holds there. The count stays exact, so the home
// does. The steps: what the remote or the app would do.
void actNow(void *) {
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (tripState.load() == Tripped::Stopping) {
            streaming::requestDrawnPatternStop();
            streaming::requestDrawnPatternStop();
            stopTookUs = micros() - tripUs.load();
            tripState = Tripped::Stopped;
        }
        const Act act = due.exchange(Act::None);
        if (act == Act::LimitOff) play_controls::setRemoteForce(100);
        else if (act == Act::Stop) streaming::requestDrawnPatternStop();
        else if (act == Act::Zero) writeBleSpeed(0, true);
    }
}

bool setFence(const bench_fence::Range &wantedRange) {
    if (fenceTask == nullptr &&
        xTaskCreatePinnedToCore(actNow, "bench-fence", 4096, nullptr, 20, &fenceTask, 0) != pdPASS)
        return false;
    portENTER_CRITICAL(&mux);
    const uint32_t number = range.number + 1;
    range = wantedRange;
    range.number = number;
    portEXIT_CRITICAL(&mux);
    return true;
}

void lookAtTheSteps(uint32_t nowMs, bool touching, float commandMm, float mm) {
    Steps now;
    portENTER_CRITICAL(&mux);
    now = steps;
    portEXIT_CRITICAL(&mux);
    const Act act = sequence.look(now, nowMs, touching);
    if (act == Act::None || fenceTask == nullptr) return;
    portENTER_CRITICAL(&mux);
    if (doneCount < 2) done[doneCount++] = {act, nowMs, mm, commandMm};
    portEXIT_CRITICAL(&mux);
    due = act;
    xTaskNotifyGive(fenceTask);
}

void lookAtTheFence(uint32_t nowMs, bool seen, uint32_t sequence, bool playing, float commandMm, float mm) {
    if (!playing) return fence.rest();
    bench_fence::Range now;
    portENTER_CRITICAL(&mux);
    now = range;
    portEXIT_CRITICAL(&mux);
    const bool trip = fence.look(now, nowMs, micros(), seen, sequence, mm, commandMm);
    longestGapMs = fence.longestGapMs();
    if (fence.commandOut() > mostOut.load()) mostOut = fence.commandOut();
    if (fence.commandBack() > mostBack.load()) mostBack = fence.commandBack();
    if (!trip) return;
    portENTER_CRITICAL(&mux);
    tripped = fence.trip();
    portEXIT_CRITICAL(&mux);
    tripUs = micros();
    tripState = Tripped::Stopping;
    xTaskNotifyGive(fenceTask);
}

int hundredths(float mm) { return std::isfinite(mm) ? static_cast<int>(std::lround(mm * 100)) : -99999; }

[[gnu::noinline]] void announce() {
    Wall wall;
    bench_fence::Range fenced;
    portENTER_CRITICAL(&mux);
    wall = wanted;
    fenced = range;
    portEXIT_CRITICAL(&mux);
    const char *state = "";
    if (stateMachine != nullptr) stateMachine->visit_current_states([&state](auto now) { state = now.c_str(); });
    const auto play = streaming::drawnPatternStatus();
    const auto force = forceLimit::status();
    // One write for the whole line, so no other task's line lands inside it.
    static char line[720];
    size_t used = 0;
    const auto add = [&used](const char *format, auto... values) {
        const int n = snprintf(line + used, sizeof(line) - used, format, values...);
        if (n > 0) used = std::min(sizeof(line) - 1, used + static_cast<size_t>(n));
    };
    add("RAD_WALL {\"bench\":\"pretended wall\",\"state\":\"%s\",\"kind\":%d,\"from\":%d,\"hold\":%u,\"creep\":%d,\"touches\":%u,",
        state, static_cast<int>(wall.kind), hundredths(wall.fromMm), unsigned(wall.holdMs),
        static_cast<int>(wall.creepMmS), unsigned(touchCount.load()));
    add("\"speed\":%d,\"depth\":%d,\"stroke\":%d,\"sensation\":%d,\"force\":%d,\"limited\":%s,\"inMotor\":%s,",
        static_cast<int>(settings.speed), static_cast<int>(settings.depth), static_cast<int>(settings.stroke),
        static_cast<int>(settings.sensation), static_cast<int>(settings.force), forceLimit::active() ? "true" : "false",
        force.inMotor ? "true" : "false");
    add("\"holds\":%u,\"yields\":%u,\"writes\":%u,\"fence\":%d,\"gap\":%u,", unsigned(force.holds), unsigned(force.yields),
        unsigned(force.capWrites), !fenced.on ? 0 : fenced.carriageOnly ? 2 : 1, unsigned(longestGapMs.load()));
    add("\"active\":%s,\"stage\":\"%s\",\"run\":\"%s\",\"period\":%u,\"peak\":%d,\"stopped\":\"%s\",\"real\":%d}",
        play.active ? "true" : "false", play.stage ? play.stage : "", play.speed.state ? play.speed.state : "",
        unsigned(play.speed.periodMs), static_cast<int>(std::lround(play.speed.plannedPeakMmS)),
        play.lastStop.reason ? play.lastStop.reason : "", hundredths(realNow.load()));
    Serial.println(line);
}

// 64 heights of one cycle, from the retracted end (0000) to full Depth (ffff).
double height(bool twoTops, int i) {
    const double at = i / 64.0;
    if (!twoTops) return 0.5 * (1 - std::cos(2 * PI * at));
    const auto ease = [](double a, double b, double part) { return a + (b - a) * 0.5 * (1 - std::cos(PI * part)); };
    if (at < 0.3) return ease(0, 1, at / 0.3);
    if (at < 0.45) return ease(1, 0.6, (at - 0.3) / 0.15);
    if (at < 0.6) return ease(0.6, 1, (at - 0.45) / 0.15);
    if (at < 0.9) return ease(1, 0, (at - 0.6) / 0.3);
    return 0;
}

// As the wired remote's double press plays a saved pattern: without a lease.
[[gnu::noinline]] int play(bool twoTops, uint32_t periodMs) {
    static char samples[64 * 4 + 1];
    if (stateMachine == nullptr || !stateMachine->is("streaming.idle"_s) || !forceLimit::active()) return -1;
    portENTER_CRITICAL(&mux);
    const bool fenced = range.on;
    portEXIT_CRITICAL(&mux);
    if (!fenced || tripState.load() != Tripped::No) return -2;
    for (int i = 0; i < 64; ++i)
        snprintf(samples + 4 * i, 5, "%04x", static_cast<unsigned>(std::lround(65535 * height(twoTops, i))));
    return static_cast<int>(streaming::startDrawnPattern(samples, 256, periodMs, getMotorSafetyStatus().controlRevision,
                                                         true, drawn_pattern::SampleFormat::Q16));
}

[[gnu::noinline]] bool openMode() {
    if (stateMachine == nullptr || !stateMachine->is("menu.idle"_s) || !calibration.isHomed) return false;
    USE_SPEED_KNOB_AS_LIMIT = false;
    writeBleSpeed(0, true);
    bleState.startingUnderBluetoothSpeed = true;
    const bool opened = pressMenuEntryForRemote(Menu::Streaming);
    bleState.startingUnderBluetoothSpeed = false;
    if (!opened) USE_SPEED_KNOB_AS_LIMIT = Pins::Remote::hasSpeedKnob;
    return opened;
}

}  // namespace

bool reading(uint32_t nowMs, bool valid, uint32_t sequence, bool drawingFrame, float commandMm, float &mm) {
    const bool drawing = drawingFrame && streaming::drawnPatternBusy();
    lookAtTheFence(nowMs, valid, sequence, drawing, commandMm, mm);
    Wall wall;
    portENTER_CRITICAL(&mux);
    wall = wanted;
    portEXIT_CRITICAL(&mux);
    if (!valid) return false;
    if (!drawing) {
        pretender.rest();
        pretended_wall::sequence.rest();
        touchingNow = overNow = false;
        realNow = saidNow = mm;
        return false;
    }
    mm = pretender.sample(wall, nowMs, sequence, mm);
    realNow = pretender.realMm();
    saidNow = mm;
    touchCount = pretender.touches();
    touchingNow = pretender.touching();
    overNow = wall.kind == Kind::Current && pretender.touching();
    lookAtTheSteps(nowMs, pretender.touching(), commandMm, pretender.realMm());
    return wall.kind == Kind::Motor;
}

bool overCeiling() { return overNow.load(); }

bool consoleCommand(const char *command) {
    if (strncmp(command, "wall", 4) != 0 || (command[4] != '\0' && command[4] != ' ')) return false;
    lastWordMs = millis();
    const char *rest = command + 4;
    while (*rest == ' ') ++rest;
    if (strcmp(rest, "alive") == 0) return true;
    if (*rest == '\0') {
        announce();
        return true;
    }
    unsigned number = 0, holdMs = 0;
    float a = 0, b = 0, c = 0, d = 0, e = 0;
    int fields = 0;
    char name[8] = {};
    if (strcmp(rest, "open") == 0) {
        Serial.printf("RAD_WALL_OPEN %s\n", openMode() ? "ok" : "refused");
    } else if (sscanf(rest, "set %f %f %f %f", &a, &b, &c, &d) == 4 && a >= 0 && a <= 100 && b >= 0 && b <= 100 &&
               c >= 0 && c <= 100 && d >= 0 && d <= 100) {
        play_controls::setRemoteControl(PlayControls::DEPTH, a);
        play_controls::setRemoteControl(PlayControls::STROKE, b);
        play_controls::setRemoteControl(PlayControls::SENSATION, c);
        play_controls::setRemoteForce(d);
        Serial.printf("RAD_WALL_SET %d %d %d %d\n", static_cast<int>(a), static_cast<int>(b), static_cast<int>(c),
                      static_cast<int>(d));
    } else if (sscanf(rest, "force %f", &a) == 1 && a >= 0 && a <= 100) {
        play_controls::setRemoteForce(a);
        Serial.printf("RAD_WALL_FORCE %d\n", static_cast<int>(a));
    } else if (sscanf(rest, "speed %f", &a) == 1 && a >= 0 && a <= 100) {
        writeBleSpeed(a, true);
        Serial.printf("RAD_WALL_SPEED %d\n", static_cast<int>(a));
    } else if (sscanf(rest, "play %7s %u", name, &number) == 2 &&
               (strcmp(name, "smooth") == 0 || strcmp(name, "twice") == 0)) {
        const int started = play(name[0] == 't', number);
        playing = started == 0;
        Serial.printf("RAD_WALL_PLAY %d\n", started);
    } else if ((sscanf(rest, "fence %f %f %f %f %f", &a, &b, &c, &d, &e) == 5 ||
                sscanf(rest, "proof %f %f %f %f %f", &a, &b, &c, &d, &e) == 5) &&
               b - a > 10 && c > 0 && c <= 600 && d > 0 && d <= 600 && e > 0 && e <= 600) {
        const bool proof = rest[0] == 'p';
        if (setFence({true, proof, a, b, c, d, e, 0}))
            Serial.printf("RAD_WALL_FENCED %d %d %d %d %d %d\n", hundredths(a), hundredths(b), static_cast<int>(c),
                          static_cast<int>(d), static_cast<int>(e), proof ? 1 : 0);
        else Serial.println("RAD_WALL_ERROR fence");
    } else if ((fields = sscanf(rest, "steps %u %7s %u", &holdMs, name, &number)) >= 1 && holdMs <= 5000 &&
               (fields == 1 || (fields == 3 && number <= 5000 && (strcmp(name, "stop") == 0 || strcmp(name, "zero") == 0)))) {
        const Act then = fields == 1 ? Act::None : name[0] == 's' ? Act::Stop : Act::Zero;
        setSteps(holdMs, then, number);
        Serial.printf("RAD_WALL_STEPS %u %s %u\n", holdMs, pretended_wall::name(then), number);
    } else if (strcmp(rest, "peaks") == 0) {
        const float out = mostOut.exchange(0), back = mostBack.exchange(0);
        Serial.printf("RAD_WALL_PEAKS %d %d\n", static_cast<int>(std::lround(out * 10)), static_cast<int>(std::lround(back * 10)));
    } else if (strcmp(rest, "halt") == 0) {
        streaming::requestDrawnPatternStop();
        playing = false;
        Serial.println("RAD_WALL_HALT");
    } else if (strcmp(rest, "leave") == 0) {
        playing = false;
        set(Kind::None, 0, 0, 0);
        setSteps(0, Act::None, 0);
        writeBleSpeed(0, true);
        if (stateMachine != nullptr) stateMachine->process_event(ReturnToMenu{});
        USE_SPEED_KNOB_AS_LIMIT = Pins::Remote::hasSpeedKnob;
        Serial.println("RAD_WALL_LEAVE");
    } else if (strcmp(rest, "off") == 0) {
        set(Kind::None, 0, 0, 0);
        Serial.println("RAD_WALL_IS 0");
    } else if (sscanf(rest, "motor %f %u %f", &a, &holdMs, &b) >= 1 && a > 0 && b >= 0) {
        set(Kind::Motor, a, holdMs, b);
        Serial.printf("RAD_WALL_IS 1 %d %u %d\n", hundredths(a), holdMs, static_cast<int>(b));
    } else if (sscanf(rest, "current %f", &a) == 1 && a > 0) {
        set(Kind::Current, a, 0, 0);
        Serial.printf("RAD_WALL_IS 2 %d\n", hundredths(a));
    } else if (sscanf(rest, "stream %u", &number) == 1) {
        streamIntervalMs = number == 0 ? 0 : 1000 / (number > 50 ? 50 : number);
        Serial.println("RAD_WALL_COLUMNS ms,touching,real,said,command,drawing,hold,yields");
    } else {
        Serial.println("RAD_WALL_ERROR unknown");
    }
    return true;
}

void consolePoll() {
    if (!announced) {
        announced = true;
        Serial.println("RAD_WALL_BENCH pretended wall: a bench build, never a release");
    }
    if (tripState.load() == Tripped::Stopped) {
        bench_fence::Trip trip;
        portENTER_CRITICAL(&mux);
        trip = tripped;
        portEXIT_CRITICAL(&mux);
        playing = false;
        Serial.printf("RAD_WALL_TRIP {\"why\":\"%s\",\"ms\":%u,\"real\":%d,\"command\":%d,\"speed\":%d,\"gap\":%u,\"longest\":%u,\"stopUs\":%u}\n",
                      bench_fence::name(trip.why), unsigned(trip.atMs), hundredths(trip.carriageMm), hundredths(trip.commandMm),
                      std::isfinite(trip.mmS) ? static_cast<int>(trip.mmS) : 0, unsigned(trip.gapMs), unsigned(trip.longestGapMs),
                      unsigned(stopTookUs.load()));
        tripState = Tripped::No;
    }
    static unsigned told = 0;
    Done step{};
    portENTER_CRITICAL(&mux);
    const unsigned happened = doneCount;
    if (happened < told) told = 0;
    if (told < happened) step = done[told];
    portEXIT_CRITICAL(&mux);
    if (told < happened) {
        ++told;
        Serial.printf("RAD_WALL_STEP {\"act\":\"%s\",\"ms\":%u,\"real\":%d,\"command\":%d}\n", name(step.act),
                      unsigned(step.atMs), hundredths(step.realMm), hundredths(step.commandMm));
    }
    const uint32_t now = millis();
    if (playing && now - lastWordMs > nobodyThereMs) {
        playing = false;
        writeBleSpeed(0, true);
        streaming::requestDrawnPatternStop();
        Serial.println("RAD_WALL_NOBODY stopped");
    }
    if (streamIntervalMs == 0 || now - streamedAtMs < streamIntervalMs) return;
    streamedAtMs = now;
    int hold = -1;
    float drawingMm = NAN, commandMm = NAN;
    if (!streaming::benchHold(hold, drawingMm, commandMm)) return;
    Serial.printf("WALL,%u,%d,%d,%d,%d,%d,%d,%u\n", unsigned(now), touchingNow.load() ? 1 : 0, hundredths(realNow.load()),
                  hundredths(saidNow.load()), hundredths(commandMm), hundredths(drawingMm), hold,
                  unsigned(forceLimit::status().yields));
}

}  // namespace pretended_wall
