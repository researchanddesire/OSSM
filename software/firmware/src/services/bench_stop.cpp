#include "bench_stop.h"

#include <Arduino.h>
#include <FastAccelStepper.h>

#include "ossm/Events.h"
#include "ossm/state/state.h"
#include "services/serialIdentityProtocol.h"

extern volatile bool benchOldDepth;     // in StrokeEngine.cpp

namespace {
constexpr int32_t stepsPerMm = 20;
FastAccelStepper *pulse = nullptr;
TaskHandle_t forcer = nullptr, watcher = nullptr;
volatile bool armed = false, forcedNow = false, recording = false;
volatile uint32_t missed = 0, commandUs = 0, givenUs = 0, modeStack = 0;
volatile int32_t lastTarget = 0;
volatile uint32_t momentUs[6] = {};
volatile int32_t momentAt[6] = {};
volatile int passed = 6;

struct Halt {
    bool forced, today, pending, queueRan;
    uint32_t commandUs, givenUs, beginUs, holdsUs, callerStack, modeStack;
    int32_t at, queued, target;
    char caller[16];
} halt;

// Stops about 1 ms after a target that the library has not taken over yet.
void force(void *) {
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (!armed) continue;
        vTaskDelay(1);
        if (pulse->targetPos() == lastTarget || !pulse->isQueueRunning()) {
            missed = missed + 1;
            continue;
        }
        armed = false;
        forcedNow = true;
        commandUs = micros();
        stateMachine->process_event(ReturnToMenu{});
    }
}

// Every millisecond from the stop on, until nothing has moved for half a second.
void watch(void *) {
    unsigned count = 0;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        int32_t place = pulse->getCurrentPosition();
        uint32_t movedUs = micros();
        while (micros() - movedUs < 500000) {
            vTaskDelay(1);
            const int32_t now = pulse->getCurrentPosition();
            if (now == place) continue;
            place = now;
            movedUs = micros();
        }
        const Halt h = halt;
        const bool known = h.beginUs - h.commandUs < 1000000;
        const int32_t beyond = place - h.queued;
        Serial.printf("RAD_BENCH_HALT {\"n\":%u,\"form\":\"%s\",\"forced\":%s,\"pending\":%s,\"queue_ran\":%s,"
                      "\"after_target_us\":%lu,\"to_lock_us\":%ld,\"lock_us\":%lu,\"at\":%ld,\"queued\":%ld,"
                      "\"target\":%ld,\"end\":%ld,\"beyond\":%ld,\"still_us\":%lu,\"caller\":\"%s\","
                      "\"caller_stack\":%lu,\"mode_stack\":%lu,\"missed\":%lu}\n",
                      ++count, h.today ? "today" : "repaired", h.forced ? "true" : "false",
                      h.pending ? "true" : "false", h.queueRan ? "true" : "false",
                      (unsigned long)(h.beginUs - h.givenUs), known ? long(h.beginUs - h.commandUs) : -1L,
                      (unsigned long)(h.holdsUs - h.beginUs), long(h.at), long(h.queued), long(h.target),
                      long(place), long(beyond < 0 ? -beyond : beyond),
                      (unsigned long)(movedUs - (known ? h.commandUs : h.beginUs)), h.caller,
                      (unsigned long)h.callerStack, (unsigned long)h.modeStack, (unsigned long)missed);
        recording = false;
    }
}
}  // namespace

namespace bench_stop {
volatile bool today = false;
volatile int32_t offsetSteps = 0;

void begin(FastAccelStepper *stepper) { pulse = stepper; }

void commandCame() { commandUs = micros(); }

void moment(int which) {
    if (passed != which || pulse == nullptr) return;
    momentUs[which] = micros();
    momentAt[which] = pulse->getCurrentPosition();
    passed = which + 1;
}

void speedCame(bool zero) {
    passed = zero ? 0 : 6;
    if (zero) moment(0);
}

void targetGiven(int32_t target, bool fresh) {
    if (fresh) {
        givenUs = micros();
        lastTarget = target;
        if (armed && forcer != nullptr) xTaskNotifyGive(forcer);
    }
    static uint32_t measuredMs = 0;
    if (watcher == nullptr || millis() - measuredMs < 300) return;
    measuredMs = millis();
    modeStack = uxTaskGetStackHighWaterMark(nullptr);
}

void stopBegins() {
    const bool forced = forcedNow;
    forcedNow = false;
    if (watcher == nullptr || recording || !pulse->isRunning()) return;
    halt.beginUs = halt.holdsUs = micros();
    halt.at = pulse->getCurrentPosition();
    halt.queued = pulse->getPositionAfterCommandsCompleted();
    halt.pending = pulse->targetPos() != lastTarget;
    halt.queueRan = pulse->isQueueRunning();
    halt.target = lastTarget;
    halt.commandUs = commandUs;
    halt.givenUs = givenUs;
    halt.modeStack = modeStack;
    halt.today = today;
    halt.forced = forced;
    recording = true;
    xTaskNotifyGive(watcher);
}

void stopHolds() {
    if (recording) halt.holdsUs = micros();
}

void stopReturned() {
    if (!recording) return;
    halt.callerStack = uxTaskGetStackHighWaterMark(nullptr);
    strlcpy(halt.caller, pcTaskGetName(nullptr), sizeof(halt.caller));
}

bool command(const char *line) {
    if (strncmp(line, "benchstop ", 10) != 0) return false;
    if (pulse != nullptr && watcher == nullptr) {
        xTaskCreatePinnedToCore(watch, "benchWatch", 3072, nullptr, 22, &watcher, 1);
        xTaskCreatePinnedToCore(force, "benchForce", 4096, nullptr, 23, &forcer, 1);
    }
    uint32_t n = 0;
    if (strcmp(line, "benchstop delay") == 0) {
        Serial.printf("RAD_BENCH delay now=%lu passed=%d us=%lu,%lu,%lu,%lu,%lu,%lu at=%ld,%ld,%ld,%ld,%ld,%ld form=%s depth=%s\n",
                      (unsigned long)micros(), passed,
                      (unsigned long)momentUs[0], (unsigned long)momentUs[1], (unsigned long)momentUs[2],
                      (unsigned long)momentUs[3], (unsigned long)momentUs[4], (unsigned long)momentUs[5],
                      long(momentAt[0]), long(momentAt[1]), long(momentAt[2]), long(momentAt[3]), long(momentAt[4]), long(momentAt[5]),
                      today ? "today" : "repaired", benchOldDepth ? "old" : "new");
        return true;
    }
    if (strcmp(line, "benchstop today") == 0) today = true;
    else if (strcmp(line, "benchstop repaired") == 0) today = false;
    else if (strcmp(line, "benchstop arm") == 0) { missed = 0; armed = true; }
    else if (strcmp(line, "benchstop idle") == 0) armed = false;
    else if (strcmp(line, "benchstop olddepth") == 0) benchOldDepth = true;
    else if (strcmp(line, "benchstop newdepth") == 0) benchOldDepth = false;
    else if (serialIdentity::unsignedArgument(line, "benchstop offset", n) && n <= 100) offsetSteps = n * stepsPerMm;
    else return false;
    Serial.printf("RAD_BENCH stop form=%s armed=%d offset=%ld missed=%lu tasks=%d depth=%s\n", today ? "today" : "repaired",
                  armed ? 1 : 0, long(offsetSteps / stepsPerMm), (unsigned long)missed,
                  watcher != nullptr && forcer != nullptr ? 1 : 0, benchOldDepth ? "old" : "new");
    return true;
}
}  // namespace bench_stop
