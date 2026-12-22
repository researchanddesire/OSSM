#include "bench2298.h"

#include <Arduino.h>
#include <FastAccelStepper.h>
#include <fas_queue/stepper_queue.h>

#include "services/motorMotion.h"
#include "services/serialIdentityProtocol.h"
#include "services/stepper.h"

// The library declares this class a friend for its own tests.
class FastAccelStepperTest {
public:
    static StepperQueue *queue(const FastAccelStepper *s) { return s->_queue(); }
    static uint32_t planTicks(const FastAccelStepper *s) { return s->_forward_planning_in_ticks; }
};

namespace {
constexpr uint32_t ticksPerUs = TICKS_PER_S / 1000000;
constexpr uint32_t lookEveryUs = 250;
// 100 mm/s. The last steps of a ramp are below 1000 steps/s at the highest
// acceleration, so a queue that ends above this ended in the middle of a move.
constexpr uint32_t atSpeed = 2000;
constexpr unsigned buckets = 25;

FastAccelStepper *pulse = nullptr;
StepperQueue *queue = nullptr;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t deafUntil = 0, takenUntil = 0;
volatile bool deafOn = false, takenOn = false;

struct Seen {
    uint32_t looks = 0, lookMaxUs = 0;
    uint32_t fast = 0, topSpeed = 0;
    uint32_t gaps = 0, gapMaxUs = 0, gapSpeed = 0;  // ramp not finished, at speed
    uint32_t slowGaps = 0;                          // the same below that speed
    uint32_t rawGaps = 0, rawMaxUs = 0;             // timed frames (drawn patterns)
    uint32_t lowUs = UINT32_MAX, refillMaxUs = 0;
    uint32_t left[buckets]{};
} seen;

struct Stop { uint32_t speed, us; int32_t steps; };
Stop stops[16];
unsigned stopCount = 0;
bool stopping = false;
uint32_t stopAt = 0, stopSpeed = 0;
int32_t stopFrom = 0;

// Every 250 us from a hardware timer. Reads the queue's fields themselves: the
// library's own getters switch interrupts back on, which an interrupt must not.
void look() {
    static uint32_t lookedAt = 0, speedSeen = 0, leftSeen = 0, refilledAt = 0, endedAt = 0;
    static bool ran = false, endedRamp = false, endedFast = false;
    const uint32_t now = micros();
    const bool running = queue->_isRunning;
    const bool ramp = pulse->isRampGeneratorActive();
    portENTER_CRITICAL_ISR(&mux);
    ++seen.looks;
    if (lookedAt != 0 && now - lookedAt > seen.lookMaxUs) seen.lookMaxUs = now - lookedAt;
    lookedAt = now;
    if (running) {
        const uint8_t rp = queue->read_idx, wp = queue->next_write_idx;
        uint32_t ticks = 0, speed = 0;
        if (rp != wp) {
            const queue_entry &current = queue->entry[rp & QUEUE_LEN_MASK];
            if (current.hasSteps && current.ticks != 0) speed = TICKS_PER_S / current.ticks;
            for (uint8_t i = rp + 1; i != wp; ++i) {
                const queue_entry &next = queue->entry[i & QUEUE_LEN_MASK];
                ticks += uint32_t(next.ticks) * (next.steps > 1 ? next.steps : 1);
            }
        }
        const uint32_t left = ticks / ticksPerUs;
        if (!ran && endedAt != 0) {
            const uint32_t length = now - endedAt;
            if (endedRamp && endedFast) {
                ++seen.gaps;
                if (length > seen.gapMaxUs) { seen.gapMaxUs = length; seen.gapSpeed = speedSeen; }
            } else if (endedRamp) {
                ++seen.slowGaps;
            } else if (endedFast && length < 100000) {
                ++seen.rawGaps;
                if (length > seen.rawMaxUs) seen.rawMaxUs = length;
            }
            endedAt = 0;
        }
        if (speed >= atSpeed && ramp) {
            ++seen.fast;
            if (speed > seen.topSpeed) seen.topSpeed = speed;
            if (left < seen.lowUs) seen.lowUs = left;
            ++seen.left[left / 1000 < buckets ? left / 1000 : buckets - 1];
            if (left > leftSeen + 1000) {
                if (refilledAt != 0 && now - refilledAt > seen.refillMaxUs)
                    seen.refillMaxUs = now - refilledAt;
                refilledAt = now;
            }
        } else {
            refilledAt = 0;
        }
        leftSeen = left;
        if (speed != 0) speedSeen = speed;
    } else {
        if (ran) {
            endedAt = now;
            endedRamp = ramp;
            endedFast = speedSeen >= atSpeed;
        }
        refilledAt = 0;
        leftSeen = 0;
    }
    ran = running;
    if (stopping && !running && !ramp) {
        stopping = false;
        if (stopCount < 16) {
            const int32_t moved = queue->queue_end.pos - stopFrom;
            stops[stopCount++] = {stopSpeed, now - stopAt, moved < 0 ? -moved : moved};
        }
    }
    portEXIT_CRITICAL_ISR(&mux);
}

void printGaps() {
    portENTER_CRITICAL(&mux);
    const Seen s = seen;
    seen = Seen{};
    portEXIT_CRITICAL(&mux);
    char line[640];
    int used = snprintf(line, sizeof(line),
        "RAD_BENCH_GAPS {\"plan_ms\":%lu,\"rate_ms\":%u,\"looks\":%lu,\"look_max_us\":%lu,\"fast\":%lu,\"top\":%lu,"
        "\"gaps\":%lu,\"gap_max_us\":%lu,\"gap_speed\":%lu,\"slow\":%lu,\"raw\":%lu,\"raw_max_us\":%lu,"
        "\"low_us\":%lu,\"refill_max_us\":%lu,\"left_ms\":[",
        (unsigned long)(FastAccelStepperTest::planTicks(pulse) / (TICKS_PER_S / 1000)),
        unsigned(stepperEngine._task_rate()), (unsigned long)s.looks, (unsigned long)s.lookMaxUs,
        (unsigned long)s.fast, (unsigned long)s.topSpeed, (unsigned long)s.gaps, (unsigned long)s.gapMaxUs,
        (unsigned long)s.gapSpeed, (unsigned long)s.slowGaps, (unsigned long)s.rawGaps,
        (unsigned long)s.rawMaxUs, (unsigned long)(s.lowUs == UINT32_MAX ? 0 : s.lowUs),
        (unsigned long)s.refillMaxUs);
    for (unsigned i = 0; i < buckets && used < int(sizeof(line)) - 16; ++i)
        used += snprintf(line + used, sizeof(line) - used, i ? ",%lu" : "%lu", (unsigned long)s.left[i]);
    snprintf(line + used, sizeof(line) - used, "]}");
    Serial.println(line);
}

void printStops() {
    Stop copy[16];
    portENTER_CRITICAL(&mux);
    const unsigned count = stopCount;
    for (unsigned i = 0; i < count; ++i) copy[i] = stops[i];
    stopCount = 0;
    portEXIT_CRITICAL(&mux);
    Serial.printf("RAD_BENCH_STOPS %u\n", count);
    for (unsigned i = 0; i < count; ++i)
        Serial.printf("RAD_BENCH_STOP {\"speed\":%lu,\"us\":%lu,\"steps\":%ld}\n",
                      (unsigned long)copy[i].speed, (unsigned long)copy[i].us, (long)copy[i].steps);
}
}  // namespace

namespace bench2298 {
void begin() {
    pulse = getMotorPulseStepper();
    if (pulse == nullptr) return;
    queue = FastAccelStepperTest::queue(pulse);
    hw_timer_t *timer = timerBegin(3, 80, true);
    timerAttachInterrupt(timer, look, false);
    timerAlarmWrite(timer, lookEveryUs, true);
    timerAlarmEnable(timer);
}

bool deaf() {
    if (deafOn && int32_t(millis() - deafUntil) >= 0) deafOn = false;
    return deafOn;
}

bool driveTaken() {
    if (takenOn && int32_t(millis() - takenUntil) >= 0) takenOn = false;
    return takenOn;
}

void stopRequested() {
    if (pulse == nullptr || !pulse->isRunning()) return;
    const int32_t at = pulse->getCurrentPosition();
    const int32_t speed = pulse->getCurrentSpeedInMilliHz(true) / 1000;
    portENTER_CRITICAL(&mux);
    if (!stopping) {
        stopping = true;
        stopAt = micros();
        stopFrom = at;
        stopSpeed = speed < 0 ? -speed : speed;
    }
    portEXIT_CRITICAL(&mux);
}

bool command(const char *line) {
    uint32_t n = 0;
    if (strcmp(line, "benchgaps") == 0) printGaps();
    else if (strcmp(line, "benchstops") == 0) printStops();
    else if (serialIdentity::unsignedArgument(line, "benchplan", n) && n >= 6 && n <= 20 && pulse) {
        pulse->setForwardPlanningTimeInMs(n);
        Serial.printf("RAD_BENCH plan %lu\n", (unsigned long)n);
    } else if (serialIdentity::unsignedArgument(line, "benchrate", n) && n >= 1 && n <= 4) {
        stepperEngine.task_rate(n);
        Serial.printf("RAD_BENCH rate %lu\n", (unsigned long)n);
    } else if (serialIdentity::unsignedArgument(line, "benchdeaf", n) && n >= 1 && n <= 600) {
        deafUntil = millis() + n;
        deafOn = true;
        Serial.printf("RAD_BENCH deaf %lu at %lu\n", (unsigned long)n, (unsigned long)millis());
    } else if (serialIdentity::unsignedArgument(line, "benchtaken", n) && n >= 1 && n <= 600) {
        takenUntil = millis() + n;
        takenOn = true;
        Serial.printf("RAD_BENCH taken %lu at %lu\n", (unsigned long)n, (unsigned long)millis());
    } else {
        return false;
    }
    return true;
}
}  // namespace bench2298
