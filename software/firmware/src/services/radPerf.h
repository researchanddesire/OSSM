#pragma once

#include <stddef.h>
#include <stdint.h>

// Test Rig performance telemetry: RAD_PERF serial records, schema 1.
//
// Only rig builds (RAD_HIL_VARIANT) contain it; everywhere else each call
// below is an empty inline. It observes and reports. It never changes state,
// pacing, what is drawn, or any stack or heap budget.
//
// This file and radPerf.cpp are the same in the OSSM, Lockbox, Trainer and
// Radar firmware. Each product lists its own tasks in radPerfTasks.h.

struct RadPerfTask {
    const char* name;     // FreeRTOS task name, exactly as created
    uint32_t stackBytes;  // bytes requested at creation; 0 when not known here
};

#if defined(RAD_HIL_VARIANT) && defined(ARDUINO)

// The application mode that frames count under until the next call. Pass the
// state name ("menu.idle", "play", ...): letters, digits and . _ : - only.
// The first 27 characters are copied.
void radPerfMode(const char* mode);

// One frame, or one redrawn region, reached the display. drawMicros is the
// time spent drawing and sending it, or 0 when it was not measured. A mode
// given here applies to this frame only.
void radPerfFrame(uint32_t drawMicros = 0, const char* mode = nullptr);

// The rig observer calls this after every heartbeat.
void radPerfReport(uint32_t bootId, const RadPerfTask* tasks, size_t taskCount);

// Times a draw and counts it as one frame when it leaves scope.
class RadPerfDraw {
  public:
    explicit RadPerfDraw(const char* mode = nullptr);
    ~RadPerfDraw();
    RadPerfDraw(const RadPerfDraw&) = delete;
    RadPerfDraw& operator=(const RadPerfDraw&) = delete;
    // Nothing reached the display after all: count no frame.
    void cancel() { counted_ = false; }

  private:
    const char* mode_;
    int64_t started_;
    bool counted_ = true;
};

#else

inline void radPerfMode(const char*) {}
inline void radPerfFrame(uint32_t = 0, const char* = nullptr) {}
class RadPerfDraw {
  public:
    explicit RadPerfDraw(const char* = nullptr) {}
    ~RadPerfDraw() {}
    void cancel() {}
};

#endif
