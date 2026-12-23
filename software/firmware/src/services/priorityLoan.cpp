#include "priorityLoan.h"

#include <atomic>

#include <freertos/task.h>

#include "fast_code.h"
#include "priority_loan.h"
#include "communication/bench_net.h"

namespace {
// Held for a whole look: once the watch has ended, nobody uses the handle and
// the task may be deleted. FreeRTOS's own lock is taken inside.
portMUX_TYPE loanMux = portMUX_INITIALIZER_UNLOCKED;
std::atomic<TaskHandle_t> watched{nullptr};
UBaseType_t ownPriority = 0;
priority_loan::Watch watch;
PriorityLoans loans;

struct WatchedTask {
    TaskHandle_t handle;
    unsigned priority() const { return uxTaskPriorityGet(handle); }
    void setPriority(unsigned priority) { vTaskPrioritySet(handle, priority); }
};
}  // namespace

void priorityLoanWatchBegin(UBaseType_t own) {
    portENTER_CRITICAL(&loanMux);
    ownPriority = own;
    watch = {};
    loans = {};
    // Spelled out: without a handle ESP-IDF 4.4 answers some questions for the
    // task that runs on CPU0.
    watched = xTaskGetCurrentTaskHandle();
    portEXIT_CRITICAL(&loanMux);
}

PriorityLoans priorityLoanWatchEnd() {
    portENTER_CRITICAL(&loanMux);
    watched = nullptr;
    const PriorityLoans seen = loans;
    loans = {};
    portEXIT_CRITICAL(&loanMux);
    return seen;
}

OSSM_FAST_CODE_WHOLE void priorityLoanLook() {
    if (watched.load(std::memory_order_relaxed) == nullptr || benchNetWatchOff) return;
    portENTER_CRITICAL(&loanMux);
    WatchedTask task{watched.load(std::memory_order_relaxed)};
    if (task.handle != nullptr) {
        const UBaseType_t lent = watch.look(task, ownPriority);
        if (lent != 0) { ++loans.takenBack; benchNetTakenBack(lent); }
        if (lent > loans.highest) loans.highest = lent;
    }
    portEXIT_CRITICAL(&loanMux);
}
