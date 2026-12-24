#pragma once

#include <cstdint>

#include <freertos/FreeRTOS.h>

// Takes a lent priority back from a task that holds a lock for long
// (lib/OSSMLogic/src/priority_loan.h). One task at a time is watched: the MQTT
// client's, while it connects.

struct PriorityLoans {
    uint32_t takenBack = 0;
    UBaseType_t highest = 0;
};

// Both are called by the watched task itself. `own` is the priority that it was
// created with. After the end nothing refers to the task any more.
void priorityLoanWatchBegin(UBaseType_t own);
PriorityLoans priorityLoanWatchEnd();

// Called every 5 ms by the motor safety monitor, which runs above every task
// that a loan could hold up. The OSSM ALT has no monitor: its button task, at the
// same priority, looks every 25 ms.
void priorityLoanLook();
