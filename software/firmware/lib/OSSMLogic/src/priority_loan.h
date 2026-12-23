#pragma once

// A task that holds a lock is lent the priority of a higher task that waits
// for it, so that it gives the lock back sooner. FreeRTOS (ESP-IDF 4.4,
// xTaskPriorityDisinherit) ends such a loan only when the task holds no lock at
// all. A task that keeps one lock for a whole second therefore runs with every
// loan until that second is over, long after the short lock that it was for.
// This takes an overdue loan back. Pure logic, tested on the native platform;
// services/priorityLoan.cpp supplies the task and the looks.
namespace priority_loan {

// Looks in a row that must find the task above its own priority. A loan that
// still serves its purpose is over before the second look.
constexpr unsigned looksUntilOverdue = 2;

class Watch {
  public:
    // One look at the task. `Task` has priority() and setPriority(), with the
    // rules of uxTaskPriorityGet and vTaskPrioritySet. Returns the lent
    // priority that was taken back, or 0.
    template <class Task>
    unsigned look(Task &task, unsigned own) {
        const unsigned now = task.priority();
        if (now <= own) {
            above_ = 0;
            return 0;
        }
        if (++above_ < looksUntilOverdue) return 0;
        above_ = 0;
        // vTaskPrioritySet leaves a lent priority alone and only changes the
        // one that the task goes back to later. So the lent priority first
        // becomes the task's own, and then the task is set to its real one.
        task.setPriority(now);
        task.setPriority(own);
        return now;
    }

  private:
    unsigned above_ = 0;
};

}  // namespace priority_loan
