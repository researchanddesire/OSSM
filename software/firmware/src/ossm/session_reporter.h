#ifndef OSSM_SESSION_REPORTER_H
#define OSSM_SESSION_REPORTER_H

#include <stdint.h>

// Counts each play of an OSSM that may have an owner on the dashboard, and
// reports it there (session_report.h). Once the dashboard has said that there
// is none, nothing runs and nothing is allocated, and every play that was not
// reported yet is dropped: whoever pairs this OSSM next must not get it.
namespace session_reporter {

// A play runs under this control revision (services/motorSafety.h), and the
// carriage's position counts in the frame of its mode. Ask on every pass of
// the mode: the first call begins the count, or the first one once the OSSM may
// have an owner. The play is over when its revision is.
void count(uint64_t revision);

// Seconds between two reports, as the dashboard answers at sign-in, 0 when it
// does not say. Holds from the next play.
void setSeconds(uint32_t seconds);

}  // namespace session_reporter

#endif  // OSSM_SESSION_REPORTER_H
