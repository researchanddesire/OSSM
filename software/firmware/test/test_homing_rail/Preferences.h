#pragma once

// Stand-in for the simulated OSSM (rail.h): nothing is stored.

struct Preferences {
    bool begin(const char *, bool) { return false; }
    bool getBool(const char *, bool otherwise) { return otherwise; }
    void end() {}
};
