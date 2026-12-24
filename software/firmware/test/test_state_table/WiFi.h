#pragma once

// All the state table asks the network for: is the OSSM online?

constexpr int WL_CONNECTED = 3;

namespace fake {
inline bool online = false;
}

struct WiFiClass {
    static int status() { return fake::online ? WL_CONNECTED : 0; }
};
