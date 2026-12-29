#pragma once

struct NimBLEServer {
    int getConnectedCount() { return 0; }
};
struct NimBLEDevice {
    static NimBLEServer *getServer() { return nullptr; }
};
