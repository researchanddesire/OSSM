#include "services/bench_report.h"
#include "ble.h"

#include "settings.h"

BLEState bleState;

void writeBleSpeed(float value, bool selectBleSource) {
    settings.speedBLE = value;
    bench_report::speedWritten();
    if (selectBleSource) bleState.lastSpeedCommandWasFromBLE = true;
}
