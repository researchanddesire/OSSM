#include "ble.h"

#include "services/bench_page.h"
#include "settings.h"

BLEState bleState;

void writeBleSpeed(float value, bool selectBleSource) {
    settings.speedBLE = value;
    if (selectBleSource) bleState.lastSpeedCommandWasFromBLE = true;
    if (selectBleSource && value == 0) bench_page::speedCame();
}
