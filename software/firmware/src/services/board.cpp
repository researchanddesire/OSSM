#include "services/serialIdentity.h"
#include "board.h"

#include "services/driveTuning.h"
#include "services/stiffness.h"
#include "services/driveGuard.h"
#include "services/boardSupply.h"
#include "services/forceLimit.h"
#include "services/motor.h"
#include "services/ossmHat.h"
#include "services/serialKnob.h"
#include "services/motorSafety.h"
#include "utils/analog.h"

#include <driver/adc.h>

#include <mutex>

#include "knob_filter.h"

bool USE_LATENCY_COMPENSATION = false;
// Without a knob, a BLE speed is absolute rather than capped by the knob.
bool USE_SPEED_KNOB_AS_LIMIT = Pins::Remote::hasSpeedKnob;

float readSpeedKnobPercent() {
    if (!Pins::Remote::hasSpeedKnob) return 0.0f;
    const int turned = serial_knob::raw();  // BENCH ONLY
    if (turned >= 0) return turned * 100.0f / 4096.0f;
    return getAnalogAveragePercent(SampleOnPin{Pins::Remote::speedPotPin, 50});
}

// analogRead() sets the pin and its channel up again before every sample,
// which takes longer than the sample. Once per window is enough.
static uint16_t sampleSpeedKnob(bool setUpPin) {
    const int turned = serial_knob::raw();  // BENCH ONLY
    if (turned >= 0) return static_cast<uint16_t>(turned);
    const int channel = digitalPinToAnalogChannel(Pins::Remote::speedPotPin);
    const bool onAdc1 = channel >= 0 && channel < ADC1_CHANNEL_MAX;
    if (setUpPin || !onAdc1) return analogRead(Pins::Remote::speedPotPin);
    return static_cast<uint16_t>(adc1_get_raw(static_cast<adc1_channel_t>(channel)));
}

float pollSpeedKnobPercent() {
    if (!Pins::Remote::hasSpeedKnob) return 0.0f;
    // One screen loop polls at a time; two overlap for a pass when a page
    // hands over to the next.
    static std::mutex knobMutex;
    static knob_filter::MovingAverage knob;
    static uint32_t polledAtMs = 0;
    std::lock_guard<std::mutex> lock(knobMutex);
    const uint32_t now = millis();
    // After a pause the old samples say nothing: fill the whole window.
    const bool fresh = !knob.full() || now - polledAtMs > 100;
    if (fresh) knob.reset();
    const int samples = fresh ? knob_filter::MovingAverage::capacity : 4;
    for (int sample = 0; sample < samples; ++sample)
        knob.push(sampleSpeedKnob(fresh && sample == 0));
    polledAtMs = now;
    return knob.percent();
}

void initBoard(bool waitForDisableHold) {
    configureSerialIdentityUsb();
    Serial.begin(115200);
    startSerialIdentity();

    pinMode(Pins::Remote::encoderSwitch,
            INPUT_PULLDOWN);  // Rotary Encoder Pushbutton

#if OSSM_HAT_SERIAL_BACKEND
    digitalWrite(Pins::Hat::direction, LOW);
    pinMode(Pins::Hat::direction, OUTPUT);
    pinMode(Pins::Hat::rx, INPUT);
    pinMode(Pins::Hat::tx, INPUT);
    digitalWrite(Pins::Driver::motorEnablePin, HIGH);
#endif
    pinMode(Pins::Driver::motorEnablePin, OUTPUT);
    pinMode(Pins::Wifi::resetPin, INPUT_PULLDOWN);
    if (Pins::Remote::hasSpeedKnob) {
        pinMode(Pins::Remote::speedPotPin, INPUT);
        adcAttachPin(Pins::Remote::speedPotPin);
    }

    analogReadResolution(12);
    analogSetAttenuation(ADC_11db);  // allows us to read almost full 3.3V range
    // The ADC driver's lock and the knob filter's lock are created on first
    // use. With a HAT nothing reads the ADC until a page or a remote asks for
    // the knob, long after start-up, and the two small blocks then sat in the
    // largest free block of internal RAM for good. Take them now.
    pollSpeedKnobPercent();
    analogRead(Pins::Driver::currentSensorPin);
    boardSupply::begin();
    initStepper();
    motor::begin();
    initMotorSafety();
    forceLimit::begin();
    // A tuning session a restart cut short: the drive's own values go back.
    driveTuning::begin();
    stiffness::begin();
    // Thermal and supply guard, alarm messages: reads only (driveGuard.h).
    driveGuard::begin();
    // A HAT owns IO2/IO22/IO33; otherwise the expansion pins are outputs.
    const int expansionPins[] = {Pins::GPIO::pin1, Pins::GPIO::pin2,
                                 Pins::GPIO::pin3, Pins::GPIO::pin4};
    for (int pin : expansionPins) {
        if (!motor::reservesPin(pin)) pinMode(pin, OUTPUT);
    }
    initEncoder();
    initLED();
    // Last: the HAT search started above has been running meanwhile.
    if (waitForDisableHold) finishStepperDisableHold();
}
