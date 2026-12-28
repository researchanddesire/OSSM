#pragma once

#include <ArduinoJson.h>

#include <mutex>
#include <string>

#include "FirmwareUpdateProtocol.h"

namespace firmware {

// The update the last check refused, for the dashboard. The update task
// writes it and the MQTT task reads it for the /firmware report, which the
// OSSM sends every time it connects, also right after a check. It lives in
// memory only: a restart forgets it, and so does the next check that finds
// nothing wrong.
class RefusedUpdate {
  public:
    void keep(const UpdateRefusal refusal, const Decision &decision) {
        std::lock_guard<std::mutex> guard(lock_);
        refusal_ = refusal;
        track_ = decision.assignedTrack;
        version_ = decision.nextHopVersion;
        buildSha_ = decision.buildSha;
    }

    void forget() {
        std::lock_guard<std::mutex> guard(lock_);
        refusal_ = UpdateRefusal::NONE;
        track_.clear();
        version_.clear();
        buildSha_.clear();
    }

    // Adds "updateRefused" to the report. Nothing when no update was refused,
    // so an ordinary report stays as it is. What was offered is left out when
    // the answer was refused before it was read to the end.
    void addTo(JsonDocument &report) {
        std::lock_guard<std::mutex> guard(lock_);
        if (refusal_ == UpdateRefusal::NONE) return;
        const JsonObject refused = report["updateRefused"].to<JsonObject>();
        refused["reason"] = updateRefusalCode(refusal_);
        if (!track_.empty()) refused["track"] = track_;
        if (!version_.empty()) refused["version"] = version_;
        if (!buildSha_.empty()) refused["buildSha"] = buildSha_;
    }

  private:
    std::mutex lock_;
    UpdateRefusal refusal_ = UpdateRefusal::NONE;
    std::string track_;
    std::string version_;
    std::string buildSha_;
};

inline RefusedUpdate &refusedUpdate() {
    static RefusedUpdate instance;
    return instance;
}

}  // namespace firmware
