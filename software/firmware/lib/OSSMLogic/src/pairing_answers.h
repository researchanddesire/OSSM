#pragma once

#include <ArduinoJson.h>

#include <cstdint>

#include "pairing_session.h"

// Reads what the dashboard answers a sign-in and a pairing window with. The
// routes are listed in docs/pairing.md.
namespace pairing_answers {

// 200 from POST /api/ossm/auth, the sign-in after a start.
struct SignIn {
    bool understood = false;  // false: this is not the route's answer
    bool isPaired = false;
};

// Only the owner matters here. The answer also carries a code, for firmware
// that shows it, and for an OSSM that has an owner that code is empty or a
// stand-in: 1.0.79 to 1.0.81 checked the code first and told people with a
// paired OSSM that pairing had failed.
inline SignIn signIn(JsonVariantConst body) {
    SignIn answer;
    const JsonVariantConst isPaired = body["isPaired"];
    answer.understood = isPaired.is<bool>();
    answer.isPaired = answer.understood && isPaired.as<bool>();
    return answer;
}

// The answer to POST /api/ossm/v2/pairing. The texts belong to `body`.
struct Start {
    pairing_session::StartAnswer answer = pairing_session::StartAnswer::Error;
    const char *code = nullptr;
    const char *pairingId = nullptr;
    uint32_t expiresInS = 0;
};

inline Start start(int httpStatus, JsonVariantConst body) {
    Start answer;
    answer.code = body["code"].as<const char *>();
    answer.pairingId = body["pairingId"].as<const char *>();
    answer.expiresInS = body["expiresIn"].as<uint32_t>();
    answer.answer = pairing_session::startAnswerFrom(httpStatus, body["status"].as<const char *>(),
                                                     body["isPaired"].as<bool>(), answer.code,
                                                     answer.pairingId);
    return answer;
}

// The answer to POST /api/ossm/v2/is-paired.
inline pairing_session::PollAnswer poll(int httpStatus, JsonVariantConst body) {
    return pairing_session::pollAnswerFrom(httpStatus, body["status"].as<const char *>());
}

}  // namespace pairing_answers
