#pragma once

#include <ArduinoJson.h>
#include <algorithm>
#include <cstdio>
#include <cstring>

#include "pattern_catalog_json.h"
#include "saved_pattern_library.h"

// Saved patterns the dashboard keeps up to date over Wi-Fi.
//
// An OSSM that signs in to the broker with its own login reports what its four
// slots hold (ossm/<login>/patterns). The dashboard answers with the newest
// version of a pattern the owner put in one of them (ossm/<login>/patterns/<slot>),
// and sends it again when the owner edits it. The broker keeps nothing: a
// message that finds no OSSM is gone, and the next report asks for it again.
//
// A slot is linked while it holds exactly what the dashboard last put there.
// Saving over Bluetooth ends that by itself, because the content no longer
// matches, and the dashboard then replaces it only with the owner's word.
namespace pattern_link {

using streaming::patternSlotCount;

constexpr size_t maxMessageBytes = 2048;
constexpr size_t signatureChars = 64;

// A message is worked on only with this much internal RAM free: its text, the
// parsed message, the pattern, the saved patterns while one is written, and the
// worker's own stack.
constexpr size_t minFree = 24 * 1024;
constexpr size_t minLargestBlock = 8 * 1024;
inline bool roomForWork(size_t free, size_t largestBlock) {
    return free >= minFree && largestBlock >= minLargestBlock;
}

// The slot a topic names, "<base>/patterns/<0..3>", or -1.
inline int slotOfTopic(const char *topic, size_t length, const char *base) {
    static constexpr char middle[] = "/patterns/";
    constexpr size_t middleLength = sizeof(middle) - 1;
    const size_t baseLength = std::strlen(base);
    if (!topic || !baseLength || length != baseLength + middleLength + 1 ||
        std::memcmp(topic, base, baseLength) || std::memcmp(topic + baseLength, middle, middleLength))
        return -1;
    const int slot = topic[length - 1] - '0';
    return slot >= 0 && slot < patternSlotCount ? slot : -1;
}

// ---- What a slot is linked to ----------------------------------------------

// Stored beside each slot and written before it, so a power loss between the
// two writes leaves the old content linked at its old revision.
struct LinkRecord {
    static constexpr uint32_t validMagic = 0x4c4b3031;
    uint32_t magic = 0;
    uint32_t revision = 0;     // what the slot holds, or the newest it ever held
    uint32_t fingerprint = 0;  // of that content, 0 once it was replaced
    uint32_t nextRevision = 0;  // being written
    uint32_t nextFingerprint = 0;
};
static_assert(sizeof(LinkRecord) == 20);

struct Link {
    uint32_t revision = 0;  // nothing at or below this is stored again
    bool linked = false;
};

inline Link linkOf(const LinkRecord &record, uint32_t content) {
    if (record.magic != LinkRecord::validMagic) return {};
    if (content && content == record.nextFingerprint) return {record.nextRevision, true};
    return {record.revision, content && content == record.fingerprint};
}

inline LinkRecord announce(const Link &now, uint32_t content, uint32_t revision, uint32_t fingerprint) {
    return {LinkRecord::validMagic, now.revision, now.linked ? content : 0, revision, fingerprint};
}

inline LinkRecord settled(uint32_t revision, uint32_t fingerprint) {
    return {LinkRecord::validMagic, revision, fingerprint, 0, 0};
}

enum class Verdict : uint8_t { NotAsked, Store, Same, Old, Taken };

// `over` is the fingerprint of the content the owner agreed to replace.
inline Verdict decide(const Link &now, uint32_t content, uint32_t revision, uint32_t over) {
    if (now.linked && revision == now.revision) return Verdict::Same;
    if (revision <= now.revision) return Verdict::Old;
    if (content && !now.linked && over != content) return Verdict::Taken;
    return Verdict::Store;
}

// ---- The dashboard's message -----------------------------------------------

enum class Refusal : uint8_t { None, Format, Signature, Pattern, Taken, Storage };

inline const char *refusalName(Refusal why) {
    switch (why) {
        case Refusal::Format: return "format";
        case Refusal::Signature: return "signature";
        case Refusal::Pattern: return "pattern";
        case Refusal::Taken: return "taken";
        case Refusal::Storage: return "storage";
        case Refusal::None: break;
    }
    return "";
}

inline const char *sampleField(JsonObjectConst message) {
    for (const char *field : {"samples", "samples16", "samples16Runs"})
        if (!message[field].isUnbound()) return field;
    return nullptr;
}

// Feeds the exact bytes the dashboard signed to `sink(data, length)`: one line
// per field, no line break inside a field. False when a field is missing. The
// OSSM and the slot are not in the message: they come from this OSSM and from
// the topic.
template <typename Sink>
bool signedText(JsonObjectConst message, const char *mac, unsigned slot, Sink sink) {
    const char *field = sampleField(message);
    const auto id = message["id"].as<JsonString>();
    const auto name = message["name"].as<JsonString>();
    const auto effects = message["effects"].as<JsonString>();
    if (!field || id.isNull() || name.isNull() || effects.isNull() || !message["v"].is<uint32_t>() ||
        !message["rev"].is<uint32_t>() || !message["over"].is<uint32_t>() || !message["periodMs"].is<uint32_t>())
        return false;
    const auto samples = message[field].as<JsonString>();
    if (samples.isNull()) return false;
    const auto line = [&](const char *text, size_t length) {
        sink(text, length);
        sink("\n", size_t{1});
    };
    const auto number = [&](uint32_t value) {
        char text[11];
        line(text, size_t(std::snprintf(text, sizeof(text), "%lu", static_cast<unsigned long>(value))));
    };
    sink("ossm-pattern-", size_t{13});
    number(message["v"].as<uint32_t>());
    line(mac, std::strlen(mac));
    number(slot);
    number(message["rev"].as<uint32_t>());
    line(id.c_str(), id.size());
    number(message["over"].as<uint32_t>());
    line(name.c_str(), name.size());
    number(message["periodMs"].as<uint32_t>());
    line(field, std::strlen(field));
    line(samples.c_str(), samples.size());
    line(effects.c_str(), effects.size());
    return true;
}

// Compares every character whatever the first difference is.
inline bool signatureMatches(JsonObjectConst message, const uint8_t (&expected)[signatureChars / 2]) {
    const auto given = message["sig"].as<JsonString>();
    if (given.isNull() || given.size() != signatureChars) return false;
    static constexpr char digits[] = "0123456789abcdef";
    unsigned difference = 0;
    for (size_t i = 0; i < signatureChars; ++i) {
        const uint8_t byte = expected[i / 2];
        difference |= unsigned(given.c_str()[i]) ^ unsigned(digits[i % 2 ? byte & 15 : byte >> 4]);
    }
    return difference == 0;
}

struct Message {
    uint32_t revision = 0;
    uint32_t over = 0;
    size_t nameLength = 0;
    char name[streaming::maxPatternNameBytes + 1] = {};
    streaming::SavedPattern pattern;
    drawn_pattern::Modifiers effects;
};

// Records of three 16-bit words in lower-case hex, as over Bluetooth.
inline bool readEffects(const char *hex, size_t length, drawn_pattern::Modifiers &out, bool &outOfMemory) {
    constexpr size_t recordChars = 12;
    const size_t count = length / recordChars;
    if (length % recordChars || count > drawn_pattern::Modifiers::capacity) return false;
    if (!out.reserve(count)) {
        outOfMemory = true;
        return false;
    }
    for (size_t i = 0; i < count; ++i) {
        uint16_t words[3]{};
        for (size_t at = 0; at < recordChars; ++at) {
            const char c = hex[i * recordChars + at];
            unsigned digit;
            if (c >= '0' && c <= '9') digit = c - '0';
            else if (c >= 'a' && c <= 'f') digit = c - 'a' + 10;
            else return false;
            words[at / 4] = uint16_t(words[at / 4] << 4 | digit);
        }
        out.entries[i] = drawn_pattern::Modifier::fromV1(words[0], words[1], words[2]);
    }
    out.count = uint16_t(count);
    return out.valid() && drawn_pattern::effectsSpaced(out);
}

// Checks everything a Bluetooth save checks. Call it with an empty `out`.
inline Refusal readMessage(JsonObjectConst message, Message &out, bool &outOfMemory) {
    outOfMemory = false;
    const auto name = message["name"].as<JsonString>();
    const auto effects = message["effects"].as<JsonString>();
    out.revision = message["rev"].as<uint32_t>();
    out.over = message["over"].as<uint32_t>();
    if (message["v"].as<uint32_t>() != 1 || !out.revision || name.isNull() || effects.isNull())
        return Refusal::Format;
    if (!streaming::validPatternName(name.c_str(), name.size()) ||
        !streaming::readPatternSamples(message, out.pattern) ||
        !readEffects(effects.c_str(), effects.size(), out.effects, outOfMemory))
        return Refusal::Pattern;
    out.nameLength = name.size();
    std::memcpy(out.name, name.c_str(), name.size());
    return Refusal::None;
}

// ---- The OSSM's report -----------------------------------------------------

// The last message a slot did not take, so the dashboard does not send the
// same one again and can say why.
struct Refused {
    uint32_t revision = 0;
    Refusal why = Refusal::None;
};

// One entry per slot, in order; an empty slot is an empty object.
inline void writeReport(JsonDocument &out, const streaming::PatternCatalog &catalog,
                        const LinkRecord (&records)[patternSlotCount],
                        const Refused (&refused)[patternSlotCount]) {
    out["v"] = 1;
    const auto slots = out["slots"].to<JsonArray>();
    for (unsigned i = 0; i < patternSlotCount; ++i) {
        const auto entry = slots.add<JsonObject>();
        const auto &slot = catalog.slots[i];
        const Link link = linkOf(records[i], slot.fingerprint);
        if (slot.periodMs) {
            entry["name"] = slot.name;
            entry["periodMs"] = slot.periodMs;
            entry["fp"] = slot.fingerprint;
        }
        if (link.revision) entry["rev"] = link.revision;
        if (link.linked) entry["linked"] = true;
        if (refused[i].why != Refusal::None) {
            entry["refused"]["rev"] = refused[i].revision;
            entry["refused"]["why"] = refusalName(refused[i].why);
        }
    }
}

// ---- When the two talk -----------------------------------------------------

// Messages are taken only in the main menu, where a pattern may be stored, so
// a report goes out only there too. Plain state: the caller holds a lock.
class Exchange {
    enum class Session : uint8_t { Offline, Asking, Open, Closed };
    Session session_ = Session::Offline;
    bool unconfirmed_ = false;  // the broker has not answered what was last sent
    bool quiet_ = false;
    uint8_t lost_ = 0;  // sessions that ended in a row with something unconfirmed
    uint32_t quietAt_ = 0;
    bool due_ = false;
    uint32_t dueAt_ = 0;
    bool menuSeen_ = false;
    uint32_t menuAt_ = 0;

public:
    // Several changes in a row become one report.
    static constexpr uint32_t settleMs = 1500;
    static constexpr uint32_t retryMs = 30000;
    static constexpr uint32_t menuFreshMs = 1000;
    // A broker may end the session of a login that uses a topic it has no rule
    // for. The OSSM's session matters more than its patterns, so after two in a
    // row it leaves these topics alone for a while.
    static constexpr uint8_t lostBeforeQuiet = 2;
    static constexpr uint32_t quietMs = 30 * 60 * 1000;

    // True when the OSSM should subscribe on this new session.
    bool connected(bool ownLogin, uint32_t now) {
        if (quiet_ && now - quietAt_ >= quietMs) quiet_ = false;
        session_ = ownLogin && !quiet_ ? Session::Asking : Session::Closed;
        unconfirmed_ = session_ == Session::Asking;
        return unconfirmed_;
    }
    void subscribed(bool granted, uint32_t now) {
        if (session_ != Session::Asking) return;
        unconfirmed_ = false;
        session_ = granted ? Session::Open : Session::Closed;
        if (granted) reportSoon(now);
    }
    void reportSent() { unconfirmed_ = true; }
    void reportConfirmed() {
        unconfirmed_ = false;
        lost_ = 0;
    }
    void disconnected(uint32_t now) {
        if (unconfirmed_ && ++lost_ >= lostBeforeQuiet) {
            quiet_ = true;
            quietAt_ = now;
            lost_ = lostBeforeQuiet - 1;  // one more try after the pause
        }
        unconfirmed_ = false;
        session_ = Session::Offline;
    }
    bool open() const { return session_ == Session::Open; }

    void menu(uint32_t now) {
        menuSeen_ = true;
        menuAt_ = now;
    }
    bool inMenu(uint32_t now) const { return menuSeen_ && now - menuAt_ < menuFreshMs; }

    // Whether to keep a message that begins to arrive while `busy` says that an
    // earlier one still waits. One that is not kept is gone: the next report
    // makes the dashboard send it again. `room` is asked only when it matters.
    template <typename Room>
    bool takeMessage(bool busy, uint32_t now, Room room) {
        if (!inMenu(now) || busy) reportSoon(now);
        else if (!room()) reportLater(now);
        else return true;
        return false;
    }

    void reportSoon(uint32_t now) { reportAt(now + settleMs); }
    void reportLater(uint32_t now) { reportAt(now + retryMs); }
    bool reportDue(uint32_t now) const { return due_ && open() && int32_t(now - dueAt_) >= 0; }
    bool takeReport(uint32_t now) {
        if (!reportDue(now)) return false;
        due_ = false;
        return true;
    }

private:
    void reportAt(uint32_t at) {
        due_ = true;
        dueAt_ = at;
    }
};

}  // namespace pattern_link
