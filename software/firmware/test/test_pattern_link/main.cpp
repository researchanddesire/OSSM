#include <unity.h>

#include <functional>
#include <map>
#include <string>
#include <vector>

#include "pattern_link.h"

using namespace pattern_link;
using streaming::PatternCatalog;
using streaming::SavedPattern;
using streaming::SavedPatternLibrary;

namespace {
// One signed message. rad-app holds the same one: apps/web/src/lib/ossm-patterns/
// __tests__/wifiMessage.spec.ts. Change both together.
constexpr char mac[] = "4C:C3:82:10:11:DC";
constexpr unsigned signedSlot = 2;
constexpr char signedMessage[] =
    u8R"({"v":1,"rev":1798000000,"id":"3f2b8c1e-9d4a-4b6f-8e2c-1a2b3c4d5e6f","over":0,)"
    u8R"("name":"Wave “é”","periodMs":1800,"samples":"00081b335a8ee4ffffc4a75d3c3c1603",)"
    u8R"("effects":"006400c800000190019003e8",)"
    u8R"("sig":"a7a0a7ea57f768fea6ecd88158bab193feed620b43b56cb76892c4c046d0c56a"})";
constexpr char signedBytes[] =
    u8"ossm-pattern-1\n4C:C3:82:10:11:DC\n2\n1798000000\n3f2b8c1e-9d4a-4b6f-8e2c-1a2b3c4d5e6f\n0\n"
    u8"Wave “é”\n1800\nsamples\n00081b335a8ee4ffffc4a75d3c3c1603\n006400c800000190019003e8\n";
constexpr uint8_t signature[signatureChars / 2] = {
    0xa7, 0xa0, 0xa7, 0xea, 0x57, 0xf7, 0x68, 0xfe, 0xa6, 0xec, 0xd8, 0x81, 0x58, 0xba, 0xb1, 0x93,
    0xfe, 0xed, 0x62, 0x0b, 0x43, 0xb5, 0x6c, 0xb7, 0x68, 0x92, 0xc4, 0xc0, 0x46, 0xd0, 0xc5, 0x6a};

std::map<std::string, std::vector<uint8_t>> flash;
int writes;
int failAfter;  // writes that still succeed, or -1

size_t readKey(const char *key, void *out, size_t size) {
    const auto it = flash.find(key);
    if (it == flash.end()) return 0;
    if (!out) return it->second.size();
    if (it->second.size() != size) return 0;
    std::memcpy(out, it->second.data(), size);
    return size;
}
bool writeKey(const char *key, const void *data, size_t size) {
    if (failAfter == 0) return false;
    if (failAfter > 0) --failAfter;
    ++writes;
    const auto *bytes = static_cast<const uint8_t *>(data);
    flash[key] = std::vector<uint8_t>(bytes, bytes + size);
    return true;
}
LinkRecord recordOf(unsigned slot) {
    LinkRecord record;
    readKey(("link" + std::to_string(slot)).c_str(), &record, sizeof(record));
    return record;
}
bool writeLink(unsigned slot, const LinkRecord &record) {
    return writeKey(("link" + std::to_string(slot)).c_str(), &record, sizeof(record));
}

SavedPattern curve(uint32_t period) {
    static constexpr char samples[] = "00081b335a8ee4ffffc4a75d3c3c1603";
    SavedPattern value;
    TEST_ASSERT_TRUE(streaming::makeSavedPattern(value, samples, sizeof(samples) - 1, period));
    return value;
}
uint32_t contentOf(unsigned slot) {
    SavedPatternLibrary library;
    TEST_ASSERT_TRUE(library.load(readKey));
    return library.catalog().slots[slot].fingerprint;
}
Link linkNow(unsigned slot) { return linkOf(recordOf(slot), contentOf(slot)); }

bool saveFromPhone(unsigned slot, const char *name, uint32_t period) {
    SavedPatternLibrary library;
    TEST_ASSERT_TRUE(library.load(readKey));
    return library.save(int(slot), name, std::strlen(name), curve(period), writeKey);
}
// What the firmware does with a verified message (saved_pattern.cpp).
Verdict saveFromDashboard(unsigned slot, const char *name, uint32_t period, uint32_t revision,
                          uint32_t over = 0, bool *stored = nullptr) {
    SavedPatternLibrary library;
    TEST_ASSERT_TRUE(library.load(readKey));
    const uint32_t content = library.catalog().slots[slot].fingerprint;
    const Link link = linkOf(recordOf(slot), content);
    const Verdict verdict = decide(link, content, revision, over);
    if (stored) *stored = false;
    if (verdict != Verdict::Store) return verdict;
    uint32_t fingerprint = 0;
    const bool written = library.save(int(slot), name, std::strlen(name), curve(period), writeKey,
                                      drawn_pattern::noModifiers(), [&](uint32_t next) {
                                          fingerprint = next;
                                          return writeLink(slot, announce(link, content, revision, next));
                                      });
    if (written) writeLink(slot, settled(revision, fingerprint));
    if (stored) *stored = written;
    return verdict;
}

JsonDocument parsed(const char *json = signedMessage) {
    JsonDocument document;
    TEST_ASSERT_FALSE(deserializeJson(document, json));
    return document;
}
std::string textOf(const JsonDocument &document, const char *of = mac, unsigned slot = signedSlot) {
    std::string text;
    if (!signedText(document.as<JsonObjectConst>(), of, slot,
                    [&](const char *data, size_t length) { text.append(data, length); }))
        return "";
    return text;
}
Refusal refusalOf(const JsonDocument &document) {
    Message message;
    bool outOfMemory = false;
    return readMessage(document.as<JsonObjectConst>(), message, outOfMemory);
}
}  // namespace

void setUp() {
    flash.clear();
    writes = 0;
    failAfter = -1;
}
void tearDown() {}

void test_topic_names_a_slot_of_this_login_only() {
    const char base[] = "ossm/ossm-3f2b8c1e-9d4a-4b6f-8e2c-1a2b3c4d5e6f";
    const auto slot = [&](const std::string &topic) { return slotOfTopic(topic.data(), topic.size(), base); };
    TEST_ASSERT_EQUAL_INT(0, slot(std::string(base) + "/patterns/0"));
    TEST_ASSERT_EQUAL_INT(3, slot(std::string(base) + "/patterns/3"));
    TEST_ASSERT_EQUAL_INT(-1, slot(std::string(base) + "/patterns/4"));
    TEST_ASSERT_EQUAL_INT(-1, slot(std::string(base) + "/patterns/00"));
    TEST_ASSERT_EQUAL_INT(-1, slot(std::string(base) + "/patterns/"));
    TEST_ASSERT_EQUAL_INT(-1, slot(std::string(base) + "/patterns"));
    TEST_ASSERT_EQUAL_INT(-1, slot(std::string(base) + "/firmware/1"));
    TEST_ASSERT_EQUAL_INT(-1, slot("ossm/ossm-00000000-9d4a-4b6f-8e2c-1a2b3c4d5e6f/patterns/0"));
    TEST_ASSERT_EQUAL_INT(-1, slot(""));
    TEST_ASSERT_EQUAL_INT(-1, slotOfTopic(nullptr, 0, base));
    // The event's topic is not terminated: the length counts.
    const std::string longer = std::string(base) + "/patterns/1trailing";
    TEST_ASSERT_EQUAL_INT(1, slotOfTopic(longer.data(), longer.size() - 8, base));
}

void test_the_signed_bytes_are_the_dashboards() {
    const auto message = parsed();
    TEST_ASSERT_EQUAL_STRING(signedBytes, textOf(message).c_str());
    TEST_ASSERT_TRUE(signatureMatches(message.as<JsonObjectConst>(), signature));
}

void test_every_field_the_ossm_and_the_slot_are_signed() {
    const std::string original = textOf(parsed());
    TEST_ASSERT_TRUE(original != textOf(parsed(), "4C:C3:82:10:11:DD"));
    TEST_ASSERT_TRUE(original != textOf(parsed(), mac, 1));
    const std::vector<std::function<void(JsonDocument &)>> changes = {
        [](JsonDocument &m) { m["v"] = 2; },
        [](JsonDocument &m) { m["rev"] = 1798000001; },
        [](JsonDocument &m) { m["id"] = "3f2b8c1e-9d4a-4b6f-8e2c-1a2b3c4d5e60"; },
        [](JsonDocument &m) { m["over"] = 7; },
        [](JsonDocument &m) { m["name"] = "Wave"; },
        [](JsonDocument &m) { m["periodMs"] = 1801; },
        [](JsonDocument &m) { m["samples"] = "00081b335a8ee4ffffc4a75d3c3c1604"; },
        [](JsonDocument &m) { m["effects"] = ""; },
        [](JsonDocument &m) {
            const std::string samples = m["samples"];
            m.remove("samples");
            m["samples16"] = samples;
        },
    };
    for (const auto &change : changes) {
        auto message = parsed();
        change(message);
        const auto text = textOf(message);
        TEST_ASSERT_FALSE(text.empty());
        TEST_ASSERT_TRUE(original != text);
    }
}

void test_a_message_without_every_field_has_no_signed_bytes() {
    for (const char *field : {"v", "rev", "id", "over", "name", "periodMs", "samples", "effects"}) {
        auto message = parsed();
        message.remove(field);
        TEST_ASSERT_EQUAL_STRING_MESSAGE("", textOf(message).c_str(), field);
        message[field] = nullptr;
        TEST_ASSERT_EQUAL_STRING_MESSAGE("", textOf(message).c_str(), field);
    }
    auto message = parsed();
    message["rev"] = -1;
    TEST_ASSERT_EQUAL_STRING("", textOf(message).c_str());
    message["rev"] = 4294967296;
    TEST_ASSERT_EQUAL_STRING("", textOf(message).c_str());
}

void test_a_signature_is_compared_in_full() {
    auto message = parsed();
    std::string sig = message["sig"];
    for (const size_t at : {size_t{0}, size_t{31}, size_t{63}}) {
        std::string changed = sig;
        changed[at] = changed[at] == '0' ? '1' : '0';
        message["sig"] = changed;
        TEST_ASSERT_FALSE(signatureMatches(message.as<JsonObjectConst>(), signature));
    }
    for (const std::string &bad : {std::string(), sig.substr(1), sig + "0"}) {
        message["sig"] = bad;
        TEST_ASSERT_FALSE(signatureMatches(message.as<JsonObjectConst>(), signature));
    }
    message.remove("sig");
    TEST_ASSERT_FALSE(signatureMatches(message.as<JsonObjectConst>(), signature));
}

void test_a_message_becomes_a_pattern_with_its_effects() {
    const auto document = parsed();
    Message message;
    bool outOfMemory = true;
    TEST_ASSERT_TRUE(Refusal::None == readMessage(document.as<JsonObjectConst>(), message, outOfMemory));
    TEST_ASSERT_FALSE(outOfMemory);
    TEST_ASSERT_EQUAL_UINT32(1798000000, message.revision);
    TEST_ASSERT_EQUAL_UINT32(0, message.over);
    TEST_ASSERT_EQUAL_STRING(u8"Wave “é”", message.name);
    TEST_ASSERT_EQUAL_UINT(13, message.nameLength);
    TEST_ASSERT_EQUAL_UINT32(1800, message.pattern.periodMs);
    TEST_ASSERT_EQUAL_UINT(2, message.effects.count);
    TEST_ASSERT_TRUE(message.effects.entries[0].isVibration());
    TEST_ASSERT_TRUE(message.effects.entries[1].isPause());
    TEST_ASSERT_EQUAL_UINT16(1000, message.effects.entries[1].holdMs);
}

void test_a_message_is_refused_by_the_rules_of_a_bluetooth_save() {
    const std::vector<std::pair<Refusal, std::function<void(JsonDocument &)>>> cases = {
        {Refusal::Format, [](JsonDocument &m) { m["v"] = 2; }},
        {Refusal::Format, [](JsonDocument &m) { m["rev"] = 0; }},
        {Refusal::Format, [](JsonDocument &m) { m.remove("name"); }},
        {Refusal::Format, [](JsonDocument &m) { m.remove("effects"); }},
        {Refusal::Pattern, [](JsonDocument &m) { m["name"] = "This name is longer than 24"; }},
        {Refusal::Pattern, [](JsonDocument &m) { m["name"] = "two\nlines"; }},
        {Refusal::Pattern, [](JsonDocument &m) { m["periodMs"] = 0; }},
        {Refusal::Pattern, [](JsonDocument &m) { m["samples"] = "0008"; }},
        {Refusal::Pattern, [](JsonDocument &m) { m["samples16"] = "0008"; }},
        // Cut short, not hex, out of order, closer together than 1 %.
        {Refusal::Pattern, [](JsonDocument &m) { m["effects"] = "006400c80000019"; }},
        {Refusal::Pattern, [](JsonDocument &m) { m["effects"] = "006400C80000"; }},
        {Refusal::Pattern, [](JsonDocument &m) { m["effects"] = "0190019003e8006400c80000"; }},
        {Refusal::Pattern, [](JsonDocument &m) { m["effects"] = "006400640001006500650001"; }},
    };
    for (size_t i = 0; i < cases.size(); ++i) {
        auto message = parsed();
        cases[i].second(message);
        TEST_ASSERT_EQUAL_INT_MESSAGE(int(cases[i].first), int(refusalOf(message)), std::to_string(i).c_str());
    }
}

void test_the_largest_message_fits() {
    JsonDocument message;
    message["v"] = 1;
    message["rev"] = UINT32_MAX;
    message["id"] = "3f2b8c1e-9d4a-4b6f-8e2c-1a2b3c4d5e6f";
    message["over"] = UINT32_MAX;
    message["name"] = std::string(streaming::maxPatternNameBytes, '"');
    message["periodMs"] = 60000;
    message["samples16Runs"] = std::string(2 * drawn_pattern::maxSamples, 'f');
    // One effect in every hundredth is the most the spacing rule lets through.
    std::string effects;
    char record[13];
    for (unsigned at = 0; at < 1000; at += 10) {
        std::snprintf(record, sizeof(record), "%04x%04xea60", at, at);
        effects += record;
    }
    message["effects"] = effects;
    message["sig"] = std::string(signatureChars, 'f');
    TEST_ASSERT_LESS_OR_EQUAL_UINT(maxMessageBytes, measureJson(message));
    drawn_pattern::Modifiers read;
    bool outOfMemory = false;
    TEST_ASSERT_TRUE(readEffects(effects.data(), effects.size(), read, outOfMemory));
    TEST_ASSERT_EQUAL_UINT(100, read.count);
}

void test_a_slot_is_linked_until_the_phone_saves_something_else() {
    TEST_ASSERT_TRUE(Verdict::Store == saveFromDashboard(1, "Wave", 1800, 100));
    TEST_ASSERT_TRUE(linkNow(1).linked);
    TEST_ASSERT_EQUAL_UINT32(100, linkNow(1).revision);
    TEST_ASSERT_TRUE(Verdict::Store == saveFromDashboard(1, "Wave", 2000, 101));
    TEST_ASSERT_EQUAL_UINT32(101, linkNow(1).revision);
    // The phone saves the very same pattern: nothing changed.
    TEST_ASSERT_TRUE(saveFromPhone(1, "Wave", 2000));
    TEST_ASSERT_TRUE(linkNow(1).linked);
    TEST_ASSERT_TRUE(saveFromPhone(1, "Mine", 2000));
    TEST_ASSERT_FALSE(linkNow(1).linked);
    TEST_ASSERT_EQUAL_UINT32(101, linkNow(1).revision);
    // The earlier dashboard version, saved from the phone, is the phone's too.
    TEST_ASSERT_TRUE(saveFromPhone(1, "Wave", 1800));
    TEST_ASSERT_FALSE(linkNow(1).linked);
    TEST_ASSERT_FALSE(linkNow(0).linked);
}

void test_a_pattern_from_the_phone_is_replaced_only_with_the_owners_word() {
    TEST_ASSERT_TRUE(saveFromPhone(0, "Mine", 1800));
    const uint32_t mine = contentOf(0);
    TEST_ASSERT_TRUE(Verdict::Taken == saveFromDashboard(0, "Wave", 2000, 100));
    TEST_ASSERT_TRUE(Verdict::Taken == saveFromDashboard(0, "Wave", 2000, 100, mine + 1));
    TEST_ASSERT_EQUAL_UINT32(mine, contentOf(0));
    // The word was for this pattern: another one saved since is safe.
    TEST_ASSERT_TRUE(saveFromPhone(0, "Newer", 1800));
    TEST_ASSERT_TRUE(Verdict::Taken == saveFromDashboard(0, "Wave", 2000, 100, mine));
    TEST_ASSERT_TRUE(Verdict::Store == saveFromDashboard(0, "Wave", 2000, 100, contentOf(0)));
    TEST_ASSERT_TRUE(linkNow(0).linked);
}

void test_old_copies_do_not_come_back() {
    TEST_ASSERT_TRUE(Verdict::Store == saveFromDashboard(2, "Wave", 1800, 100));
    TEST_ASSERT_TRUE(Verdict::Store == saveFromDashboard(2, "Wave", 2000, 105));
    const uint32_t newest = contentOf(2);
    const int before = writes;
    TEST_ASSERT_TRUE(Verdict::Old == saveFromDashboard(2, "Wave", 1800, 100));
    TEST_ASSERT_TRUE(Verdict::Old == saveFromDashboard(2, "Wave", 1800, 104));
    TEST_ASSERT_TRUE(Verdict::Same == saveFromDashboard(2, "Wave", 2000, 105));
    TEST_ASSERT_EQUAL_INT(before, writes);
    TEST_ASSERT_EQUAL_UINT32(newest, contentOf(2));
    // Not after the phone replaced it either, not even with its word.
    TEST_ASSERT_TRUE(saveFromPhone(2, "Mine", 1500));
    TEST_ASSERT_TRUE(Verdict::Old == saveFromDashboard(2, "Wave", 2000, 105, contentOf(2)));
    TEST_ASSERT_TRUE(Verdict::Store == saveFromDashboard(2, "Wave", 2000, 106, contentOf(2)));
}

void test_a_power_loss_at_any_write_keeps_a_slot_that_can_be_updated() {
    TEST_ASSERT_TRUE(Verdict::Store == saveFromDashboard(1, "Wave", 1800, 100));
    const uint32_t old = contentOf(1);
    const auto start = flash;

    // Before the link record: nothing happened.
    bool stored = true;
    failAfter = 0;
    saveFromDashboard(1, "Wave", 2000, 101, 0, &stored);
    TEST_ASSERT_FALSE(stored);
    TEST_ASSERT_TRUE(flash == start);

    // Between the record and the slot: still linked at the old revision, and
    // the same revision may come again.
    failAfter = 1;
    saveFromDashboard(1, "Wave", 2000, 101, 0, &stored);
    TEST_ASSERT_FALSE(stored);
    TEST_ASSERT_EQUAL_UINT32(old, contentOf(1));
    TEST_ASSERT_TRUE(linkNow(1).linked);
    TEST_ASSERT_EQUAL_UINT32(100, linkNow(1).revision);
    const auto between = flash;
    failAfter = -1;
    TEST_ASSERT_TRUE(Verdict::Store == saveFromDashboard(1, "Wave", 2000, 101, 0, &stored));
    TEST_ASSERT_TRUE(stored);
    TEST_ASSERT_EQUAL_UINT32(101, linkNow(1).revision);

    // Between the slot and the settled record: linked at the new revision.
    flash = start;
    failAfter = 2;
    saveFromDashboard(1, "Wave", 2000, 101, 0, &stored);
    TEST_ASSERT_TRUE(stored);
    TEST_ASSERT_TRUE(linkNow(1).linked);
    TEST_ASSERT_EQUAL_UINT32(101, linkNow(1).revision);

    // A phone that saves in the first gap keeps its pattern.
    failAfter = -1;
    flash = between;
    TEST_ASSERT_TRUE(saveFromPhone(1, "Mine", 1500));
    TEST_ASSERT_TRUE(Verdict::Taken == saveFromDashboard(1, "Wave", 2000, 101));
}

void test_a_power_loss_while_replacing_a_phone_pattern_keeps_the_owners_word() {
    TEST_ASSERT_TRUE(saveFromPhone(3, "Mine", 1500));
    const uint32_t mine = contentOf(3);
    failAfter = 1;
    bool stored = true;
    TEST_ASSERT_TRUE(Verdict::Store == saveFromDashboard(3, "Wave", 1800, 100, mine, &stored));
    TEST_ASSERT_FALSE(stored);
    failAfter = -1;
    TEST_ASSERT_FALSE(linkNow(3).linked);
    TEST_ASSERT_TRUE(Verdict::Store == saveFromDashboard(3, "Wave", 1800, 100, mine, &stored));
    TEST_ASSERT_TRUE(stored);
    TEST_ASSERT_TRUE(linkNow(3).linked);
}

void test_the_first_pattern_from_the_dashboard_is_the_selected_one() {
    TEST_ASSERT_TRUE(Verdict::Store == saveFromDashboard(3, "Wave", 1800, 100));
    SavedPatternLibrary library;
    TEST_ASSERT_TRUE(library.load(readKey));
    TEST_ASSERT_TRUE(library.any());
    TEST_ASSERT_EQUAL_UINT8(3, library.catalog().selected);
    TEST_ASSERT_TRUE(Verdict::Store == saveFromDashboard(0, "Other", 1800, 101));
    TEST_ASSERT_TRUE(library.load(readKey));
    TEST_ASSERT_EQUAL_UINT8(3, library.catalog().selected);
}

void test_a_fingerprint_names_the_content_not_the_way_it_is_stored() {
    TEST_ASSERT_TRUE(saveFromPhone(0, "Wave", 1800));  // whole-library record
    const uint32_t plain = contentOf(0);
    TEST_ASSERT_TRUE(plain != 0);
    TEST_ASSERT_EQUAL_UINT32(0, contentOf(1));

    // Effects in another slot move new saves to records of their own.
    drawn_pattern::Modifiers effects;
    TEST_ASSERT_TRUE(effects.reserve(1));
    effects.entries[0] = drawn_pattern::Modifier(100, 200, 0);
    effects.count = 1;
    SavedPatternLibrary library;
    TEST_ASSERT_TRUE(library.load(readKey));
    TEST_ASSERT_TRUE(library.save(1, "Wave", 4, curve(1800), writeKey, effects));
    TEST_ASSERT_EQUAL_UINT32(library.catalog().slots[1].fingerprint, contentOf(1));
    TEST_ASSERT_TRUE(contentOf(1) != plain);
    TEST_ASSERT_EQUAL_UINT32(plain, contentOf(0));
    TEST_ASSERT_TRUE(saveFromPhone(2, "Wave", 1800));
    TEST_ASSERT_EQUAL_UINT(1, flash.count("slot4_2"));
    TEST_ASSERT_EQUAL_UINT32(plain, contentOf(2));

    TEST_ASSERT_TRUE(saveFromPhone(2, "Wave2", 1800));
    TEST_ASSERT_TRUE(contentOf(2) != plain);
    TEST_ASSERT_TRUE(saveFromPhone(2, "Wave", 1801));
    TEST_ASSERT_TRUE(contentOf(2) != plain);
    TEST_ASSERT_TRUE(saveFromPhone(2, "Wave", 1800));
    TEST_ASSERT_EQUAL_UINT32(plain, contentOf(2));

    // A damaged slot is empty.
    flash["slot4_2"].back() ^= 0xff;
    flash["slot4_2"][0] ^= 0xff;
    TEST_ASSERT_EQUAL_UINT32(0, contentOf(2));
}

void test_the_report_lists_every_slot_and_fits_one_packet() {
    TEST_ASSERT_TRUE(saveFromPhone(0, "Mine", 1500));
    TEST_ASSERT_TRUE(Verdict::Store == saveFromDashboard(2, "Wave", 1800, 100));
    SavedPatternLibrary library;
    TEST_ASSERT_TRUE(library.load(readKey));
    const LinkRecord records[patternSlotCount] = {recordOf(0), recordOf(1), recordOf(2), recordOf(3)};
    Refused refused[patternSlotCount]{};
    refused[0] = {101, Refusal::Taken};
    JsonDocument report;
    writeReport(report, library.catalog(), records, refused);
    std::string json;
    serializeJson(report, json);
    const std::string expected =
        "{\"v\":1,\"slots\":[{\"name\":\"Mine\",\"periodMs\":1500,\"fp\":" + std::to_string(contentOf(0)) +
        ",\"refused\":{\"rev\":101,\"why\":\"taken\"}},{},{\"name\":\"Wave\",\"periodMs\":1800,\"fp\":" +
        std::to_string(contentOf(2)) + ",\"rev\":100,\"linked\":true},{}]}";
    TEST_ASSERT_EQUAL_STRING(expected.c_str(), json.c_str());

    PatternCatalog full;
    LinkRecord links[patternSlotCount];
    for (unsigned i = 0; i < patternSlotCount; ++i) {
        std::memset(full.slots[i].name, '"', streaming::maxPatternNameBytes);
        full.slots[i].periodMs = 60000;
        full.slots[i].fingerprint = UINT32_MAX;
        links[i] = settled(UINT32_MAX, UINT32_MAX);
        refused[i] = {UINT32_MAX, Refusal::Signature};
    }
    JsonDocument largest;
    writeReport(largest, full, links, refused);
    TEST_ASSERT_LESS_THAN_UINT(900, measureJson(largest));
}

void test_the_ossm_reports_once_after_it_may_receive() {
    Exchange exchange;
    TEST_ASSERT_FALSE(exchange.connected(false, 0));  // the shared login
    exchange.subscribed(true, 0);
    TEST_ASSERT_FALSE(exchange.open());
    exchange.reportSoon(0);
    TEST_ASSERT_FALSE(exchange.reportDue(60000));

    TEST_ASSERT_TRUE(exchange.connected(true, 1000));
    TEST_ASSERT_FALSE(exchange.reportDue(60000));
    exchange.subscribed(true, 1100);
    TEST_ASSERT_TRUE(exchange.open());
    TEST_ASSERT_FALSE(exchange.reportDue(1100 + Exchange::settleMs - 1));
    TEST_ASSERT_TRUE(exchange.reportDue(1100 + Exchange::settleMs));
    TEST_ASSERT_TRUE(exchange.takeReport(1100 + Exchange::settleMs));
    TEST_ASSERT_FALSE(exchange.takeReport(60000));

    // Several changes in a row are one report.
    exchange.reportSoon(70000);
    exchange.reportSoon(71000);
    TEST_ASSERT_FALSE(exchange.takeReport(70000 + Exchange::settleMs));
    TEST_ASSERT_TRUE(exchange.takeReport(71000 + Exchange::settleMs));
    TEST_ASSERT_FALSE(exchange.takeReport(80000));

    // A change without a session waits for the next one.
    exchange.disconnected(90000);
    exchange.reportSoon(90000);
    TEST_ASSERT_FALSE(exchange.reportDue(100000));
    TEST_ASSERT_TRUE(exchange.connected(true, 100000));
    exchange.subscribed(true, 100000);
    TEST_ASSERT_TRUE(exchange.takeReport(100000 + Exchange::settleMs));
}

void test_the_clock_may_wrap() {
    Exchange exchange;
    const uint32_t now = UINT32_MAX - 100;
    TEST_ASSERT_TRUE(exchange.connected(true, now));
    exchange.subscribed(true, now);
    TEST_ASSERT_FALSE(exchange.reportDue(now + 200));
    TEST_ASSERT_TRUE(exchange.reportDue(now + Exchange::settleMs));
    TEST_ASSERT_FALSE(exchange.inMenu(now));
    exchange.menu(now);
    TEST_ASSERT_TRUE(exchange.inMenu(now + Exchange::menuFreshMs - 1));
    TEST_ASSERT_FALSE(exchange.inMenu(now + Exchange::menuFreshMs));
}

void test_a_message_that_cannot_be_kept_is_asked_for_again() {
    const auto fits = [] { return roomForWork(minFree, minLargestBlock); };
    const auto tooLittle = [] { return roomForWork(minFree - 1, minFree - 1); };
    const auto inPieces = [] { return roomForWork(2 * minFree, minLargestBlock - 1); };
    const auto notAsked = [] {
        TEST_FAIL_MESSAGE("the memory is looked at only when the message could be kept");
        return true;
    };
    Exchange exchange;
    exchange.connected(true, 0);
    exchange.subscribed(true, 0);
    TEST_ASSERT_TRUE(exchange.takeReport(Exchange::settleMs));

    // In the menu and with room it is kept, and nothing is asked.
    exchange.menu(10000);
    TEST_ASSERT_TRUE(exchange.takeMessage(false, 10000, fits));
    TEST_ASSERT_FALSE(exchange.reportDue(10000 + 2 * Exchange::retryMs));

    // Without room the OSSM waits a while before it asks.
    for (const bool pieces : {false, true}) {
        TEST_ASSERT_FALSE(pieces ? exchange.takeMessage(false, 10000, inPieces)
                                 : exchange.takeMessage(false, 10000, tooLittle));
        TEST_ASSERT_FALSE(exchange.takeReport(10000 + Exchange::retryMs - 1));
        TEST_ASSERT_TRUE(exchange.takeReport(10000 + Exchange::retryMs));
    }

    // While another one waits, or while a mode plays, it asks right after.
    TEST_ASSERT_FALSE(exchange.takeMessage(true, 10000, notAsked));
    TEST_ASSERT_TRUE(exchange.takeReport(10000 + Exchange::settleMs));
    TEST_ASSERT_FALSE(exchange.takeMessage(false, 10000 + Exchange::menuFreshMs, notAsked));
    TEST_ASSERT_TRUE(exchange.takeReport(10000 + Exchange::menuFreshMs + Exchange::settleMs));
}

void test_a_broker_without_the_rule_keeps_its_session() {
    Exchange exchange;
    TEST_ASSERT_TRUE(exchange.connected(true, 0));
    exchange.subscribed(false, 10);
    TEST_ASSERT_FALSE(exchange.open());
    exchange.reportSoon(10);
    TEST_ASSERT_FALSE(exchange.reportDue(60000));

    // One that ends the session instead is left alone after two in a row,
    // whether it was the subscription or the report.
    for (const bool subscribes : {false, true}) {
        Exchange strict;
        uint32_t now = 0;
        for (unsigned i = 0; i < Exchange::lostBeforeQuiet; ++i, now += 10000) {
            TEST_ASSERT_TRUE(strict.connected(true, now));
            if (subscribes) {
                strict.subscribed(true, now);
                strict.reportSent();
            }
            strict.disconnected(now);
        }
        TEST_ASSERT_FALSE(strict.connected(true, now));
        strict.disconnected(now);
        TEST_ASSERT_FALSE(strict.connected(true, now + Exchange::quietMs / 2));
        strict.disconnected(now);
        now += Exchange::quietMs;
        TEST_ASSERT_TRUE(strict.connected(true, now));
        strict.disconnected(now);
        TEST_ASSERT_FALSE(strict.connected(true, now + 10000));
    }

    // Sessions that end later, or after an answer, do not count.
    Exchange healthy;
    for (uint32_t now = 0; now < 100000; now += 10000) {
        TEST_ASSERT_TRUE(healthy.connected(true, now));
        healthy.subscribed(true, now);
        healthy.reportSent();
        if (now % 20000) healthy.reportConfirmed();
        healthy.disconnected(now);
        if (!(now % 20000)) {
            TEST_ASSERT_TRUE(healthy.connected(true, now));
            healthy.subscribed(true, now);
            healthy.reportSent();
            healthy.reportConfirmed();
            healthy.disconnected(now);
        }
    }
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_topic_names_a_slot_of_this_login_only);
    RUN_TEST(test_the_signed_bytes_are_the_dashboards);
    RUN_TEST(test_every_field_the_ossm_and_the_slot_are_signed);
    RUN_TEST(test_a_message_without_every_field_has_no_signed_bytes);
    RUN_TEST(test_a_signature_is_compared_in_full);
    RUN_TEST(test_a_message_becomes_a_pattern_with_its_effects);
    RUN_TEST(test_a_message_is_refused_by_the_rules_of_a_bluetooth_save);
    RUN_TEST(test_the_largest_message_fits);
    RUN_TEST(test_a_slot_is_linked_until_the_phone_saves_something_else);
    RUN_TEST(test_a_pattern_from_the_phone_is_replaced_only_with_the_owners_word);
    RUN_TEST(test_old_copies_do_not_come_back);
    RUN_TEST(test_a_power_loss_at_any_write_keeps_a_slot_that_can_be_updated);
    RUN_TEST(test_a_power_loss_while_replacing_a_phone_pattern_keeps_the_owners_word);
    RUN_TEST(test_the_first_pattern_from_the_dashboard_is_the_selected_one);
    RUN_TEST(test_a_fingerprint_names_the_content_not_the_way_it_is_stored);
    RUN_TEST(test_the_report_lists_every_slot_and_fits_one_packet);
    RUN_TEST(test_the_ossm_reports_once_after_it_may_receive);
    RUN_TEST(test_the_clock_may_wrap);
    RUN_TEST(test_a_message_that_cannot_be_kept_is_asked_for_again);
    RUN_TEST(test_a_broker_without_the_rule_keeps_its_session);
    return UNITY_END();
}
