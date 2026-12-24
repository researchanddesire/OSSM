#pragma once

#include "saved_pattern_library.h"

namespace pattern_link {
struct LinkRecord;
}

namespace streaming {

void loadSavedPattern();
bool getSavedPattern(SavedPattern &out, int slot = selectedPatternSlot, drawn_pattern::Modifiers *effects = nullptr);
bool hasSavedPattern();
PatternCatalog getPatternCatalog();
// The four slots, and what the dashboard last put in each, read together.
PatternCatalog getPatternLinks(pattern_link::LinkRecord (&links)[patternSlotCount]);

struct DashboardSave;
struct SavePattern {
    const SavedPattern &value;
    bool &written;
    int slot = selectedPatternSlot;
    const char *name = nullptr;
    size_t nameLength = 0;
    const drawn_pattern::Modifiers &modifiers = drawn_pattern::noModifiers();
    // Set for a pattern the dashboard sent over Wi-Fi: it is stored only if the
    // rules of pattern_link.h allow it.
    DashboardSave *dashboard = nullptr;
};
struct SelectPattern {
    int slot;
    bool &written;
};
void storePatternInMenu(const SavePattern &event);
void selectPatternInMenu(const SelectPattern &event);
void toggleWiredPattern();

}  // namespace streaming
