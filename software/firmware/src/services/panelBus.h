#pragma once

#include <U8g2lib.h>

// How a run of tiles travels to the OLED.
//
// U8g2 sends a run as two short command transactions and then one data
// transaction for every 24 bytes. On the ESP32 each of them is a driver call
// that puts the task to sleep and wakes it again, so a whole row was eight of
// them, and any other task of the same priority could take a turn at each.
//
// This sends the same commands and the same data at the same bus speed in one
// transaction, with a repeated START between the two. The data goes straight
// from U8g2's buffer, without a copy. The Trainer firmware sends its pictures
// the same way (its services/panelBus.cpp).
namespace panelBus {

// Takes over from U8g2's own transfer. Call once, after display.begin() has
// started the I2C driver and sent the panel's setup. From then on the caller
// of anything that sends holds displayMutex, as for every drawing call.
void install(u8x8_t *u8x8);

// How many transfers the panel has taken, and whether it missed the last one.
// The panel sits in the wired remote, on the speed knob's cable: without it
// the knob's pin reads nothing that means anything. The header bar sends a
// row four times a second even when the picture stands still.
uint32_t answers();
bool missing();

}  // namespace panelBus
