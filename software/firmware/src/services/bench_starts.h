#pragma once

// Bench only, never merged. Crashes on purpose, and what the OSSM keeps about them. Over USB:
//   crash abort | crash watchdog   ends this program here and now, the second one with the interrupts off
//   early <n>   the next <n> starts of the other program end right before their first point. This one's never do
//   note        what the settings hold about a version on trial, the state, the homes this start wanted, and how long the writes took
//   wipe        takes both out of the settings again
// The answers are lines that start with RAD_BENCH_.
#include <esp_ota_ops.h>

#include <cstdint>

bool benchStartsCommand(const char *command);
void benchEarly();                              // main.cpp, right before the first point
void benchHomeAsked();                          // every way into a home ends in benchHomeRefused(), which calls this
void benchStored(std::uint32_t us);             // newVersion.cpp, after each write of the note
bool benchSwitch(const esp_partition_t *other); // newVersion.cpp: checks the other program and switches it on
