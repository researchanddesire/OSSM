#ifndef OSSM_SERVICES_NEW_VERSION_H
#define OSSM_SERVICES_NEW_VERSION_H

// A new version of the firmware has to show that it runs on this OSSM. Three
// starts that fail bring the version before it back, right after a crash only
// when that one is known to rest by itself (rules in VersionTrial.h,
// docs/firmware-updates.md in the repository's root).
//
// Nothing is written to flash once a version has settled, and nothing after the
// page about one that was sent back. A flash write holds up both cores, so the
// ones before that never fall into a stroke: two come before the home, the rest
// while the machine is not in use.
namespace newVersion {

// At the very beginning of setup(), after restAgain::begin(). Counts this
// start, or goes back to the version before and restarts.
void begin();

// Right before the boot homing run: the version came through its own start.
// This also confirms it to the boot loader.
void reached();

// It works on this OSSM: nothing is counted any more. tick() decides so after
// two minutes, at the next moment the machine is not in use, and after a crash
// only once it has homed. An update loaded by this version shows it as well,
// right before the new program is switched on: from then on it is the one to
// come back to.
void settle();
// Every pass of the button task. Does all the writing after the start.
void tick();

// After a crash of a version that has not settled, the rod stays where it is
// until somebody presses the OSSM's own button (machine.h, menu.restarted). So
// it does when a version comes back. Once that page has been up for ten
// seconds, switching the OSSM off and on homes: the way out for an OSSM whose
// button is broken or missing. A restart by software is none (restAgain.h).
bool rests();
void homed();

// The version that was sent back, to be shown once per start, in three starts
// or until somebody has pressed that page away; nullptr when there is none.
const char *undone();
void undoneShown();
void undoneRead();

}  // namespace newVersion

#endif  // OSSM_SERVICES_NEW_VERSION_H
