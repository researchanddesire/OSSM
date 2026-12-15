#ifndef OSSM_SOFTWARE_BOARD_SUPPLY_H
#define OSSM_SOFTWARE_BOARD_SUPPLY_H

// The motor supply as the controller board measures it (rev 2.3: a 1:40
// divider to IO39), read at boot and every few seconds after. Under lowVolts
// the DC supply is most likely unplugged, or a USB-C adapter has not agreed a
// USB-C PD voltage. It only warns (serial and the homing page); nothing is
// refused on it. Boards without the divider always read NAN.
namespace boardSupply {

constexpr float lowVolts = 10.0f;

// Reads now. Called once from initBoard().
void begin();
// Reads again when the last reading is pollMs (5 s) old; true when it read.
// The header task calls it every 100 ms in every state.
bool poll();
// Reads now (about 1 ms) and returns low(). Every error page and test stop
// calls it: a low supply is reported in place of any other error (Alex,
// 2026-12-15), since a supply that cut out makes the HAT go silent and the
// motor current fall, which look like other faults.
bool checkNow();
// "Motor power lost: board reads X V. ..." for an error page or test stop.
const char *powerLostText();
// The last reading in volts, or NAN on a board without the divider.
float volts();
// The last reading was under lowVolts.
bool low();
// Low and not dismissed: the homing page shows the warning.
bool warningShown();
// A button press hides the warning until the supply reads good again.
void dismiss();

}  // namespace boardSupply

#endif  // OSSM_SOFTWARE_BOARD_SUPPLY_H
