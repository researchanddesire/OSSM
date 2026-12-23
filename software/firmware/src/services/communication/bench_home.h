#pragma once

// Bench only, never merged. What a homing seek leaves to the other tasks of
// core 0: how much the core is idle meanwhile, how long the homing task runs,
// and how long the idle task and the Bluetooth host go without a turn.
void benchHomeBegan();          // the seek begins (homing task)
void benchHomeSeen();           // it is over; prints nothing
void benchHomeShow(int pass);   // prints it, once the carriage has left the stop
