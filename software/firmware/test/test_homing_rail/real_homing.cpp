#include "board.h"

#include "../../src/ossm/homing/homing.cpp"

void rail::forgetWeakStops() { homing::weakStops = false; }
