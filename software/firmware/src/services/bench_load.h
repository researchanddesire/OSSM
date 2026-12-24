#pragma once

// Bench only, never merged. Loads a release over Wi-Fi with the firmware's own install task and throws it away. Over USB:
//   from             forgets the file's address
//   from <piece>     adds a piece to it: it stands nowhere in here
//   part <bytes>     the largest part from now on, where the firmware loads in parts
//   hold <bytes>     holds that much memory in blocks of 1 KB from now on, as a busier OSSM would. 0 gives it back
//   load             loads the file, as a press on "Click to install" does
// The answer is one line that starts with RAD_BENCH_LOAD.
namespace firmware { struct Decision; }

bool benchLoadCommand(const char *command);

// Called by the install task (utils/update.cpp).
void benchBegin(firmware::Decision &decision);
void benchPassed();
void benchEnd();
// Reports the load. It leaves the scope before the TLS session does, so what MQTT takes on its way back isn't counted.
struct BenchUntilHere { ~BenchUntilHere(); };
