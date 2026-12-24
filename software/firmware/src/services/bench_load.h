#pragma once

// Bench only, never merged. Loads a release over Wi-Fi with the firmware's own install task and throws it away. Over USB:
//   from             forgets the file's address
//   from <piece>     adds a piece to it: it stands nowhere in here
//   part <bytes>     the largest part from now on, where the firmware loads in parts
//   rest <0|1>       without or with the idle task's breaks while a connection opens, where the firmware has them
//   floor <bytes>    the free memory that a load must see before it opens its connection, where the firmware has such a limit
//   keep <bytes>     the free memory that a part must leave, where the firmware loads in parts
//   ps <1|2>         how often the Wi-Fi wakes: at every beacon that announces packets, or as the firmware sets it
//   hold <bytes>     holds that much memory in blocks of 1 KB from now on, as a busier OSSM would. 0 gives it back
//   cut <bytes>      closes the next load's connection after so many bytes
//   drop <bytes> [<seconds>]   leaves the Wi-Fi after so many bytes of the next load, and joins it again after that time.
//                    Without a time it stays away until the next restart
//   write <address> <size>   (hexadecimal) the next load writes the file into the second program slot, if the slot starts
//                    there and the file fits into that size. Name only what has been saved. It never becomes the slot to start
//   load             loads the file, as a press on "Click to install" does
// The answer is one line that starts with RAD_BENCH_LOAD.
namespace firmware { struct Decision; }

bool benchLoadCommand(const char *command);
// Called by the console every 20 ms.
void benchTick();
// Every way into a home ends here (state/machine.h).
void benchHomeRefused();

// Called by the check (utils/update.cpp) once the dashboard has answered: prints the answer, and offers the file if a command has
// named its address and the dashboard has no update. Only in the images that install what they load (BENCH_REAL).
void benchOffer(firmware::Decision &decision);
// Called by the install task (utils/update.cpp).
void benchBegin(firmware::Decision &decision);
void benchPassed();
void benchEnd();
// Reports the load. It leaves the scope before the TLS session does, so what MQTT takes on its way back isn't counted.
struct BenchUntilHere { ~BenchUntilHere(); };
