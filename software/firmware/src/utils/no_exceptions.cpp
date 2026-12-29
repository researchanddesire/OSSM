/*
 * What would throw stops the OSSM at once.
 *
 * The firmware is built without C++ exceptions, so nothing can catch one, and ESP-IDF stops with
 * abort() where the C++ library would throw. The library still built the exception and its text
 * first, and brought 12 KB for that. These functions, which its containers call, and the memory
 * for `new` go to abort() straight away. The crash, its reset reason and the way back to the
 * caller in the backtrace stay the same. `new (std::nothrow)` still answers with a null pointer.
 */
#include <cstdlib>
#include <new>

#include "sdkconfig.h"

#ifdef CONFIG_COMPILER_CXX_EXCEPTIONS
#error "With C++ exceptions this file has to go: it would turn every one into a crash."
#endif
// A newer library may throw in other places too (<bits/functexcept.h>). Files and futures of the
// C++ library have throwing functions of their own; nothing here uses them.
#if __GNUC__ != 8 || __GNUC_MINOR__ != 4
#error "The toolchain changed: compare its bits/functexcept.h with this list, then name the new version here."
#endif

namespace std {
void __throw_bad_exception() { abort(); }
void __throw_bad_alloc() { abort(); }
void __throw_bad_cast() { abort(); }
void __throw_bad_typeid() { abort(); }
void __throw_logic_error(const char *) { abort(); }
void __throw_domain_error(const char *) { abort(); }
void __throw_invalid_argument(const char *) { abort(); }
void __throw_length_error(const char *) { abort(); }
void __throw_out_of_range(const char *) { abort(); }
void __throw_out_of_range_fmt(const char *, ...) { abort(); }
void __throw_runtime_error(const char *) { abort(); }
void __throw_range_error(const char *) { abort(); }
void __throw_overflow_error(const char *) { abort(); }
void __throw_underflow_error(const char *) { abort(); }
void __throw_system_error(int) { abort(); }
void __throw_bad_function_call() { abort(); }
}  // namespace std

void *operator new(std::size_t size, const std::nothrow_t &) noexcept {
    return malloc(size != 0 ? size : 1);
}

void *operator new(std::size_t size) {
    void *memory = malloc(size != 0 ? size : 1);
    if (memory == nullptr) abort();
    return memory;
}
