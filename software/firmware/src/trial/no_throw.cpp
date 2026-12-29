#if TRIAL_THROW
// Trial: what would throw stops the firmware directly.
#include <cstdlib>
#include <new>
#include <functional>
#include <system_error>
namespace std {
void __throw_bad_alloc() { abort(); }
void __throw_bad_exception() { abort(); }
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
void __throw_bad_function_call() { abort(); }
void __throw_system_error(int) { abort(); }
}
void *operator new(std::size_t size) {
    void *p = malloc(size ? size : 1);
    if (!p) abort();
    return p;
}
void *operator new(std::size_t size, const std::nothrow_t &) noexcept { return malloc(size ? size : 1); }
#endif
