// Bench only: prints a long list of texts through every way printf and scanf are reached, so that
// the logs of two builds can be compared byte by byte. Takes the place of setup() and loop().
#pragma GCC diagnostic ignored "-Wformat"
#pragma GCC diagnostic ignored "-Wformat-truncation"
#pragma GCC diagnostic ignored "-Wformat-overflow"
#pragma GCC diagnostic ignored "-Wformat-extra-args"
#pragma GCC diagnostic ignored "-Wformat-zero-length"
#pragma GCC diagnostic ignored "-Wnonnull"
#include <Arduino.h>
#include <Preferences.h>
#include <esp_rom_sys.h>
#include <esp_heap_caps.h>
#include <esp_system.h>
#include <esp_vfs.h>
#include <errno.h>
#include <float.h>
#include <limits.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <wchar.h>
#include <algorithm>
#include <functional>
#include <map>
#include <new>
#include <string>
#include <vector>
#include "ossm/state_json.hpp"

extern "C" void ets_write_char_uart(char c);
static void put(char c) { ets_write_char_uart(c); }
static void puts_(const char *s) { while (*s) put(*s++); }
static void num(long v) { char t[12]; int n = 0; bool neg = v < 0; unsigned long u = neg ? 0ul - v : v; do t[n++] = '0' + u % 10; while (u /= 10); if (neg) put('-'); while (n) put(t[--n]); }
static void hex(uint32_t v) { for (int i = 28; i >= 0; i -= 4) put("0123456789abcdef"[(v >> i) & 15]); }
static void shown(const char *s, size_t n) {
    for (size_t i = 0; i < n; ++i) {
        const uint8_t c = s[i];
        if (c == '\\' || c < 32 || c > 126) { put('\\'); put("0123456789abcdef"[c >> 4]); put("0123456789abcdef"[c & 15]); } else put(c);
    }
}
static uint32_t crc = 0;
static uint32_t crcTable[256];
static void makeCrc() { for (uint32_t i = 0; i < 256; ++i) { uint32_t c = i; for (int k = 0; k < 8; ++k) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1))); crcTable[i] = c; } }
static void mix(const void *data, size_t n) { const uint8_t *p = static_cast<const uint8_t *>(data); while (n--) crc = crcTable[(crc ^ *p++) & 255] ^ (crc >> 8); }
static void mix(int v) { mix(&v, sizeof v); }
static uint32_t calls = 0;

static char big[1200];
// One format with one set of values, through buffers of several sizes. The whole buffer counts,
// also what lies behind the text. quick: two sizes only.
static bool quick = false;
static void vtry(const char *format, va_list ap) {
    static const size_t sizes[] = {0, 1, 10, sizeof big};
    int n = 0;
    for (size_t size : sizes) {
        if (quick && size < 10) continue;
        va_list cp; va_copy(cp, ap);
        memset(big, 0x5A, size < 64 ? 64 : quick ? 200 : sizeof big); errno = 0;
        n = vsnprintf(size ? big : nullptr, size, format, cp);
        va_end(cp);
        mix(n); mix(errno); mix(big, size < 64 ? 64 : (n >= 0 && n < 1100 ? n + 16 : quick ? 200 : sizeof big)); ++calls;
    }
    if (!quick && n > 0 && n < 1100) {  // exactly too short, and exactly fitting
        for (int extra = 0; extra < 2; ++extra) {
            va_list cp; va_copy(cp, ap); static char tight[1200]; memset(tight, 0x5A, n + 4);
            mix(vsnprintf(tight, n + extra, format, cp)); mix(tight, n + 4); va_end(cp); ++calls;
        }
    }
}
static void line(const char *format, bool text = true) { puts_("F "); shown(format, strlen(format)); puts_(" = "); hex(crc); if (text) { puts_(" ["); shown(big, strnlen(big, 300)); put(']'); } put('\n'); }
static void many(const char *format, ...) { va_list ap; va_start(ap, format); vtry(format, ap); va_end(ap); }
static void T(const char *format, ...) { crc = 0; va_list ap; va_start(ap, format); vtry(format, ap); va_end(ap); line(format); }

static const long long integers[] = {0, 1, -1, 7, 42, -99, 127, 128, 255, 256, -32768, 65535, 1000000, INT_MAX, INT_MIN,
                                     UINT_MAX, LLONG_MAX, LLONG_MIN, 1234567890123LL, -9876543210LL};
static const double reals[] = {0.0, -0.0, 1.0, -1.5, 0.1, 3.14159265358979, 9.995, 99.9999, 999999.5, 1e-5, 123456.789, 1e15, 1e16, 1e17,
                               1e22, 1e-300, 1.7e308, 5e-324, DBL_EPSILON, 0.5, 2.5, -0.05, 1234567.5, 100, NAN, -NAN, INFINITY, -INFINITY};
static const char *const words[] = {"", "a", "OSSM", "a longer text that is cut", "\xc3\xbc\xc3\xa9 100%", "0123456789012345678901234567890123456789"};
static const char *const lengths[] = {"", "hh", "h", "l", "ll", "z", "j", "t"};
static uint32_t seed = 12345;
static uint32_t rnd(uint32_t n) { seed = seed * 1664525u + 1013904223u; return (seed >> 8) % n; }

static char *flagsOf(char *p, int bits) { for (int i = 0; i < 6; ++i) if (bits >> i & 1) *p++ = "-+ #0'"[i]; return p; }

static void table() {
    quick = true;
    static const char *const widths[] = {"", "1", "5", "24", "*"};
    static const char *const precisions[] = {"", ".", ".0", ".1", ".3", ".10", ".25", ".*"};
    int lines = 0;
    for (int bits = 0; bits < 64; ++bits) for (const char *w : widths) for (const char *q : precisions) {
        const bool ws = *w == '*', qs = q[0] && q[1] == '*';
        char f[40]; f[0] = '%'; char *const body = stpcpy(stpcpy(flagsOf(f + 1, bits), w), q);
#define GO(...) do { for (int sign = ws ? -1 : 1; sign < 2; sign += 2) { if (ws && qs) { many(f, sign * 17, 4, __VA_ARGS__); many(f, sign * 17, -1, __VA_ARGS__); } \
        else if (ws) many(f, sign * 17, __VA_ARGS__); else if (qs) many(f, 6, __VA_ARGS__); else many(f, __VA_ARGS__); } } while (0)
        crc = 0;
        for (int l = 0; l < 8; ++l) for (const char *c = "diuxXo"; *c; ++c) {
            if ((bits & 32) && (l > 4 || *c > 'u')) continue;
            char *p = stpcpy(body, lengths[l]); *p++ = *c; strcpy(p, "|%s");
            for (int k = lines % 3; k < 20; k += 3) { if (l == 4 || l == 6) GO(integers[k], "end"); else GO(static_cast<int>(integers[k]), "end"); }
        }
        line(f); crc = 0;
        for (const char *c = "eEfFgGaA"; *c; ++c) {
            char *p = body; *p++ = *c; strcpy(p, "|%d");
            for (double v : reals) GO(v, 77);
        }
        line(f); crc = 0;
        for (const char *c = "scp"; *c; ++c) {
            char *p = body; *p++ = *c; strcpy(p, "|%d");
            if (*c == 's') for (const char *v : words) GO(v, 77); else GO(65, 77);
        }
        line(f);
        if (++lines % 8 == 0) vTaskDelay(1);
#undef GO
    }
    quick = false;
    puts_("COMPARE table calls "); num(calls); put('\n');
}

static void random_() {
    static const char *const ints[] = {"d", "u", "x", "05d", "-7i", "+d", "o", "X", "hd", "c", "#x", "'d"};
    static const char *const longs[] = {"lld", "llu", "llx", "-20lld", "020lld", "jd", "#llo"};
    static const char *const doubles[] = {"f", "g", "e", ".3f", "10.2f", "-12.4e", "a", "'.2f", "+.0f"};
    static const char *const texts[] = {"s", ".2s", "10s", "-10s", "p"};
    for (int i = 0; i < 4000; ++i) {  // numbered arguments: the tables
        char f[160]; char *p = f;
        for (uint32_t n = 4 + rnd(5), k = 0; k < n; ++k) {
            const uint32_t arg = k < 4 ? (k + i) % 4 : rnd(4);
            *p++ = '%'; *p++ = static_cast<char>('1' + arg); *p++ = '$';
            static const char *const n0[] = {"d", "u", "x", "o", "X", "hd", "c", ".4d"}, *const n1[] = {"lld", "llu", "llx", "jd", ".15lld"}, *const n2[] = {"f", "g", "e", ".3f", ".0f", "a"}, *const n3[] = {"s", ".2s", "p"};
            p = stpcpy(p, arg == 0 ? n0[rnd(8)] : arg == 1 ? n1[rnd(5)] : arg == 2 ? n2[rnd(6)] : n3[rnd(3)]);
            *p++ = ' ';
        }
        *p = 0; crc = 0;
        many(f, static_cast<int>(integers[rnd(20)]), integers[rnd(20)], reals[rnd(28)], words[rnd(6)], 12, 3);
        line(f);
        if (i % 200 == 0) vTaskDelay(1);
    }
    for (int i = 0; i < 4000; ++i) {  // several in a row, not numbered
        char f[160]; char *p = f;
        p = stpcpy(p, "t%"); p = stpcpy(p, ints[rnd(12)]); p = stpcpy(p, ",%"); p = stpcpy(p, longs[rnd(7)]); p = stpcpy(p, "%%%");
        p = stpcpy(p, doubles[rnd(9)]); p = stpcpy(p, " %"); p = stpcpy(p, texts[rnd(5)]); p = stpcpy(p, " %.*s\n"); crc = 0;
        many(f, static_cast<int>(integers[rnd(20)]), integers[rnd(20)], reals[rnd(28)], words[rnd(6)], static_cast<int>(rnd(9)) - 1, "last text");
        line(f);
        if (i % 200 == 0) vTaskDelay(1);
    }
}

static void odd() {
    // Counts, wide characters, unknown letters and a format that ends too soon.
    signed char hh = 1; short h = 1; int d = 1; long l = 1; long long ll = 1; size_t z = 1; intmax_t j = 1; ptrdiff_t t = 1;
    const int n = snprintf(big, sizeof big, "12345%hhn678%hn9%n0%ln12%lln34%zn56%jn78%tn%d", &hh, &h, &d, &l, &ll, &z, &j, &t, 5);
    puts_("N "); num(n); put(' '); num(hh); put(' '); num(h); put(' '); num(d); put(' '); num(l); put(' '); num(ll); put(' '); num(z); put(' '); num(j); put(' '); num(t); put(' '); puts_(big); put('\n');
    d = 1; num(snprintf(big, 4, "123456789%n", &d)); put(' '); num(d); put(' '); puts_(big); put('\n');  // counts past the end of the buffer
    T("%ls|%.2ls|%lc|%5lc|%S|%C", L"wide", L"wide", L'w', L'x', L"Wide", L'y');
    T("%ls", L"\u00fc\u20ac");
    T("%Lf %Le %Lg %La", 1.5L, 2.5L, 3.5L, 4.5L);
    T("%y %d", 1, 2); T("%", 1); T("a%", 1); T("%5", 1); T("%-", 1); T("%l", 1); T("%.", 1); T("%q", 1LL); T("%qd", 123456789012LL); T("%D %O %U", 1L, 8L, 9L);
    T("%k%d", 3); T("% d % i", 5, -5); T("");
    T("%%"); T("%5%|%-5%|%05%"); T("%c%c%c", 'a', 0, 'b'); T("%.0s%s", "gone", "here");
    T("%500d|", 7); T("%-500d|", 7); T("%.500d|", 7); T("%.400f|", 0.1); T("%.300e|", 1.0 / 3); T("%.60g|", 1e-300); T("%600.3f|", 2.5); T("%.0f %.0f %.0f %.0f", 0.5, 1.5, 2.5, 3.5);
    T("%1$d %d", 1, 2); T("%3$d", 1, 2, 3); T("%1$s %1$s", "twice"); T("%2$s %1$d %2$s", 5, "x"); T("%9$d", 1, 2, 3, 4, 5, 6, 7, 8, 9); T("%2$.3f %1$lld %3$s %2$g", 123456789012LL, 2.5, "x");
}

static void heap() {
    // The heap: asprintf's text, its return value and the size of its block.
    for (int size : {0, 1, 62, 63, 64, 65, 95, 96, 97, 200, 700}) {
        char *text = nullptr; const int m = asprintf(&text, "%0*d|%s|%.2f", size ? size : 1, 5, size ? "tail" : "", 1.25);
        puts_("A "); num(size); put(' '); num(m); put(' '); num(text ? heap_caps_get_allocated_size(text) : -1); put(' '); if (text) shown(text, strlen(text)); put('\n'); free(text);
        text = nullptr; const int k = asprintf(&text, "%.*s", size, "0123456789012345678901234567890123456789012345678901234567890123456789012345678901234567890123456789"); num(k); put(' '); num(text ? heap_caps_get_allocated_size(text) : -1); put('\n'); free(text);
    }
    // No memory at all.
    std::vector<void *> held; held.reserve(400);
    for (size_t size = 65536; size >= 8; size /= 2) while (held.size() < 400) { void *p = heap_caps_malloc(size, MALLOC_CAP_8BIT); if (!p) break; held.push_back(p); }
    static char *text; text = nullptr; errno = 0; const int none = asprintf(&text, "%d %s", 5, "no memory"); const int why = errno;
    errno = 0; const int still = snprintf(big, sizeof big, "%d %s %lld %5.1f", 5, "in memory", 5LL, 2.25); const int why2 = errno; char kept[60]; strlcpy(kept, big, sizeof kept);
    void *const nothing = new (std::nothrow) char[4000];
    for (void *p : held) free(p);
    puts_("M held "); num(held.size() > 10); put(' '); num(none); put(' '); num(why); put(' '); num(still); put(' '); num(why2); put(' '); puts_(kept); put(' '); num(nothing == nullptr); put('\n');
    num(new (std::nothrow) char[10000000] == nullptr); put('\n');
}

#include "formats.inc"

// Files: a small device in memory that keeps what arrives and how it was cut into writes.
static std::string stored; static std::vector<int> cuts; static size_t readAt;
static int fOpen(const char *, int, int) { readAt = 0; return 0; }
static ssize_t fWrite(int, const void *data, size_t n) { stored.append(static_cast<const char *>(data), n); cuts.push_back(n); return n; }
static ssize_t fRead(int, void *data, size_t n) { n = std::min(n, stored.size() - readAt); memcpy(data, stored.data() + readAt, n); readAt += n; return n; }
static int fClose(int) { return 0; }
static int fStat(int, struct stat *s) { memset(s, 0, sizeof *s); s->st_mode = S_IFREG; s->st_blksize = 128; return 0; }
static void files() {
    esp_vfs_t fs = {}; fs.flags = ESP_VFS_FLAG_DEFAULT; fs.open = fOpen; fs.write = fWrite; fs.read = fRead; fs.close = fClose; fs.fstat = fStat;
    puts_("V "); num(esp_vfs_register("/t", &fs, nullptr)); put('\n');
    for (int mode : {_IOFBF, _IOLBF, _IONBF}) for (int size : {16, 100}) {
        stored.clear(); cuts.clear();
        FILE *f = fopen("/t/x", "w"); if (!f) { puts_("no file\n"); return; }
        setvbuf(f, nullptr, mode, size);
        int sum = 0;
        for (int i = 0; i < 40; ++i) sum += fprintf(f, "line %d %lld %5.2f %s%s", i, 1234567890123LL * i, i / 3.0, words[i % 6], i % 4 ? "" : "\n");
        sum += fprintf(f, "%2$s %1$05d %3$g\n", 42, "numbered", 1e-7) + fprintf(f, "%s", "") + fprintf(f, "%300d", 5);
        const int closed = fclose(f);
        crc = 0; mix(stored.data(), stored.size()); for (int c : cuts) mix(c);
        puts_("W "); num(mode); put(' '); num(size); put(' '); num(sum); put(' '); num(closed); put(' '); num(stored.size()); put(' '); num(cuts.size()); put(' '); hex(crc); put(' '); shown(stored.data(), stored.size()); put('\n');
        FILE *r = fopen("/t/x", "r"); int a = 0; long long b = 0; float c = 0; char w[20] = ""; const int got = fscanf(r, "line %d %lld %f %19s", &a, &b, &c, w);
        puts_("R "); num(got); put(' '); num(a); put(' '); num(b); put(' '); num(c * 100); put(' '); puts_(w); put(' '); num(fprintf(r, "x")); put('\n'); fclose(r);
    }
    printf("P %d %s %.3f %llu %c%% %5s|\n", -5, "stdout", 2.3456, 18446744073709551615ULL, 'x', "ab"); fflush(stdout);
    fprintf(stderr, "P %d %s %.3f %llu\n", -5, "stderr", 2.3456, 5ULL); fflush(stderr);
    Serial.begin(115200); Serial.flush();
    Serial.printf("S %d %s %.3f %llu %c%%\n", -5, "Serial", 2.3456, 18446744073709551615ULL, 'x');
    Serial.printf("S %s %d %s\n", "a line that is longer than the sixty-four bytes which Serial.printf has on its stack", 5, "end");
    Serial.println(1.005, 2); Serial.println(String(3.14159f, 3) + String(1e10, 1) + String(-5) + String(1234567890ULL)); Serial.flush();
    log_printf("L [%6u][%c][%s:%u] %s(): %s=%d\r\n", 12345u, 'W', "file.cpp", 77u, "function", "value", -3);
    puts_("L "); num(esp_log_level_get("*")); put('\n');
}

typedef int (*Scan)(const char *, const char *, ...);
static void scans() {
    static const char *const inputs[] = {"", " ", "12", "-7 8 9", "0x1F 017 99", "3.25,4e2 7", "1e", "1e+ 5", "abc 12 def", "nan inf -inf", "in", "infinit 3", "infinity",
        "2:30:15", "+5 -", "99999999999 1", "18446744073709551616 5", "12abc", "0x", "0xg", "a,b;c", "  42", "%5", "1 2 3 4 5 6 7 8", "\t\n 6\n7", "-.5 .", "--1", "1.5.6 2", "1234567890123456789012345678901234567890.5 3",
        "stream 250", "stream", "stream x", "knob 12.5", "set gain 1.25", "set a-name-that-is-longer-than-it-may-be 3", "set gain", "keeper on", "synth 1 2 .5 30", "synth 1 2", "sim 12.5 3 400", "sim temp 71.5", "sim volts 35", "sim alarm 0x10", "sim alarm 12",
        "window 80 40", "lead 1.5", "temp=5", "fe80", "ab", "g1", "Dec 29 2026 10:20:30", "2026-12-29T10:20:30", "02:30", "81:115:5:4", "3;4R", "0.1", "1e-3", "123.456789012345678", "3.txt"};
    static const char *const formats[] = {"%d", "%i %i %i", "%u %u", "%x", "%o", "%hhd %hd %ld", "%lld %lld", "%llu", "%c%c%c", "%3c%n", "%19s", "%7s %7s %7s", "%2s%2s%n", "%[a-z]%d", "%[^,],%s", "%[^;];%n%c", "%*d %d", "%*s %d%n",
        "%hu%n:%hu%n:%hu%n", "%d %d %d %d %d %d %d %d", "%%%d", " %d %n", "%p", "%2d%2d", "abc %d def%n", "%jd %zd", "%5[0-9]%s", "M%hu%n.%hu%n.%hu%n", "%2hhx", "%2hhx%2hhx", "%u:%u:%u:%u", "%04u-%02u-%02uT%02u:%02u:%02u", "%02u:%02u", "%d;%d", "%d.txt", "stream %u", "repeat %u", "sim alarm %i", "keeper %19s", "%s %d %d %d:%d:%d"};
    static const char *const withDecimals[] = {"%f", "%lf", "%g %f", "%f,%f %d", "%lf %n", "%3f%f", "%e%d%n", "%*f %f", "%f abc %d", "x %f", "%a", "%f%c%f", "%lg", "knob %f", "past %f", "motion %f", "swing %f", "set %19s %f", "set %11s %f", "%7s %f", "%11s %f",
        "synth %f %f %f %f", "margin %f", "play %f", "window %f %f", "speed %f", "sim %f %f %u", "sim temp %f", "sim volts %f", "%Lf"};
    static uint8_t x[8][64];
    auto one = [](Scan scan, const char *what, const char *in, const char *f) {
        memset(x, 0x33, sizeof x); errno = 0;
        const int n = scan(in, f, x[0], x[1], x[2], x[3], x[4], x[5], x[6], x[7]);
        crc = 0; mix(errno); mix(x, sizeof x);
        puts_(what); shown(in, strlen(in)); put('|'); shown(f, strlen(f)); put('|'); num(n); put(' '); hex(crc); put('\n');
    };
    for (const char *in : inputs) {
        for (const char *f : formats) { one(sscanf, "C ", in, f); one(siscanf, "I ", in, f); }
        for (const char *f : withDecimals) one(sscanf, "D ", in, f);
        vTaskDelay(1);
    }
    for (const char *zone : {"CST6CDT,M3.2.0/2,M11.1.0/2", "UTC0", "CET-1CEST,M3.5.0,M10.5.0/3", "<+0545>-5:45", "EST5EDT4,J60/1:30:15,300", "nonsense", "X", "AAA25:61", "ABC-5:30DEF,M13.1.1"}) {
        setenv("TZ", zone, 1); tzset();
        for (time_t when : {0L, 1767000000L, 1782600000L}) { struct tm t; localtime_r(&when, &t); static char out[500];
            strftime(out, sizeof out, "%a %A %b %B %c %C %d %D %e %F %g %G %h %H %I %j %k %l %m %M %n %p %r %R %s %S %t %T %u %U %V %w %W %x %X %y %Y %z %Z %%", &t); puts_("Z "); puts_(zone); put(' '); shown(out, strlen(out)); put('\n'); }
    }
    sniprintf(big, sizeof big, "%d %s %05x", -5, "i", 255); puts_("i "); puts_(big); put('\n');
}

// Both cores at once, against texts made alone before.
static volatile int wrong, done;
static void both(void *) {
    char out[120];
    for (int i = 0; i < 6000; ++i) {
        const int v = i * 37; const int n = snprintf(out, sizeof out, "%d|%s|%.3f|%lld|%2$s", v, "both", v / 8.0, 5LL * v);
        // read it back by hand
        int a = 0; const char *p = out; while (*p >= '0' && *p <= '9') a = a * 10 + *p++ - '0';
        float f = 0; long long b = 0; const int got = sscanf(p, "|both|%f|%lld|", &f, &b);
        char *copy = nullptr; const int m = asprintf(&copy, "%s", out);
        if (a != v || got != 2 || f != v / 8.0f || b != 5LL * v || m != n || strcmp(copy, out) != 0) ++wrong;
        free(copy);
    }
    ++done; vTaskDelete(nullptr);
}

static uint32_t instructions(const std::function<void()> &work) {
    work(); portDISABLE_INTERRUPTS();
    const uint32_t from = ESP.getCycleCount(); for (int i = 0; i < 20; ++i) work(); const uint32_t took = ESP.getCycleCount() - from;
    portENABLE_INTERRUPTS();
    return static_cast<uint32_t>(took / 20.0 * 1000 / 8 / getCpuFrequencyMhz());  // the emulator: 8 ns for each
}
static uint32_t stackOf(void (*work)()) {
    struct Job { void (*work)(); TaskHandle_t from; uint32_t used; } job = {work, xTaskGetCurrentTaskHandle(), 0};
    xTaskCreate([](void *p) { Job &j = *static_cast<Job *>(p); j.work(); j.used = 8192 - uxTaskGetStackHighWaterMark(nullptr); xTaskNotifyGive(j.from); vTaskDelete(nullptr); }, "stack", 8192, &job, 5, nullptr);
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY); return job.used;
}
static StateJsonInput stateInput() {
    StateJsonInput in; in.timestamp = 12345; in.state = "strokeEngine.idle"; in.speed = 10; in.stroke = 20; in.sensation = 30; in.depth = 40; in.buffer = 50; in.pattern = 2; in.position = 12.5f;
    in.sessionId = "0f1e2d3c-0000-4000-8000-000000000000"; return in;
}
static char lineOut[600];
static void logLine() { snprintf(lineOut, sizeof lineOut, "[%6u][%c][%s:%u] %s(): %s=%d\r\n", 123456u, 'W', "forceLimit.cpp", 677u, "forceLimitTask", "limit", 42); }
static void logTwice() { snprintf(nullptr, 0, "[%6u][%c][%s:%u] %s(): %s=%d\r\n", 123456u, 'W', "forceLimit.cpp", 677u, "forceLimitTask", "limit", 42); logLine(); }
static void heartbeat() { snprintf(lineOut, sizeof lineOut, "RAD_HEALTH {\"event\":\"heartbeat\",\"boot_id\":%lu,\"uptime_ms\":%llu,\"ready\":%s,\"app_age_ms\":%lu,\"wifi\":%s,\"ip\":\"%s\",\"network_age_ms\":%lu,\"mqtt\":%s,\"ble\":%s,\"ram_free\":%u,\"ram_largest\":%u,\"ram_min\":%u}\n", 1234567890ul, 123456789ULL, "true", 120ul, "true", "192.0.2.1", 90ul, "true", "false", 91234u, 45678u, 40123u); }
static void decimals() { snprintf(lineOut, sizeof lineOut, "%.2f mm %.1f %% %g", 123.456, 45.67, 0.001); }
static void allocated() { char *t = nullptr; asprintf(&t, "ossm/%s/%d", "0123456789abcdef", 5); free(t); }
static void readBack() { char name[20]; float v; sscanf("set gain 1.25", "set %19s %f", name, &v); }
static void readWhole() { int a, b; sscanf("3;44", "%d;%d", &a, &b); }
static void readWholeOnly() { int a, b; siscanf("3;44", "%d;%d", &a, &b); }
static void timeText() { time_t w = 1767000000; struct tm t; gmtime_r(&w, &t); strftime(lineOut, sizeof lineOut, "%Y-%m-%d %H:%M:%S", &t); }
static void stateMessage() { static const StateJsonInput in = stateInput(); String s = buildStateJson(in); lineOut[0] = s[0]; }
static void serialLine() { Serial.printf("%s %d %.2f\n", "speed", 5, 1.5); }

static void measures() {
#define M(f) do { puts_("COST " #f " instructions "); num(instructions(f)); puts_(" stack "); num(stackOf(f)); put('\n'); } while (0)
    M(logLine); M(logTwice); M(heartbeat); M(decimals); M(allocated); M(readBack); M(readWhole); M(readWholeOnly); M(timeText); M(stateMessage);
    puts_("COST serialLine stack "); num(stackOf(serialLine)); put('\n');
    // Memory that stays after a task has printed for the first time, and after it is gone.
    heap_caps_check_integrity_all(true);
    static uint32_t before, inside; before = ESP.getFreeHeap();
    xTaskCreate([](void *p) { const uint32_t a = ESP.getFreeHeap(); logLine(); decimals(); readBack(); inside = a - ESP.getFreeHeap(); xTaskNotifyGive(static_cast<TaskHandle_t>(p)); vTaskDelete(nullptr); }, "heap", 6000, xTaskGetCurrentTaskHandle(), 5, nullptr);
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY); vTaskDelay(20);
    puts_("HEAP in the task "); num(inside); puts_(" afterwards "); num(before - ESP.getFreeHeap()); put('\n');
}

static __attribute__((noinline)) void throwText() { std::string text("abc"); puts_(text.substr(5).c_str()); }
static __attribute__((noinline)) void throwLength() { std::vector<int> v; v.reserve(0x7fffffffu - calls); num(v.capacity()); }
static __attribute__((noinline)) void throwAt() { std::vector<int> v(3); num(v.at(calls | 4)); }
static __attribute__((noinline)) void throwMap() { std::map<int, int> m; num(m.at(5)); }
static __attribute__((noinline)) void throwCall() { std::function<void()> nothing; nothing(); }
static __attribute__((noinline)) void throwMemory() { int *all = new int[250000]; num(all[5]); }
static __attribute__((noinline)) void plainAbort() { abort(); }
static __attribute__((noinline)) void nullText() { const char *volatile none = nullptr; snprintf(big, sizeof big, "%s", none); puts_(big); }

static void together() {
    wrong = done = 0; xTaskCreatePinnedToCore(both, "a", 6000, nullptr, 3, nullptr, 0); xTaskCreatePinnedToCore(both, "b", 6000, nullptr, 3, nullptr, 1);
    while (done < 2) vTaskDelay(10);
    puts_("BOTH wrong "); num(wrong); put('\n');
}

void setup() {
    disableCore0WDT(); disableLoopWDT();
    Preferences step; step.begin("bench"); const int at = step.getInt("at", 0); step.putInt("at", at + 1); step.end();
    puts_("\nCOMPARE boot "); num(at); puts_(" reset reason "); num(esp_reset_reason()); put('\n');
    // One part for each start, so a part that crashes takes only itself away.
    static void (*const parts[])() = {random_, odd, heap, known, files, scans, together, measures};
    static const char *const partNames[] = {"random", "odd", "heap", "known", "files", "scans", "together", "measures"};
    constexpr int partCount = sizeof parts / sizeof parts[0];
    if (at < partCount) {
        makeCrc(); puts_("PART "); puts_(partNames[at]); put('\n'); parts[at](); puts_("PART done "); num(calls); put('\n');
        esp_restart();
    }
    static void (*const thrown[])() = {throwText, throwLength, throwAt, throwMap, throwCall, throwMemory, plainAbort, nullText};
    static const char *const names[] = {"text", "length", "at", "map", "call", "memory", "abort", "null"};
    if (at < partCount + 8) { puts_("THROW "); puts_(names[at - partCount]); put('\n'); thrown[at - partCount](); puts_("NOT THROWN\n"); }
    if (at == partCount + 8) { makeCrc(); puts_("PART table\n"); table(); puts_("PART done "); num(calls); put('\n'); esp_restart(); }
    puts_("COMPARE end\n");
}
void loop() { delay(1000); }
