// Minimal test harness for the gimbal simulator.
// No external dependencies: everything is standard C++20.
#pragma once

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace testing {

struct Case {
    const char* name;
    void (*fn)();
};

inline std::vector<Case>& registry() {
    static std::vector<Case> cases;
    return cases;
}

inline int& failure_count() {
    static int failures = 0;
    return failures;
}

struct Registrar {
    Registrar(const char* name, void (*fn)()) { registry().push_back({name, fn}); }
};

inline void report_failure(const char* file, int line, const std::string& message) {
    std::fprintf(stderr, "%s:%d: FAIL: %s\n", file, line, message.c_str());
    ++failure_count();
}

inline bool nearly_equal(double a, double b, double tolerance) {
    return std::fabs(a - b) <= tolerance;
}

}  // namespace testing

#define TEST(name)                                                       \
    static void name();                                                  \
    static const ::testing::Registrar registrar_##name(#name, name);     \
    static void name()

#define CHECK(condition)                                                 \
    do {                                                                 \
        if (!(condition)) {                                              \
            ::testing::report_failure(__FILE__, __LINE__, #condition);   \
        }                                                                \
    } while (false)

#define CHECK_NEAR(actual, expected, tolerance)                          \
    do {                                                                 \
        const double check_actual = (actual);                            \
        const double check_expected = (expected);                        \
        if (!::testing::nearly_equal(check_actual, check_expected,       \
                                     (tolerance))) {                     \
            ::testing::report_failure(                                   \
                __FILE__, __LINE__,                                      \
                std::string(#actual " is ") + std::to_string(check_actual) + \
                    ", expected " + std::to_string(check_expected) +     \
                    " +/- " + std::to_string(tolerance));                \
        }                                                                \
    } while (false)

#define CHECK_THROWS(expression, exception_type)                         \
    do {                                                                 \
        bool check_threw = false;                                        \
        try {                                                            \
            (void)(expression);                                          \
        } catch (const exception_type&) {                                \
            check_threw = true;                                          \
        } catch (...) {                                                  \
        }                                                                \
        if (!check_threw) {                                              \
            ::testing::report_failure(                                   \
                __FILE__, __LINE__,                                      \
                std::string(#expression " did not throw " #exception_type)); \
        }                                                                \
    } while (false)
