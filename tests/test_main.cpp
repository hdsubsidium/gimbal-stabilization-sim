#include "test_framework.hpp"

int main() {
    int executed = 0;
    for (const auto& test : testing::registry()) {
        const int failures_before = testing::failure_count();
        test.fn();
        ++executed;
        if (testing::failure_count() == failures_before) {
            std::printf("PASS %s\n", test.name);
        } else {
            std::printf("FAIL %s\n", test.name);
        }
    }

    std::printf("\n%d test(s), %d failure(s)\n", executed, testing::failure_count());
    return testing::failure_count() == 0 ? 0 : 1;
}
