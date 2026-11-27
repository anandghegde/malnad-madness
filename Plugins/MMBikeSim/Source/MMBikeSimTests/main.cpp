#include "TestHarness.h"
#include <cstdio>
#include <cstring>

int main(int argc, char** argv) {
    const char* Filter = (argc > 1) ? argv[1] : nullptr;
    int Executed = 0;
    int FailedTests = 0;

    for (const auto& Test : mm::test::Registry()) {
        if (Filter && Test.Name.find(Filter) == std::string::npos) {
            continue;
        }
        const int PrevFailures = mm::test::FailureCount();
        std::printf("[ RUN  ] %s\n", Test.Name.c_str());
        Test.Fn();
        ++Executed;
        if (mm::test::FailureCount() == PrevFailures) {
            std::printf("[ PASS ] %s\n", Test.Name.c_str());
        } else {
            std::printf("[ FAIL ] %s\n", Test.Name.c_str());
            ++FailedTests;
        }
    }

    std::printf("\nSummary: %d executed, %d failed tests (%d assertion failures)\n",
                Executed, FailedTests, mm::test::FailureCount());
    return (FailedTests == 0 && Executed > 0) ? 0 : 1;
}
