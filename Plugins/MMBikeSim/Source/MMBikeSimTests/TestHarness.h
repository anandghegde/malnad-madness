#pragma once

#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

namespace mm::test {

struct TestCase {
    std::string Name;
    std::function<void()> Fn;
};

inline std::vector<TestCase>& Registry() {
    static std::vector<TestCase> Tests;
    return Tests;
}

inline int& FailureCount() {
    static int Failures = 0;
    return Failures;
}

struct Registrar {
    Registrar(const char* Name, std::function<void()> Fn) {
        Registry().push_back({Name, std::move(Fn)});
    }
};

inline void Check(bool Cond, const char* Expr, const char* File, int Line) {
    if (!Cond) {
        std::fprintf(stderr, "  FAIL %s:%d: %s\n", File, Line, Expr);
        ++FailureCount();
    }
}

inline void CheckNear(double A, double B, double Tol, const char* ExprA, const char* ExprB, const char* File, int Line) {
    if (!std::isfinite(A) || !std::isfinite(B) || std::fabs(A - B) > Tol) {
        std::fprintf(stderr, "  FAIL %s:%d: |%s (%.6f) - %s (%.6f)| > %.6f\n",
                     File, Line, ExprA, A, ExprB, B, Tol);
        ++FailureCount();
    }
}

} // namespace mm::test

#define MM_CONCAT_IMPL(a, b) a##b
#define MM_CONCAT(a, b) MM_CONCAT_IMPL(a, b)

#define MM_TEST(Name)                                                          \
    static void MM_CONCAT(mm_test_fn_, __LINE__)();                            \
    static ::mm::test::Registrar MM_CONCAT(mm_test_reg_, __LINE__)(            \
        Name, &MM_CONCAT(mm_test_fn_, __LINE__));                              \
    static void MM_CONCAT(mm_test_fn_, __LINE__)()

#define MM_CHECK(Expr) ::mm::test::Check(static_cast<bool>(Expr), #Expr, __FILE__, __LINE__)
#define MM_CHECK_NEAR(A, B, Tol) ::mm::test::CheckNear((A), (B), (Tol), #A, #B, __FILE__, __LINE__)
