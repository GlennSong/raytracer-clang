#ifndef RAYTRACER_TEST_FRAMEWORK_H
#define RAYTRACER_TEST_FRAMEWORK_H

// A deliberately tiny test harness: standard library only, no external deps
// (per AGENTS.md). Define cases with TEST_CASE; assert with CHECK / CHECK_APPROX.
// A case passes if it logs no failed checks. main() lives in tests/main.cpp and
// just calls runAllTests(), which returns nonzero if any check failed.

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <functional>
#include <string>
#include <vector>

struct TestCase {
    std::string name;
    std::function<void()> fn;
    std::string file;   // the source file the case is in (__FILE__): RT_TEST_FILE picks by it
};

inline std::vector<TestCase>& testRegistry() {
    static std::vector<TestCase> registry;
    return registry;
}

inline int& totalFailedChecks() {
    static int count = 0;
    return count;
}

inline int& currentCaseFailedChecks() {
    static int count = 0;
    return count;
}

struct TestRegistrar {
    TestRegistrar(const std::string& name, std::function<void()> fn, const char* file = "") {
        testRegistry().push_back({name, std::move(fn), file ? file : ""});
    }
};

#define TEST_CASE(name)                                                       \
    static void name();                                                       \
    static TestRegistrar registrar_##name(#name, name, __FILE__);             \
    static void name()

#define CHECK(cond)                                                           \
    do {                                                                      \
        if (!(cond)) {                                                        \
            std::printf("    FAIL %s:%d  CHECK(%s)\n", __FILE__, __LINE__,     \
                        #cond);                                               \
            ++totalFailedChecks();                                            \
            ++currentCaseFailedChecks();                                      \
        }                                                                     \
    } while (0)

#define CHECK_APPROX(actual, expected, eps)                                   \
    do {                                                                      \
        double actualValue = (actual);                                        \
        double expectedValue = (expected);                                    \
        if (std::fabs(actualValue - expectedValue) > (eps)) {                 \
            std::printf("    FAIL %s:%d  CHECK_APPROX(%s, %s)  %g vs %g\n",     \
                        __FILE__, __LINE__, #actual, #expected, actualValue,  \
                        expectedValue);                                       \
            ++totalFailedChecks();                                            \
            ++currentCaseFailedChecks();                                      \
        }                                                                     \
    } while (0)

inline int runAllTests() {
    int passedCases = 0;
    int totalCases = 0;
    // RT_TEST_FILTER=<substring> runs only the cases whose name contains it.
    // The whole suite takes minutes; iterating on one measurement should not.
    const char* filter = std::getenv("RT_TEST_FILTER");
    // RT_TEST_FILE=<sub>[,<sub>...] runs only the cases whose source file's path contains one of them;
    // RT_TEST_FILE=!<sub>[,<sub>...] only the others. How ctest splits one binary into entries that each fit its
    // timeout (ADR-0600: level_tests).
    const char* fileFilter = std::getenv("RT_TEST_FILE");
    const bool fileExclude = fileFilter && fileFilter[0] == '!';
    std::vector<std::string> fileSubs;
    if (fileFilter) {
        const std::string list = fileExclude ? fileFilter + 1 : fileFilter;
        std::size_t start = 0;
        while (start <= list.size()) {
            const std::size_t comma = list.find(',', start);
            const std::string sub = list.substr(start, comma == std::string::npos ? std::string::npos : comma - start);
            if (!sub.empty()) fileSubs.push_back(sub);
            if (comma == std::string::npos) break;
            start = comma + 1;
        }
    }
    for (auto& testCase : testRegistry()) {
        if (filter && *filter && testCase.name.find(filter) == std::string::npos)
            continue;
        if (!fileSubs.empty()) {
            bool inList = false;
            for (const std::string& sub : fileSubs) inList = inList || testCase.file.find(sub) != std::string::npos;
            if (inList == fileExclude) continue;
        }
        ++totalCases;
        currentCaseFailedChecks() = 0;
        std::printf("[ RUN  ] %s\n", testCase.name.c_str());
        std::fflush(stdout);  // flush before the case so a crash names the culprit
        // each case's wall time on its OK / FAIL line, so the slow cases can be found (sort the log by it)
        const std::chrono::steady_clock::time_point caseStart = std::chrono::steady_clock::now();
        const auto caseSeconds = [&caseStart]() {
            return std::chrono::duration<double>(std::chrono::steady_clock::now() - caseStart).count();
        };
        try {
            testCase.fn();
        } catch (const std::exception& e) {
            std::printf("[ FAIL ] %s threw: %s\n", testCase.name.c_str(), e.what());
            ++totalFailedChecks();
            ++currentCaseFailedChecks();
            continue;
        } catch (...) {
            std::printf("[ FAIL ] %s threw a non-std exception\n",
                        testCase.name.c_str());
            ++totalFailedChecks();
            ++currentCaseFailedChecks();
            continue;
        }
        if (currentCaseFailedChecks() == 0) {
            std::printf("[  OK  ] %s (%.2f s)\n", testCase.name.c_str(), caseSeconds());
            ++passedCases;
        } else {
            std::printf("[ FAIL ] %s (%d checks failed) (%.2f s)\n", testCase.name.c_str(),
                        currentCaseFailedChecks(), caseSeconds());
        }
    }
    std::printf("\n%d/%d cases passed, %d checks failed\n", passedCases,
                totalCases, totalFailedChecks());
    // (a filter that picks nothing is an error, not a pass: a renamed file or case would leave its CI job green)
    if (totalCases == 0 && ((filter && *filter) || (fileFilter && *fileFilter))) {
        std::printf("no test case matched RT_TEST_FILTER / RT_TEST_FILE\n");
        return 1;
    }
    return totalFailedChecks() == 0 ? 0 : 1;
}

#endif
