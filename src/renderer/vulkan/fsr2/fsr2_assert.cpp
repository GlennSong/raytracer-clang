// FSR 2's assert reporting (ADR-0664), in place of the submodule's ffx_assert.cpp (which needs <windows.h>): failures
// go to the engine log.
#include "ffx_assert.h"
#include "log.h"

static FfxAssertCallback s_assertCallback = nullptr;

bool ffxAssertReport(const char* file, int32_t line, const char* condition, const char* message) {
    if (!file) return true;
    char buf[1024];
    std::snprintf(buf, sizeof(buf), "%s(%d): ASSERTION FAILED. %s", file, static_cast<int>(line), message ? message : condition);
    if (s_assertCallback) s_assertCallback(buf);
    else LOG_ERROR("[fsr2] %s", buf);
    return false;   // (no break into a debugger)
}

void ffxAssertSetPrintingCallback(FfxAssertCallback callback) { s_assertCallback = callback; }
