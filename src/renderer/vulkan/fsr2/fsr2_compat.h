// FSR 2 ON LINUX (ADR-0664): forced in front of every FidelityFX-FSR2 source we compile (-include), so the pinned
// submodule builds unchanged with clang/gcc. Its core and Vulkan backend call a handful of MSVC-only "safe" string
// functions; these are their plain equivalents (the buffers are fixed arrays there, so the size is known).
#pragma once
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cwchar>
#include <cstddef>
#include <locale>   // (std::wstring_convert: upstream includes only <codecvt>)

#ifndef _countof
#define _countof(a) (sizeof(a) / sizeof((a)[0]))
#endif

template <std::size_t N>
inline int wcscpy_s(wchar_t (&dst)[N], const wchar_t* src) {
    std::wcsncpy(dst, src, N - 1);
    dst[N - 1] = L'\0';
    return 0;
}
inline int wcstombs_s(std::size_t* converted, char* dst, std::size_t dstSize, const wchar_t* src, std::size_t count) {
    const std::size_t n = std::wcstombs(dst, src, count < dstSize ? count : dstSize - 1);
    if (dstSize > 0) dst[(n == static_cast<std::size_t>(-1) ? 0 : (n < dstSize ? n : dstSize - 1))] = '\0';
    if (converted) *converted = n == static_cast<std::size_t>(-1) ? 0 : n + 1;
    return 0;
}
