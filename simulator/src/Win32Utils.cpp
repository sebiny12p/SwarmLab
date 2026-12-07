#include "Win32Utils.hpp"

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <dwmapi.h>
#ifndef DWMWA_USE_IMMERSIVE_DARK_MODE
#define DWMWA_USE_IMMERSIVE_DARK_MODE 20
#endif
#endif

namespace swarm {

void enable_dark_title_bar(void* native_window_handle) {
#if defined(_WIN32)
    if (!native_window_handle) return;
    HWND hwnd = static_cast<HWND>(native_window_handle);
    BOOL dark = TRUE;
    // Attribute 20 (Win10 2004+ / Win11), fallback 19 for older Win10 builds
    if (FAILED(DwmSetWindowAttribute(hwnd, DWMWA_USE_IMMERSIVE_DARK_MODE, &dark, sizeof(dark)))) {
        const DWORD legacy_attr = 19;
        DwmSetWindowAttribute(hwnd, legacy_attr, &dark, sizeof(dark));
    }
#else
    (void)native_window_handle;
#endif
}

} // namespace swarm
