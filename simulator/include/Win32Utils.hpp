#pragma once

namespace swarm {

// Enables dark immersive Windows 11/10 title bar chrome when running on Win32; no-op elsewhere.
void enable_dark_title_bar(void* native_window_handle);

} // namespace swarm
