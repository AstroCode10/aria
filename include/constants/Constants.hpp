#pragma once

namespace Constants {
    inline constexpr double MARS_GRAVITY = 3.71; // m/s^2
    inline constexpr double MAX_RANGE = 15.0; // 15 meters max reach
    inline constexpr size_t WINDOW_SIZE = 4; // Length of sliding window to detect anomalies (NOT regloith sand)
    inline constexpr size_t MAX_EVENT_SIZE = 5; // Maximum length of deque holding recent events
}