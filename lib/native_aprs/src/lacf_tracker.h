#pragma once
#include "lacf_frame.h"

// Value 3 belongs to the older experimental APRS-PPM builds.
namespace TrackerLacf {
    constexpr int FORMAT = 4;
    using Frame = std::vector<uint8_t>;

    // Host and ESP32 use the same boundary between the radio and the APRS parser.
    bool receive(const uint8_t* data, size_t size, std::string& text);
    bool originate(const std::string& packet, Frame& out, const uint8_t* capabilities = nullptr);
    bool repeat(const Frame& input, const std::string& packet, const std::string& call, Frame& out);
}
