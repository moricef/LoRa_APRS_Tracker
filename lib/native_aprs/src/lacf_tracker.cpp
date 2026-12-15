#include "lacf_tracker.h"

namespace TrackerLacf {
    bool receive(const uint8_t* data, size_t size, std::string& text) {
        text.clear();
        std::string tnc2;
        std::vector<NATIVE_APRS::RxtTuple> tuples;
        if (LACF::decode(data, size, tnc2, tuples) <= 0) return false;
        text = NATIVE_APRS::toText(tnc2, tuples);
        return true;
    }

    bool originate(const std::string& packet, Frame& out, const uint8_t* capabilities) {
        out.clear();
        std::string tnc2;
        std::vector<NATIVE_APRS::RxtTuple> tuples;
        return LACF::pathAllowed(packet) &&
               NATIVE_APRS::fromText(packet, "", tnc2, tuples) &&
               LACF::encode(tnc2, tuples, out, nullptr, capabilities);
    }

    bool repeat(const Frame& input, const std::string& packet, const std::string& call, Frame& out) {
        out.clear();
        // Only use the changed path. The displayed RXT trailer may lack some measurements.
        const auto colon = packet.find(':');
        std::string original;
        std::vector<NATIVE_APRS::RxtTuple> tuples;
        if (colon == std::string::npos ||
            LACF::decode(input.data(), input.size(), original, tuples) <= 0) return false;
        const auto body = original.find(':');
        if (body == std::string::npos) return false;
        const auto relayed = packet.substr(0, colon) + original.substr(body);
        // No local RXT tuple until the Tracker measures all four values.
        return LACF::rewrite(input, relayed, call, "", out);
    }
}
