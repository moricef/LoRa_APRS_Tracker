#ifndef LACF_FRAME_H_
#define LACF_FRAME_H_

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>
#include "native_aprs.h"

// Experimental LACF frame (spec 12, 3.0.0-dev.2, reference c6f91d6), RF test only.
// The codec needs about 10 KB of stack, more than the 8 KB Arduino loop task,
// so on the ESP32 every call runs in one dedicated task and the caller waits.
namespace LACF {

    constexpr size_t MAX_FRAME = 255;
    constexpr uint8_t MAX_TUPLE_INDEX = 6;      // mask bits 0 to 6

    struct Info {
        int kind = 0;
        int cc = 0;                             // 0 PPM, 1 raw, as the reference reports it
        int version = 0;
        size_t payloadLength = 0;
        bool hasCapability = false;
        uint8_t capability[4] = {};
        size_t incompleteTuples = 0;  // retained in the frame, omitted from text
    };

    bool start();                               // false: every call below refuses
    // 3C FF 03 only. Type 02 remains native draft 0.
    bool isFrame(const uint8_t* data, size_t size);

    // Returns the TNC2 length, or a negative reason for reason().
    int decode(const uint8_t* data, size_t size, std::string& tnc2,
               std::vector<NATIVE_APRS::RxtTuple>& tuples, Info* info = nullptr);
    const char* reason(int code);
    // Only an unavailable model or destination can yield a relay-only header.
    // The returned header has no information field and must stay off all feeds.
    bool relayHeader(const uint8_t* data, size_t size, std::string& header, std::string& identity);

    // Validate origin addresses. Noncanonical WIDE spellings travel as literal elements.
    bool pathAllowed(const std::string& tnc2);

    bool capability(int role, int sf, long bandwidth, int cr, int power, long frequency,
                    uint8_t out[4]);

    // New frame from text. dropped reports tuples beyond index 6.
    bool encode(const std::string& tnc2, const std::vector<NATIVE_APRS::RxtTuple>& tuples,
                std::vector<uint8_t>& out, size_t* dropped = nullptr,
                const uint8_t* capabilityBytes = nullptr);
    // Relay with the caller's new path. Earlier tuples stay in the binary frame.
    // localValues is empty or the four printable measurements without a fingerprint.
    bool rewrite(const std::vector<uint8_t>& received, const std::string& tnc2,
                 const std::string& relayCall, const std::string& localValues,
                 std::vector<uint8_t>& out, bool* tupleSent = nullptr, bool relayOnly = false);

    std::string hex(const uint8_t* data, size_t size);
    size_t stackUnusedBytes();                  // 0 when unknown
}

#endif
