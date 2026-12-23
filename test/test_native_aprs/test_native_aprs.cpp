// Native LoRa APRS frame (draft 0) as compiled into the Tracker.
// The vectors come from moricef/LoRa_APRS_iGate, test/native_aprs_host/
// vectors.txt (commit 847610a, generated from the reference codec), which is
// the source of lib/native_aprs. They check that the Tracker copy encodes and
// decodes exactly like the iGate.
#include "native_aprs.h"
#include <gtest/gtest.h>
#include <string>
#include <vector>

namespace {

struct Vector {
    const char* rxt;     // "index:tuplehex;..." or empty
    const char* tnc2;    // hex
    const char* native;  // hex
};

const Vector VECTORS[] = {
    {"", "46344d4c562d31303e41504c5247312c46344d4c562d322a3a3d4c38676a754e6d5160232021474c6f526120415052537c2b2c25592121212121217c",
     "3cff02158a2966f070800897a9b4a22966f07009088b52120f1b624c23202147156c48c18e27f0f5dee4fc78b8b8b8b8b8b800"},
    {"", "46344d4c562d31303e41504c5247312c46344d4c562d322a3a3d4c38676a754e6d5160232021474c6f526120415052537c275025582121212121217c",
     "3cff02158a2966f070800897a9b4a22966f07009088b52120f1b624c23202147156c48c18e27f0fd8ee4f7f1717171717170"},
    {"", "46344d4c562d373e41504c5254312c57494445312d312c57494445322d313a3a46344d4c562d3130203a3f454d3d4f46467b373834",
     "3cff0224872966f070800897abbc091116c7997a5b0be910c7fd3974d5eecd9bf9538560"},
    {"", "46344d4e5a2d31303e41504c5247312c46355a51432d31302a2c57494445322d313a214c386b50644e6c316d612020474c6f5261204150525320426174743d342e383256",
     "3cff02258a2966fd90800897a9b4aa299aceb81148088f12ba0eefb64c6147146c48c18e2785672954b4615400"},
    {"", "46364445563e4150575731312c46355a51432d31302a2c57494445332d333a3e4a4e303270782f572041505253495343452f3332",
     "3cff02248029ac1ab08008a28a3caa299aceb81b15e6f6ea156ef2c1d20c713f43f265c13280"},
    {"", "46355a574f2d313e41504c5247312c46355a51432d31302a3a214c38396d484f225568612020474c6f5261204150525320426174743d342e323056204578743d302e363756",
     "3cff021581299af618800897a9b4aa299aceb848085cd9421122664c61471e6c48c18e2785672954b42860197ca550a28a60"},
    {"0:22216641", "46344743462d31303e41504c5247312c46344d4c562d31302a2c57494445322d313a214c38485d314e5a3059612020474c6f5261204150525320426174743d342e323956",
     "3cff022d8a2960d9b0800897a9b4aa2966f07011010100452048086bd4c20ca9054c6147146c48c18e2785672954b42b1400"},
    {"0:32482141", "46365a44442d31303e41504c5247312c46344d4c562d31302a2c57494445322d313a214c38345e404f286474232020474c6f5261204150525320426174743d342e323156",
     "3cff022d8a29c18da0800897a9b4aa2966f070110111270020480857a07211e9dd4c2347146c48c18e2785672954b42930"},
    {"1:576f2740;2:63732e40", "46344d4c562d393e41504c5247312c46344d4c562d372c46344d4c562d31352c46344d4c562d31302a2c52464f4e4c593a3e52585456322d54455354",
     "3cff024c892966f070800897a9b4872966f0708f2966f070aa2966f070806ed65f7906364e061f42520d1f0be62f7eb82afebcafd6"},
    {"1:5a712741;2:646f2f42", "46344d4c562d393e41504c5247312c46344d4c562d372c46344d4c562d31352c46344d4c562d31302a2c52464f4e4c593a3e52585456322d5445535432207b776f726c647d",
     "3cff024c892966f070800897a9b4872966f0708f2966f070aa2966f070806ed65f790639500620434e0e2114e62f7eb82afebcafd6a0fe5f48eff0edfa80"},
    {"0:6a66243f;1:636e2f3f", "46344d4c562d393e41504c5247312c46344d4c562d31352a2c46344d4c562d31302a3a3e74776f207475706c6573",
     "3cff0228892966f070800897a9b4af2966f070aa2966f070034945031e424d0e1e3e74776f207475706c6573"},
};

std::string fromHex(const std::string& hex) {
    std::string out;
    for (size_t i = 0; i + 1 < hex.size(); i += 2) {
        out += static_cast<char>(std::stoi(hex.substr(i, 2), nullptr, 16));
    }
    return out;
}

std::vector<uint8_t> bytes(const std::string& s) {
    return std::vector<uint8_t>(s.begin(), s.end());
}

std::vector<NATIVE_APRS::RxtTuple> parseRxt(const std::string& spec) {
    std::vector<NATIVE_APRS::RxtTuple> rxt;
    size_t start = 0;
    while (start < spec.size()) {
        size_t end = spec.find(';', start);
        if (end == std::string::npos) end = spec.size();
        const std::string item = spec.substr(start, end - start);
        const size_t colon = item.find(':');
        const std::string tuple = fromHex(item.substr(colon + 1));
        NATIVE_APRS::RxtTuple t;
        t.index = static_cast<uint8_t>(std::stoi(item.substr(0, colon)));
        for (int k = 0; k < 4; k++) t.tuple[k] = tuple[k];
        rxt.push_back(t);
        start = end + 1;
    }
    return rxt;
}

bool sameRxt(const std::vector<NATIVE_APRS::RxtTuple>& a,
             const std::vector<NATIVE_APRS::RxtTuple>& b) {
    if (a.size() != b.size()) return false;
    for (size_t k = 0; k < a.size(); k++) {
        if (a[k].index != b[k].index ||
            std::string(a[k].tuple, 4) != std::string(b[k].tuple, 4)) return false;
    }
    return true;
}

} // namespace

TEST(NativeAprs, EncodesLikeTheReferenceCodec) {
    for (const Vector& v : VECTORS) {
        std::vector<uint8_t> out;
        ASSERT_TRUE(NATIVE_APRS::encode(fromHex(v.tnc2), parseRxt(v.rxt), out)) << v.tnc2;
        EXPECT_EQ(out, bytes(fromHex(v.native))) << v.tnc2;
    }
}

TEST(NativeAprs, DecodesLikeTheReferenceCodec) {
    for (const Vector& v : VECTORS) {
        const std::string frame = fromHex(v.native);
        std::string tnc2;
        std::vector<NATIVE_APRS::RxtTuple> rxt;
        ASSERT_TRUE(NATIVE_APRS::isNativeFrame(reinterpret_cast<const uint8_t*>(frame.data()), frame.size()));
        ASSERT_TRUE(NATIVE_APRS::decode(reinterpret_cast<const uint8_t*>(frame.data()), frame.size(), tnc2, rxt)) << v.native;
        EXPECT_EQ(tnc2, fromHex(v.tnc2)) << v.native;
        EXPECT_TRUE(sameRxt(rxt, parseRxt(v.rxt))) << v.native;
    }
}

TEST(NativeAprs, TextFrameIsNotNative) {
    const std::string text = std::string("\x3c\xff\x01") + "F4MLV-7>APLRT1,WIDE1-1:!4300.00N/00130.00E>";
    EXPECT_FALSE(NATIVE_APRS::isNativeFrame(reinterpret_cast<const uint8_t*>(text.data()), text.size()));
}

// A frame cut anywhere (radio read error, corrupted length) must be rejected
// or decoded without crashing.
TEST(NativeAprs, TruncatedFramesAreHandled) {
    for (const Vector& v : VECTORS) {
        const std::string frame = fromHex(v.native);
        for (size_t len = 0; len < frame.size(); len++) {
            std::vector<uint8_t> cut(frame.begin(), frame.begin() + len);
            std::string tnc2;
            std::vector<NATIVE_APRS::RxtTuple> rxt;
            if (NATIVE_APRS::isNativeFrame(cut.data(), cut.size())) {
                NATIVE_APRS::decode(cut.data(), cut.size(), tnc2, rxt);
            }
        }
    }
    SUCCEED();
}

TEST(NativeAprs, TextWithoutTrailerRoundTrips) {
    const std::string text = "F4MLV-7>APLRT1,WIDE1-1:!4300.00N/00130.00E>comment";
    std::string tnc2;
    std::vector<NATIVE_APRS::RxtTuple> rxt;
    ASSERT_TRUE(NATIVE_APRS::fromText(text, "", tnc2, rxt));
    EXPECT_EQ(tnc2, text);
    EXPECT_TRUE(rxt.empty());
    EXPECT_EQ(NATIVE_APRS::toText(tnc2, rxt), text);
}

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
