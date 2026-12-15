#include "lacf_tracker.h"
#include <cassert>
#include <iostream>

using TrackerLacf::Frame;
static Frame unhex(const std::string& hex) {
    assert(hex.size() % 2 == 0);
    Frame f;
    for (size_t i = 0; i < hex.size(); i += 2)
        f.push_back(static_cast<uint8_t>(std::stoul(hex.substr(i, 2), nullptr, 16)));
    return f;
}

int main(int argc, char** argv) {
    assert(LACF::start());
    std::string text;
    Frame f, g;
    uint8_t cap[4];
    assert(LACF::capability(1, 7, 125000, 5, 2, 434100000, cap));
    if (argc == 2 && std::string(argv[1]) == "corpus") {
        std::string line;
        size_t count = 0, rejected = 0, mismatch = 0;
        while (std::getline(std::cin, line)) {
            if (!line.empty() && line.back() == '\r') line.pop_back();
            if (line.empty()) continue;
            ++count;
            if (!TrackerLacf::originate(line, f)) ++rejected;
            else if (!TrackerLacf::receive(f.data(), f.size(), text) || text != line) ++mismatch;
        }
        std::cout << count << " packets, " << rejected << " refused, " << mismatch << " different\n";
        return !count || rejected || mismatch;
    }
    if (argc == 3) {
        const std::string action(argv[1]);
        if (action == "encode" || action == "beacon") {
            if (!TrackerLacf::originate(argv[2], f, action == "beacon" ? cap : nullptr)) return 1;
            std::cout << LACF::hex(f.data(), f.size()) << '\n';
        } else {
            f = unhex(argv[2]);
            if (action != "decode" || !TrackerLacf::receive(f.data(), f.size(), text)) return 1;
            std::cout << text << '\n';
        }
        return 0;
    }

    // Over-the-air anchors from the iGate bench, 2026-12-15.
    const std::string t = "F4MLV-2>APLRG1,WIDE1-1:>LACF3 TEST CAP A";
    assert(TrackerLacf::originate(t, f, cap));
    assert(f == unhex("3cff0310822966f0700009802024840006bf3e4c414346332054455354204341502041"));
    assert(TrackerLacf::receive(f.data(), f.size(), text) && text == t);
    assert(TrackerLacf::repeat(f, "F4MLV-2>APLRG1,GENATX*:>LACF3 TEST CAP A", "GENATX", g));
    assert(g == unhex("3cff0310822966f07000a02b8a8578802024840006bf3e4c414346332054455354204341502041"));
    assert(!TrackerLacf::repeat(f, t, "GENATX", g) && g.empty());
    f.back() ^= 1;
    assert(!TrackerLacf::receive(f.data(), f.size(), text) && text.empty());
    assert(!TrackerLacf::repeat(f, "F4MLV-2>APLRG1,GENATX*:>LACF3 TEST CAP A", "GENATX", g));
    f = unhex("3cff0328822966f07000802b8a8578a00c67ea4c00b45a3e4c41434633205445535420434841494e204138481a245144082283");
    assert(TrackerLacf::receive(f.data(), f.size(), text));
    assert(text.find("F4MLV-2>APLRG1,GENATX,BALEST*:>LACF3 TEST CHAIN A{") == 0);
    assert(TrackerLacf::originate(text, g) && g == f);
    // A previous hop with an incomplete tuple is invisible in text, but
    // must still be there after moving the path marker to the Tracker.
    f = unhex("3cff032a822966f07000b02966f070110009e16c83a1ae4bc4cded325d7f0a81");
    assert(TrackerLacf::receive(f.data(), f.size(), text));
    assert(text == "F4MLV-2>APLRG1,F4MLV-16*,WIDE2-1:>TEST RXT");
    assert(TrackerLacf::repeat(f, "F4MLV-2>APLRG1,F4MLV-16,GENATX*:>TEST RXT", "GENATX", g));
    assert(g == unhex("3cff032a822966f07000902966f070a02b8a85780009e16c83a1ae4bc4cded325d7f0a81"));
    assert(TrackerLacf::receive(g.data(), g.size(), text));
    assert(text == "F4MLV-2>APLRG1,F4MLV-16,GENATX*:>TEST RXT");

    for (const char* packet : {"F4MLV-7>APLVGL,WIDE1-1:>OK",
         "F4MLV-7>APLVGL,WIDE1-1:!4251.00N/00135.00E>LoRa APRS iGate on the hill TEST",
         "F4MLV-7>APLVGL,WIDE1-1::F4MLV-2  :ack31"}) {
        assert(TrackerLacf::originate(packet, f));
        assert(TrackerLacf::receive(f.data(), f.size(), text) && text == packet);
    }
    std::cout << "Tracker LACF dev.2 OK\n";
}
