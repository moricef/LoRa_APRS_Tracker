#include "rx_frame_utils.h"
#include <gtest/gtest.h>

using RxFrameUtils::parse;

TEST(RxFrameParse, DirectFrame) {
    auto rx = parse("F4MLV-7>APLRT1,WIDE1-1:!4300.00N/00130.00E>");
    EXPECT_TRUE(rx.hasPath);
    EXPECT_STREQ(rx.path.c_str(), "APLRT1,WIDE1-1");
    EXPECT_TRUE(rx.isDirect);
    EXPECT_TRUE(rx.hasSender);
    EXPECT_STREQ(rx.sender.c_str(), "F4MLV-7");
    EXPECT_STREQ(rx.rfTransmitter.c_str(), "F4MLV-7");
}

TEST(RxFrameParse, RelayedByExplicitCallsign) {
    auto rx = parse("F6DEV-13>APWX,F4MLV-10*,WIDE2-1:!4259.61N/00117.22E_");
    EXPECT_FALSE(rx.isDirect);
    EXPECT_STREQ(rx.sender.c_str(), "F6DEV-13");
    EXPECT_STREQ(rx.rfTransmitter.c_str(), "F4MLV-10");
}

TEST(RxFrameParse, LastExplicitRepeaterWins) {
    auto rx = parse("F1ZVN>APLRG1,F6ZDD-10*,F4MLV-10*:=L8y:fNwX]# !G");
    EXPECT_STREQ(rx.rfTransmitter.c_str(), "F4MLV-10");
}

TEST(RxFrameParse, AliasOnlyRelayGivesUnknownTransmitter) {
    auto rx = parse("F4KOL-4>APLRG1,WIDE1*,WIDE2-1:=L8P#@Nq(pa !G");
    EXPECT_FALSE(rx.isDirect);
    EXPECT_STREQ(rx.rfTransmitter.c_str(), "?");
}

TEST(RxFrameParse, TraceAliasIsNotATransmitter) {
    auto rx = parse("F4KOL-4>APLRG1,F5ZWO-1*,TRACE2*:>status");
    EXPECT_STREQ(rx.rfTransmitter.c_str(), "F5ZWO-1");
}

TEST(RxFrameParse, ColonInPayloadDoesNotExtendPath) {
    auto rx = parse("F4MLV-10>APLRG1,WIDE2-1::F4MLV-10 :EQNS.0,0.01,0");
    EXPECT_STREQ(rx.path.c_str(), "APLRG1,WIDE2-1");
    EXPECT_TRUE(rx.isDirect);
    EXPECT_STREQ(rx.sender.c_str(), "F4MLV-10");
}

TEST(RxFrameParse, NoPathSeparatorMeansNoSenderNoPath) {
    auto rx = parse("garbage without separators");
    EXPECT_FALSE(rx.hasPath);
    EXPECT_FALSE(rx.hasSender);
    EXPECT_TRUE(rx.isDirect);
}

TEST(RxFrameParse, LeadingGreaterThanGivesNoSender) {
    auto rx = parse(">APLRG1:payload");
    EXPECT_TRUE(rx.hasPath);
    EXPECT_FALSE(rx.hasSender);
}

TEST(RxFrameParse, MissingColonKeepsSenderWithoutPath) {
    auto rx = parse("F4MLV-7>APLRT1,WIDE1-1");
    EXPECT_FALSE(rx.hasPath);
    EXPECT_TRUE(rx.hasSender);
    EXPECT_STREQ(rx.sender.c_str(), "F4MLV-7");
    EXPECT_STREQ(rx.rfTransmitter.c_str(), "F4MLV-7");
}

TEST(RxFrameParse, ColonBeforeGreaterThanUsesArduinoSubstringRules) {
    // Arduino substring() swaps reversed bounds: the "path" is then the text
    // between ':' and '>' inclusive of ':'. Locks the current behaviour.
    auto rx = parse("AB:CD>EF");
    EXPECT_TRUE(rx.hasPath);
    EXPECT_STREQ(rx.path.c_str(), ":CD>");
    EXPECT_STREQ(rx.sender.c_str(), "AB:CD");
}

TEST(RxFrameParse, EmptyRepeatedSegmentFallsBackToUnknown) {
    auto rx = parse("F4MLV-7>APLRT1,*:payload");
    EXPECT_FALSE(rx.isDirect);
    EXPECT_STREQ(rx.rfTransmitter.c_str(), "?");
}

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
