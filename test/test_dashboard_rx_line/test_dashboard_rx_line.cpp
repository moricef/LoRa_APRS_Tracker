#include "dashboard_rx_line.h"
#include <gtest/gtest.h>
#include <string>

using DashboardRxLine::format;
using DashboardRxLine::safeField;

static int countHash(const String& s) {
    int n = 0;
    for (int i = 0; i < (int)s.length(); i++) if (s[i] == '#') n++;
    return n;
}

TEST(DashboardRxLine, DirectLineLayout) {
    EXPECT_STREQ(format(true, "F4MLV-7", -89, 8.0f, "F4MLV-7").c_str(),
                 "\n#4CAF50 F4MLV-7    -89     8   F4MLV-7  #");
}

TEST(DashboardRxLine, RelayedLineIsOrange) {
    EXPECT_STREQ(format(false, "W9EN-44", -84, 11.0f, "WHTANK").c_str(),
                 "\n#FF9800 W9EN-44    -84    11   WHTANK   #");
}

TEST(DashboardRxLine, LongCallsignIsCutToNineCharacters) {
    EXPECT_STREQ(format(true, "ABCDEFGHIJKL", -50, 5.0f, "X").c_str(),
                 "\n#4CAF50 ABCDEFGHI  -50     5   X        #");
}

TEST(DashboardRxLine, HashInCallsignCannotCloseTheColourTag) {
    const String line = format(true, "AB#2", -89, 8.0f, "AB#2");
    EXPECT_EQ(countHash(line), 2);
    EXPECT_STREQ(line.c_str(), "\n#4CAF50 AB?2       -89     8   AB?2     #");
}

TEST(DashboardRxLine, NonPrintableBytesAreShownAsQuestionMarks) {
    EXPECT_STREQ(safeField(String("\x01\xff\x7f" "2")).c_str(), "???2");
    EXPECT_STREQ(safeField(String("A B\n")).c_str(), "A?B?");
}

TEST(DashboardRxLine, NormalCallsignIsUnchanged) {
    EXPECT_STREQ(safeField("N7UV-13").c_str(), "N7UV-13");
}

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
