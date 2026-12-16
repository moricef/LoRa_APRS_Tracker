#include "digi_utils.h"
#include <gtest/gtest.h>

using DigiUtils::aliasAlreadyUsed;

static const char* HDR = "\x3c\xff\x01";

TEST(DigiAliasUsed, FreeAliasIsNotUsed) {
    EXPECT_FALSE(aliasAlreadyUsed(String(HDR) + "F4MLV-7>APLRT1,WIDE1-1:!4300.00N", "WIDE1-1"));
}

TEST(DigiAliasUsed, UsedAliasIsDetected) {
    EXPECT_TRUE(aliasAlreadyUsed(String(HDR) + "F4MLV-7>APLRT1,WIDE1-1*:!4300.00N", "WIDE1-1"));
}

TEST(DigiAliasUsed, UsedAndFreeFormsTogetherAreDetected) {
    EXPECT_TRUE(aliasAlreadyUsed(String(HDR) + "F4MLV-7>APLRT1,WIDE1-1*,WIDE1-1:payload", "WIDE1-1"));
}

TEST(DigiAliasUsed, UsedFormInPayloadIsIgnored) {
    EXPECT_FALSE(aliasAlreadyUsed(String(HDR) + "F4MLV-7>APLRT1,WIDE1-1:>status WIDE1-1* text", "WIDE1-1"));
}

TEST(DigiAliasUsed, NoColonSearchesWholeText) {
    EXPECT_TRUE(aliasAlreadyUsed(String(HDR) + "F4MLV-7>APLRT1,WIDE1-1*", "WIDE1-1"));
}

TEST(DigiAliasUsed, LeadingColonSearchesWholeText) {
    // colon at index 0 is not a header separator: the whole text is searched
    EXPECT_TRUE(aliasAlreadyUsed(":WIDE1-1*", "WIDE1-1"));
}

TEST(DigiAliasUsed, OtherAliasUsedDoesNotMatch) {
    EXPECT_FALSE(aliasAlreadyUsed(String(HDR) + "F4MLV-7>APLRT1,WIDE2-1*:payload", "WIDE1-1"));
}

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
