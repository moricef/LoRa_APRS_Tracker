#include "power_save_rules.h"
#include <gtest/gtest.h>

using namespace POWER_Save;

// Device at rest: screen dimmed, radios off, on battery.
static BlockerInputs idle() {
    BlockerInputs in;
    in.screenDimmed = true;
    return in;
}

TEST(PowerSaveRules, IdleDeviceMaySlowDown) {
    EXPECT_EQ(decideBlocker(idle()), BLK_COUNT);
}

TEST(PowerSaveRules, DisabledWinsOverEverything) {
    BlockerInputs in = idle();
    in.enabled = false;
    in.externallyPowered = true;
    EXPECT_EQ(decideBlocker(in), BLK_DISABLED);
}

TEST(PowerSaveRules, BoardWithoutLvglNeverSlowsDown) {
    BlockerInputs in = idle();
    in.hasLvglUi = false;
    EXPECT_EQ(decideBlocker(in), BLK_DISABLED);
}

TEST(PowerSaveRules, ScreenOnBlocks) {
    BlockerInputs in = idle();
    in.screenDimmed = false;
    in.externallyPowered = true;
    EXPECT_EQ(decideBlocker(in), BLK_SCREEN_ON);
}

TEST(PowerSaveRules, BleClientBlocksBeforeWifi) {
    BlockerInputs in = idle();
    in.bleClientConnected = true;
    in.wifiUserDisabled = false;
    EXPECT_EQ(decideBlocker(in), BLK_BLE_CLIENT);
}

TEST(PowerSaveRules, WifiEnabledOrConnectedBlocks) {
    BlockerInputs on = idle();
    on.wifiUserDisabled = false;
    EXPECT_EQ(decideBlocker(on), BLK_WIFI_ON);

    BlockerInputs connected = idle();
    connected.wifiConnected = true;
    EXPECT_EQ(decideBlocker(connected), BLK_WIFI_ON);
}

TEST(PowerSaveRules, AwakeBluetoothBlocksAsleepDoesNot) {
    BlockerInputs awake = idle();
    awake.bluetoothActive = true;
    EXPECT_EQ(decideBlocker(awake), BLK_BLE_ON);

    BlockerInputs asleep = idle();
    asleep.bluetoothActive = true;
    asleep.bleSleeping = true;
    EXPECT_EQ(decideBlocker(asleep), BLK_COUNT);
}

TEST(PowerSaveRules, ExternalPowerBlocksLast) {
    BlockerInputs in = idle();
    in.externallyPowered = true;
    EXPECT_EQ(decideBlocker(in), BLK_EXTERNAL_POWER);
}

TEST(PowerSaveRules, PendingTransmissionBlocks) {
    BlockerInputs in = idle();
    in.txPending = true;
    EXPECT_EQ(decideBlocker(in), BLK_TX);
}

TEST(PowerSaveRules, ExternalPowerIsReportedBeforeTransmission) {
    BlockerInputs in = idle();
    in.externallyPowered = true;
    in.txPending = true;
    EXPECT_EQ(decideBlocker(in), BLK_EXTERNAL_POWER);
}

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
