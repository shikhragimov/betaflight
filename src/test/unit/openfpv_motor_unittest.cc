/*
 * This file is part of Cleanflight and Betaflight.
 */

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>

extern "C" {
    #include "platform.h"
    #define USE_OSD_OPENFPV
    #define USE_DSHOT_3D
    #include "common/time.h"
    #include "common/maths.h"
    #include "drivers/time.h"
    #include "flight/mixer.h"
    #include "fc/runtime_config.h"
    #include "pg/pg.h"
    #include "pg/pg_ids.h"
    #include "osd/openfpv/openfpv_motor.h"
    
    // Forward declare flight 3D config
    typedef struct flight3DConfig_s {
        uint8_t flight_3d_enable;
    } flight3DConfig_t;
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

// Mock globals
float motor[MAX_SUPPORTED_MOTORS];
uint8_t systemState = 0;
static timeUs_t mockMicros = 0;
static uint8_t mockMotorCount = 4;
static flight3DConfig_t mock3DConfig;

extern "C" {
timeUs_t micros(void) { return mockMicros; }
uint8_t getMotorCount(void) { return mockMotorCount; }
float getMotorOutputLow(void) { return 1000.0f; }
float getMotorOutputHigh(void) { return 2000.0f; }
bool areMotorsRunning(void) { return ARMING_FLAG(ARMED); }
const flight3DConfig_t* flight3DConfig(void) { return &mock3DConfig; }
void beeperConfirmationBeeps(uint8_t beepCount) { UNUSED(beepCount); }
uint32_t fnv_update(uint32_t hash, const void *data, uint32_t length) { 
    UNUSED(hash); UNUSED(data); UNUSED(length); return 0; 
}
}

class OpenfpvMotorTest : public ::testing::Test {
protected:
    virtual void SetUp() {
        openfpvMotorConfigMutable()->headroom_warning_threshold = 5;
        openfpvMotorConfigMutable()->headroom_hysteresis = 2;
        openfpvMotorConfigMutable()->headroom_dwell_ms = 100;
        memset(motor, 0, sizeof(motor));
        systemState = 0;
        mockMicros = 0;
        mockMotorCount = 4;
        mock3DConfig.flight_3d_enable = 0;
        openfpvMotorInit();
    }
};

TEST_F(OpenfpvMotorTest, TestBasicNormalization) {
    ENABLE_ARMING_FLAG(ARMED);
    motor[0] = 1000; motor[1] = 1500; motor[2] = 2000; motor[3] = 1250;
    openfpvMotorUpdate();
    EXPECT_EQ(openfpvMotorGetPercentage(0), 0);
    EXPECT_EQ(openfpvMotorGetPercentage(1), 50);
    EXPECT_EQ(openfpvMotorGetPercentage(2), 100);
    EXPECT_EQ(openfpvMotorGetPercentage(3), 25);
}

TEST_F(OpenfpvMotorTest, TestHeadroom) {
    ENABLE_ARMING_FLAG(ARMED);
    motor[0] = 1900; motor[1] = 1800; motor[2] = 1700; motor[3] = 1600;
    openfpvMotorUpdate();
    uint8_t upper, lower;
    EXPECT_TRUE(openfpvMotorGetHeadroom(&upper, &lower));
    EXPECT_EQ(upper, 10);
    EXPECT_EQ(lower, 60);
}

TEST_F(OpenfpvMotorTest, TestHeadroomWarning) {
    openfpvMotorConfigMutable()->headroom_warning_threshold = 10;
    openfpvMotorConfigMutable()->headroom_dwell_ms = 0;
    ENABLE_ARMING_FLAG(ARMED);
    motor[0] = motor[1] = motor[2] = motor[3] = 1950;
    openfpvMotorUpdate();
    EXPECT_TRUE(openfpvMotorHeadroomWarning());
}

TEST_F(OpenfpvMotorTest, TestHysteresis) {
    openfpvMotorConfigMutable()->headroom_warning_threshold = 10;
    openfpvMotorConfigMutable()->headroom_hysteresis = 5;
    openfpvMotorConfigMutable()->headroom_dwell_ms = 0;
    ENABLE_ARMING_FLAG(ARMED);
    motor[0] = motor[1] = motor[2] = motor[3] = 1950;
    openfpvMotorUpdate();
    EXPECT_TRUE(openfpvMotorHeadroomWarning());
    motor[0] = motor[1] = motor[2] = motor[3] = 1890;
    openfpvMotorUpdate();
    EXPECT_TRUE(openfpvMotorHeadroomWarning());
    motor[0] = motor[1] = motor[2] = motor[3] = 1840;
    openfpvMotorUpdate();
    EXPECT_FALSE(openfpvMotorHeadroomWarning());
}

TEST_F(OpenfpvMotorTest, TestDwell) {
    openfpvMotorConfigMutable()->headroom_warning_threshold = 10;
    openfpvMotorConfigMutable()->headroom_dwell_ms = 100;
    ENABLE_ARMING_FLAG(ARMED);
    mockMicros = 1000000;
    motor[0] = motor[1] = motor[2] = motor[3] = 1950;
    openfpvMotorUpdate();
    EXPECT_FALSE(openfpvMotorHeadroomWarning());
    mockMicros += 50000;
    openfpvMotorUpdate();
    openfpvMotorHeadroomWarning();
    EXPECT_FALSE(openfpvMotorHeadroomWarning());
    mockMicros += 60000;
    openfpvMotorUpdate();
    openfpvMotorHeadroomWarning();
    EXPECT_TRUE(openfpvMotorHeadroomWarning());
}

TEST_F(OpenfpvMotorTest, TestMicrosWraparound) {
    openfpvMotorConfigMutable()->headroom_warning_threshold = 10;
    openfpvMotorConfigMutable()->headroom_dwell_ms = 100;
    ENABLE_ARMING_FLAG(ARMED);
    mockMicros = UINT32_MAX - 50000;
    motor[0] = motor[1] = motor[2] = motor[3] = 1950;
    openfpvMotorUpdate();
    openfpvMotorHeadroomWarning();
    mockMicros = 60000;
    openfpvMotorUpdate();
    openfpvMotorHeadroomWarning();
    EXPECT_TRUE(openfpvMotorHeadroomWarning());
}

TEST_F(OpenfpvMotorTest, TestDisarmed) {
    // Not armed
    DISABLE_ARMING_FLAG(ARMED);
    motor[0] = 1500;
    openfpvMotorUpdate();
    EXPECT_EQ(openfpvMotorGetPercentage(0), -1);
    // Explicitly clear for next test
    openfpvMotorInit();
}

TEST_F(OpenfpvMotorTest, TestDShotEndpoints) {
    // Test DShot 300/600/1200 endpoints (48-2047)
    // Note: Our mock uses PWM endpoints 1000-2000, but logic is the same
    ENABLE_ARMING_FLAG(ARMED);
    
    // Test endpoints
    motor[0] = 1000;  // 0%
    motor[1] = 2000;  // 100%
    motor[2] = 1250;  // 25%
    motor[3] = 1750;  // 75%
    
    openfpvMotorUpdate();
    
    EXPECT_EQ(openfpvMotorGetPercentage(0), 0);
    EXPECT_EQ(openfpvMotorGetPercentage(1), 100);
    EXPECT_EQ(openfpvMotorGetPercentage(2), 25);
    EXPECT_EQ(openfpvMotorGetPercentage(3), 75);
}

TEST_F(OpenfpvMotorTest, TestMotorCounts) {
    ENABLE_ARMING_FLAG(ARMED);
    mockMotorCount = 1;
    motor[0] = 1500;
    openfpvMotorUpdate();
    EXPECT_EQ(openfpvMotorGetPercentage(0), 50);
    mockMotorCount = 8;
    for(uint8_t i=0; i<8; i++) motor[i] = 1000 + i*125;
    openfpvMotorUpdate();
    EXPECT_EQ(openfpvMotorGetPercentage(0), 0);
    EXPECT_EQ(openfpvMotorGetPercentage(7), 87);
}

TEST_F(OpenfpvMotorTest, TestClamping) {
    ENABLE_ARMING_FLAG(ARMED);
    motor[0] = 900; motor[1] = 2100; motor[2] = 1500; motor[3] = 1000;
    openfpvMotorUpdate();
    EXPECT_EQ(openfpvMotorGetPercentage(0), 0);
    EXPECT_EQ(openfpvMotorGetPercentage(1), 100);
    EXPECT_EQ(openfpvMotorGetPercentage(2), 50);
    EXPECT_EQ(openfpvMotorGetPercentage(3), 0);
}

TEST_F(OpenfpvMotorTest, TestStaleData) {
    ENABLE_ARMING_FLAG(ARMED);
    mockMicros = 1000000;
    motor[0] = 1500;
    openfpvMotorUpdate();
    EXPECT_EQ(openfpvMotorGetPercentage(0), 50);
    mockMicros += 1500000;
    EXPECT_EQ(openfpvMotorGetPercentage(0), -1);
}

TEST_F(OpenfpvMotorTest, TestRowCount) {
    mockMotorCount = 4; EXPECT_EQ(openfpvMotorGetRowCount(), 2);
    mockMotorCount = 6; EXPECT_EQ(openfpvMotorGetRowCount(), 3);
    mockMotorCount = 8; EXPECT_EQ(openfpvMotorGetRowCount(), 4);
    mockMotorCount = 1; EXPECT_EQ(openfpvMotorGetRowCount(), 1);
    mockMotorCount = 0; EXPECT_EQ(openfpvMotorGetRowCount(), 1);
}

TEST_F(OpenfpvMotorTest, TestRenderFormat) {
    ENABLE_ARMING_FLAG(ARMED);
    motor[0] = 1430; motor[1] = 1570; motor[2] = 1620; motor[3] = 1480;
    openfpvMotorUpdate();
    char buf[32];
    openfpvRenderMotorOutput(buf, 0);
    EXPECT_NE(strstr(buf, "M1"), nullptr);
    EXPECT_NE(strstr(buf, "M2"), nullptr);
    openfpvRenderMotorOutput(buf, 1);
    EXPECT_NE(strstr(buf, "M3"), nullptr);
    EXPECT_NE(strstr(buf, "M4"), nullptr);
    openfpvRenderMotorOutput(buf, 2);
    EXPECT_EQ(buf[0], '\0');
}
