/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>

extern "C" {
    #include "platform.h"

    #define USE_OSD_OPENFPV

    #include "common/time.h"
    #include "common/maths.h"

    #include "drivers/time.h"

    #include "flight/mixer.h"

    #include "fc/runtime_config.h"

    #include "pg/pg.h"
    #include "pg/pg_ids.h"

    #include "osd/openfpv/openfpv_motor.h"

    PG_REGISTER(openfpvMotorConfig_t, openfpvMotorConfig, PG_OPENFPV_MOTOR_CONFIG, 0);
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

// Mock global variables
float motor[MAX_SUPPORTED_MOTORS];
uint8_t systemState = 0;

// Mock functions
extern "C" {

timeUs_t micros(void)
{
    return 0;
}

uint8_t getMotorCount(void)
{
    return 4; // Quad by default
}

float getMotorOutputLow(void)
{
    return 1000.0f;
}

float getMotorOutputHigh(void)
{
    return 2000.0f;
}

bool areMotorsRunning(void)
{
    return ARMING_FLAG(ARMED);
}

} // extern "C"

class OpenfpvMotorTest : public ::testing::Test
{
protected:
    virtual void SetUp()
    {
        // Initialize config with defaults
        pgResetFn_openfpvMotorConfig(&openfpvMotorConfigMutable()->writable);

        // Clear motor values
        memset(motor, 0, sizeof(motor));

        // Reset system state
        systemState = 0;

        // Initialize module
        openfpvMotorInit();
    }
};

TEST_F(OpenfpvMotorTest, TestDisarmedReturnsInvalid)
{
    // When disarmed, all motors should return -1
    ENABLE_ARMING_FLAG(ARMED);
    DISABLE_ARMING_FLAG(ARMED);

    openfpvMotorUpdate();

    for (int i = 0; i < 4; i++) {
        EXPECT_EQ(-1, openfpvMotorGetPercentage(i));
    }

    uint8_t upper, lower;
    EXPECT_FALSE(openfpvMotorGetHeadroom(&upper, &lower));
}

TEST_F(OpenfpvMotorTest, TestMotorPercentageNormalization)
{
    // Arm the system
    ENABLE_ARMING_FLAG(ARMED);

    // Set motor values: 1000 (0%), 1500 (50%), 2000 (100%), 1250 (25%)
    motor[0] = 1000.0f;
    motor[1] = 1500.0f;
    motor[2] = 2000.0f;
    motor[3] = 1250.0f;

    openfpvMotorUpdate();

    EXPECT_EQ(0, openfpvMotorGetPercentage(0));
    EXPECT_EQ(50, openfpvMotorGetPercentage(1));
    EXPECT_EQ(100, openfpvMotorGetPercentage(2));
    EXPECT_EQ(25, openfpvMotorGetPercentage(3));
}

TEST_F(OpenfpvMotorTest, TestMotorHeadroomCalculation)
{
    ENABLE_ARMING_FLAG(ARMED);

    // Motor values: min=20%, max=85%
    motor[0] = 1200.0f;  // 20%
    motor[1] = 1850.0f;  // 85%
    motor[2] = 1500.0f;  // 50%
    motor[3] = 1600.0f;  // 60%

    openfpvMotorUpdate();

    uint8_t upper, lower;
    EXPECT_TRUE(openfpvMotorGetHeadroom(&upper, &lower));

    // Upper headroom = 100 - 85 = 15%
    EXPECT_EQ(15, upper);

    // Lower headroom = min = 20%
    EXPECT_EQ(20, lower);
}

TEST_F(OpenfpvMotorTest, TestHeadroomWarningThreshold)
{
    ENABLE_ARMING_FLAG(ARMED);

    // Set threshold to 10%
    openfpvMotorConfigMutable()->writable.headroom_warning_threshold = 10;
    openfpvMotorConfigMutable()->writable.headroom_hysteresis = 2;
    openfpvMotorConfigMutable()->writable.headroom_dwell_ms = 0; // No dwell for testing

    // Safe condition: min=20%, max=70%
    motor[0] = 1200.0f;  // 20%
    motor[1] = 1700.0f;  // 70%
    motor[2] = 1500.0f;  // 50%
    motor[3] = 1600.0f;  // 60%

    openfpvMotorUpdate();
    EXPECT_FALSE(openfpvMotorHeadroomWarning());

    // Borderline condition: min=9%, max=70% (below threshold)
    motor[0] = 1090.0f;  // 9%
    openfpvMotorUpdate();
    EXPECT_TRUE(openfpvMotorHeadroomWarning());

    // Upper headroom warning: min=20%, max=92% (upper headroom = 8%, below threshold)
    motor[0] = 1200.0f;  // 20%
    motor[1] = 1920.0f;  // 92%
    openfpvMotorUpdate();
    EXPECT_TRUE(openfpvMotorHeadroomWarning());
}

TEST_F(OpenfpvMotorTest, TestDShotEndpoints)
{
    ENABLE_ARMING_FLAG(ARMED);

    // Mock DShot-like endpoints (48-2047)
    extern float (*getMotorOutputLowPtr)(void);
    extern float (*getMotorOutputHighPtr)(void);

    static auto dshotLow = []() -> float { return 48.0f; };
    static auto dshotHigh = []() -> float { return 2047.0f; };

    getMotorOutputLowPtr = dshotLow;
    getMotorOutputHighPtr = dshotHigh;

    // Mid-range value
    float midValue = 48.0f + (2047.0f - 48.0f) * 0.5f;
    motor[0] = midValue;
    motor[1] = midValue;
    motor[2] = midValue;
    motor[3] = midValue;

    openfpvMotorUpdate();

    // Should be approximately 50%
    int8_t pct = openfpvMotorGetPercentage(0);
    EXPECT_GE(pct, 49);
    EXPECT_LE(pct, 51);

    // Restore defaults
    getMotorOutputLowPtr = nullptr;
    getMotorOutputHighPtr = nullptr;
}

TEST_F(OpenfpvMotorTest, TestMotorOutputLimit)
{
    ENABLE_ARMING_FLAG(ARMED);

    // Mock output limit reducing range to 1000-1800 (80% of normal)
    extern float (*getMotorOutputHighPtr)(void);
    static auto limitedHigh = []() -> float { return 1800.0f; };
    getMotorOutputHighPtr = limitedHigh;

    // Value at 90% of limited range
    motor[0] = 1000.0f + (1800.0f - 1000.0f) * 0.9f;  // 1720
    motor[1] = motor[0];
    motor[2] = motor[0];
    motor[3] = motor[0];

    openfpvMotorUpdate();

    int8_t pct = openfpvMotorGetPercentage(0);
    EXPECT_GE(pct, 89);
    EXPECT_LE(pct, 91);

    // Restore default
    getMotorOutputHighPtr = nullptr;
}

TEST_F(OpenfpvMotorTest, TestInvalidEndpoints)
{
    ENABLE_ARMING_FLAG(ARMED);

    // Mock invalid endpoints (low >= high)
    extern float (*getMotorOutputLowPtr)(void);
    extern float (*getMotorOutputHighPtr)(void);

    static auto invalidLow = []() -> float { return 2000.0f; };
    static auto invalidHigh = []() -> float { return 1000.0f; };

    getMotorOutputLowPtr = invalidLow;
    getMotorOutputHighPtr = invalidHigh;

    motor[0] = 1500.0f;
    motor[1] = 1500.0f;
    motor[2] = 1500.0f;
    motor[3] = 1500.0f;

    openfpvMotorUpdate();

    // Should return invalid
    for (int i = 0; i < 4; i++) {
        EXPECT_EQ(-1, openfpvMotorGetPercentage(i));
    }

    uint8_t upper, lower;
    EXPECT_FALSE(openfpvMotorGetHeadroom(&upper, &lower));

    // Restore defaults
    getMotorOutputLowPtr = nullptr;
    getMotorOutputHighPtr = nullptr;
}

TEST_F(OpenfpvMotorTest, TestClampingAtLimits)
{
    ENABLE_ARMING_FLAG(ARMED);

    // Values outside the range should be clamped to 0-100%
    motor[0] = 900.0f;   // Below low endpoint
    motor[1] = 2100.0f;  // Above high endpoint
    motor[2] = 1000.0f;  // Exactly at low
    motor[3] = 2000.0f;  // Exactly at high

    openfpvMotorUpdate();

    EXPECT_EQ(0, openfpvMotorGetPercentage(0));    // Clamped to 0%
    EXPECT_EQ(100, openfpvMotorGetPercentage(1));  // Clamped to 100%
    EXPECT_EQ(0, openfpvMotorGetPercentage(2));    // Exactly 0%
    EXPECT_EQ(100, openfpvMotorGetPercentage(3));  // Exactly 100%
}

// Function pointer mocks (for endpoint override tests)
extern "C" {
float (*getMotorOutputLowPtr)(void) = nullptr;
float (*getMotorOutputHighPtr)(void) = nullptr;

float getMotorOutputLow(void)
{
    if (getMotorOutputLowPtr) {
        return getMotorOutputLowPtr();
    }
    return 1000.0f;
}

float getMotorOutputHigh(void)
{
    if (getMotorOutputHighPtr) {
        return getMotorOutputHighPtr();
    }
    return 2000.0f;
}
}
