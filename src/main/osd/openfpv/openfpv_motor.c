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

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <math.h>

#include "platform.h"

#ifdef USE_OSD_OPENFPV

#include "build/build_config.h"

#include "common/maths.h"
#include "common/printf.h"
#include "common/time.h"

#include "drivers/time.h"

#include "flight/mixer.h"

#include "fc/runtime_config.h"

#include "pg/pg.h"
#include "pg/pg_ids.h"

#include "openfpv_motor.h"

// Default configuration
PG_REGISTER_WITH_RESET_FN(openfpvMotorConfig_t, openfpvMotorConfig, PG_OPENFPV_MOTOR_CONFIG, 0);

void pgResetFn_openfpvMotorConfig(openfpvMotorConfig_t *config)
{
    config->headroom_warning_threshold = 5;   // 5% default threshold
    config->headroom_hysteresis = 2;          // 2% hysteresis
    config->headroom_dwell_ms = 100;          // 100ms dwell time
}

// Cached motor data - updated at OSD rate, not in PID loop
typedef struct {
    int8_t motorPercent[MAX_SUPPORTED_MOTORS];
    uint8_t upperHeadroom;
    uint8_t lowerHeadroom;
    bool valid;
    timeUs_t lastUpdateTimeUs;
} openfpvMotorData_t;

static openfpvMotorData_t motorData = { .valid = false };

// Warning state tracking with hysteresis and dwell
typedef struct {
    bool warningActive;
    bool belowThreshold;
    timeUs_t stateChangeTimeUs;
} openfpvWarningState_t;

static openfpvWarningState_t warningState = { .warningActive = false };

// Check if motor outputs are in a valid, supported mode
STATIC_UNIT_TESTED bool isMotorModeSupported(void)
{
    // Don't show when disarmed
    if (!ARMING_FLAG(ARMED)) {
        return false;
    }

    // Check for 3D mode - we can't reliably normalize 3D mode endpoints
    // because the active range changes based on throttle stick position
#ifdef USE_DSHOT_3D
    if (flight3DConfig()->flight_3d_enable) {
        return false;
    }
#endif

    // Don't show if motors aren't running
    if (!areMotorsRunning()) {
        return false;
    }

    return true;
}

// Calculate motor percentage from raw motor value
// Returns -1 if invalid/disabled
STATIC_UNIT_TESTED int8_t calculateMotorPercentage(float motorValue, float outputLow, float outputHigh)
{
    // Validate endpoints
    if (outputLow >= outputHigh || outputHigh <= 0.0f) {
        return -1;
    }

    // Check for invalid motor value (NaN, Inf)
    if (!isfinite(motorValue)) {
        return -1;
    }

    // Normalize to 0-100 range
    const float range = outputHigh - outputLow;
    if (range <= 0.0f) {
        return -1;
    }

    const float normalized = (motorValue - outputLow) / range;
    
    // Check for NaN/Inf after division (defense-in-depth)
    if (!isfinite(normalized)) {
        return -1;
    }

    const int8_t percent = (int8_t)constrainf(normalized * 100.0f, 0.0f, 100.0f);

    return percent;
}

void openfpvMotorUpdate(void)
{
    motorData.lastUpdateTimeUs = micros();

    // Reset to invalid state
    motorData.valid = false;
    memset(motorData.motorPercent, -1, sizeof(motorData.motorPercent));

    // Check if we should display motor data
    if (!isMotorModeSupported()) {
        return;
    }

    // Get protocol-specific endpoints
    // These are dynamic and account for DShot, PWM, output limits, etc.
    const float outputLow = getMotorOutputLow();
    const float outputHigh = getMotorOutputHigh();

    // Validate endpoints - redundant check removed, done in calculateMotorPercentage
    // but keep for defense-in-depth since this is read-only display code
    if (outputLow >= outputHigh) {
        return;
    }

    // Calculate percentages for all motors
    const uint8_t motorCount = getMotorCount();
    if (motorCount == 0 || motorCount > MAX_SUPPORTED_MOTORS) {
        return;
    }

    int8_t minPercent = 100;
    int8_t maxPercent = 0;
    bool allValid = true;

    for (uint8_t i = 0; i < motorCount; i++) {
        const int8_t percent = calculateMotorPercentage(motor[i], outputLow, outputHigh);
        
        if (percent < 0) {
            allValid = false;
            break;
        }

        motorData.motorPercent[i] = percent;
        
        if (percent < minPercent) {
            minPercent = percent;
        }
        if (percent > maxPercent) {
            maxPercent = percent;
        }
    }

    if (allValid) {
        // Calculate headroom
        motorData.upperHeadroom = 100 - maxPercent;
        motorData.lowerHeadroom = minPercent;
        motorData.valid = true;
    }
}

int8_t openfpvMotorGetPercentage(uint8_t motorIndex)
{
    if (!motorData.valid || motorIndex >= MAX_SUPPORTED_MOTORS) {
        return -1;
    }

    // Check data staleness - warn if data is >1 second old (OSD should update at 10-20Hz)
    const timeUs_t nowUs = micros();
    const timeDelta_t ageUs = cmpTimeUs(nowUs, motorData.lastUpdateTimeUs);
    if (ageUs > 1000000) {  // 1 second
        return -1;  // Data is stale
    }

    return motorData.motorPercent[motorIndex];
}

bool openfpvMotorGetHeadroom(uint8_t *upperPercent, uint8_t *lowerPercent)
{
    if (!motorData.valid) {
        return false;
    }

    if (upperPercent) {
        *upperPercent = motorData.upperHeadroom;
    }
    if (lowerPercent) {
        *lowerPercent = motorData.lowerHeadroom;
    }

    return true;
}

bool openfpvMotorHeadroomWarning(void)
{
    if (!motorData.valid) {
        warningState.warningActive = false;
        return false;
    }

    // Cache config to avoid multiple PG lookups
    const openfpvMotorConfig_t *config = openfpvMotorConfig();
    const uint8_t threshold = config->headroom_warning_threshold;
    const uint8_t hysteresis = config->headroom_hysteresis;
    const uint16_t dwellMs = config->headroom_dwell_ms;

    // Check if we're below threshold (either upper or lower headroom)
    const bool currentlyBelowThreshold = 
        (motorData.upperHeadroom <= threshold) || 
        (motorData.lowerHeadroom <= threshold);

    const timeUs_t nowUs = micros();

    // State transition detection
    if (currentlyBelowThreshold != warningState.belowThreshold) {
        warningState.belowThreshold = currentlyBelowThreshold;
        warningState.stateChangeTimeUs = nowUs;
    }

    // Apply hysteresis: require threshold + hysteresis to clear warning
    // Guard against uint8_t overflow: cap at 100% since headroom is percentage
    bool shouldWarn = currentlyBelowThreshold;
    if (warningState.warningActive && !currentlyBelowThreshold) {
        const uint16_t clearThreshold = MIN(threshold + hysteresis, 100);
        shouldWarn = (motorData.upperHeadroom < clearThreshold) ||
                     (motorData.lowerHeadroom < clearThreshold);
    }

    // Apply dwell time using cmpTimeUs for wraparound safety
    const timeDelta_t stateTimeUs = cmpTimeUs(nowUs, warningState.stateChangeTimeUs);
    if (stateTimeUs >= dwellMs * 1000) {
        warningState.warningActive = shouldWarn;
    }

    return warningState.warningActive;
}

void openfpvMotorInit(void)
{
    memset(&motorData, 0, sizeof(motorData));
    motorData.valid = false;
    
    memset(&warningState, 0, sizeof(warningState));
    warningState.warningActive = false;
}

// OSD rendering functions - called from osd_elements.c
// Keep all formatting logic in openfpv module to minimize upstream changes

void openfpvRenderMotorOutput(char *displayBuff, uint8_t motorPairIndex)
{
    // Display per-motor output as percentages in compact format:
    // M1 43 M2 57 / M3 62 M4 48
    // Shows OFF when disarmed or unsupported modes
    // Max output: "M12100 M12100\0" = 16 chars (fits in OSD_ELEMENT_BUFFER_LENGTH = 32)
    
    const uint8_t motorCount = getMotorCount();
    
    if (motorCount == 0 || motorCount > MAX_SUPPORTED_MOTORS) {
        tfp_sprintf(displayBuff, "----");
        return;
    }
    
    // Check if any motor has valid percentage
    bool anyValid = false;
    for (uint8_t i = 0; i < motorCount; i++) {
        if (openfpvMotorGetPercentage(i) >= 0) {
            anyValid = true;
            break;
        }
    }
    
    if (!anyValid) {
        tfp_sprintf(displayBuff, "OFF");
        return;
    }
    
    // Display 2 motors per element instance
    // User places element, we show motors based on element vertical offset
    // motorPairIndex: 0=motors 0-1, 1=motors 2-3, 2=motors 4-5, etc.
    char *ptr = displayBuff;
    
    const uint8_t motorsPerPair = 2;
    // Use elemOffsetY from caller to allow multiple instances showing different motor pairs
    const uint8_t startMotor = motorPairIndex * motorsPerPair;
    
    // If this motor pair is beyond available motors, show nothing
    if (startMotor >= motorCount) {
        tfp_sprintf(displayBuff, "");
        return;
    }
    
    for (uint8_t i = 0; i < motorsPerPair && (startMotor + i) < motorCount; i++) {
        const uint8_t motorIdx = startMotor + i;
        const int8_t percent = openfpvMotorGetPercentage(motorIdx);
        
        if (i > 0) {
            *ptr++ = ' ';
        }
        
        // Motor numbering: display 1-12 for motors 0-11 (1-indexed for user display)
        *ptr++ = 'M';
        if (motorIdx < 9) {
            *ptr++ = '1' + motorIdx;
        } else {
            // For motors 9-11 (displayed as 10-12), use two digits
            *ptr++ = '1';
            *ptr++ = '0' + (motorIdx - 9);
        }
        *ptr++ = ' ';
        
        if (percent >= 0) {
            if (percent >= 100) {
                *ptr++ = '1';
                *ptr++ = '0';
                *ptr++ = '0';
            } else if (percent >= 10) {
                *ptr++ = '0' + (percent / 10);
                *ptr++ = '0' + (percent % 10);
            } else {
                *ptr++ = ' ';
                *ptr++ = '0' + percent;
            }
        } else {
            *ptr++ = '-';
            *ptr++ = '-';
        }
    }
    
    *ptr = '\0';
}

void openfpvRenderMotorHeadroom(char *displayBuff)
{
    // Display motor headroom: " H 12/05" or "!H 04/03" with warning
    // Max output: "!H100/100\0" = 10 chars (fits in OSD_ELEMENT_BUFFER_LENGTH = 32)
    
    uint8_t upperPercent = 0;
    uint8_t lowerPercent = 0;
    
    if (!openfpvMotorGetHeadroom(&upperPercent, &lowerPercent)) {
        tfp_sprintf(displayBuff, "H --/--");
        return;
    }
    
    const bool warning = openfpvMotorHeadroomWarning();
    const char warnChar = warning ? '!' : ' ';
    
    tfp_sprintf(displayBuff, "%cH%2u/%2u", warnChar, upperPercent, lowerPercent);
}

#endif // USE_OSD_OPENFPV
