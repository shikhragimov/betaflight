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

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "pg/pg.h"

#ifdef USE_OSD_OPENFPV

// OpenFPV motor output and headroom OSD elements
// All logic is self-contained in this module to minimize upstream changes

typedef struct openfpvMotorConfig_s {
    uint8_t headroom_warning_threshold;  // Warning threshold percentage for motor headroom (0-100, default 5)
    uint8_t headroom_hysteresis;         // Hysteresis percentage to prevent warning flicker (0-100, default 2)
    uint8_t headroom_dwell_ms;           // Dwell time in ms before showing/hiding warning (0-250, default 100)
} openfpvMotorConfig_t;

PG_DECLARE(openfpvMotorConfig_t, openfpvMotorConfig);

// Motor output percentage calculation
// Returns percentage (0-100) of the active command range, or -1 if disabled/invalid
// Disables for: disarmed, 3D mode, unknown endpoints
int8_t openfpvMotorGetPercentage(uint8_t motorIndex);

// Motor headroom calculation
// Returns true if headroom data is valid and fills in upper/lower percentages
// upper = 100 - max(all motor %), lower = min(all motor %)
bool openfpvMotorGetHeadroom(uint8_t *upperPercent, uint8_t *lowerPercent);

// Check if motor headroom warning should be shown
// Uses configured threshold with hysteresis and dwell time
bool openfpvMotorHeadroomWarning(void);

// Update function - call at OSD rate (~10-20 Hz)
// Takes read-only snapshot of motor outputs for display
void openfpvMotorUpdate(void);

// Initialize module
void openfpvMotorInit(void);

// OSD element rendering functions (called from osd_elements.c)
// These format motor data into displayBuff according to OSD layout
// Note: motorPairIndex selects which motor pair to display (0=M1-M2, 1=M3-M4, etc.)
void openfpvRenderMotorOutput(char *displayBuff, uint8_t motorPairIndex);
void openfpvRenderMotorHeadroom(char *displayBuff);

#endif // USE_OSD_OPENFPV
