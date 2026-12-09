# OpenFPV Rebase Guide

This document describes how to maintain OpenFPV features when rebasing onto new Betaflight releases.

## Overview

OpenFPV is designed for minimal upstream impact. All core logic lives in self-contained modules under `src/main/osd/openfpv/`. The integration requires only small, well-defined hooks into existing Betaflight files.

## Branch Strategy

Recommended approach for maintainability:

```
upstream/master (betaflight/betaflight)
    ↓
master (your fork, tracks upstream)
    ↓
openfpv/main (feature branch with OpenFPV changes)
```

When a new Betaflight release is tagged:
1. Update `master` to track the new release tag
2. Rebase `openfpv/main` onto the updated `master`
3. Resolve conflicts using this guide
4. Test builds and functionality

## Files Modified

### Core OpenFPV Module (No Upstream Conflicts Expected)

These files are entirely new and should never conflict:

- `src/main/osd/openfpv/openfpv_motor.c` - Motor output calculation and headroom logic
- `src/main/osd/openfpv/openfpv_motor.h` - Public API for motor OSD elements
- `docs/openfpv/REBASE.md` - This file

### Minimal Upstream Hooks (Rebase Points)

These files require small, localized changes. When rebasing, re-apply these modifications:

#### 1. `src/main/pg/pg_ids.h`

**Why:** Allocate a unique parameter group ID for OpenFPV motor configuration.

**Change:** Add one `#define` after the last Betaflight PG ID:

```c
#define PG_MAVLINK_GCS_CONFIG       572
#define PG_OPENFPV_MOTOR_CONFIG     573  // <-- Add this line
```

**Rebase Strategy:** If the last PG ID number has changed, use the next available number. Never reuse an existing ID.

---

#### 2. `src/main/osd/osd.h`

**Why:** Register new OSD element enum values.

**Change:** Add two enum entries just before `OSD_ITEM_COUNT`:

```c
#ifdef USE_PITOT
    OSD_AIRSPEED,
#endif

#ifdef USE_OSD_OPENFPV
    OSD_MOTOR_OUTPUT,           // Per-motor output percentage
    OSD_MOTOR_HEADROOM,         // Motor headroom (upper/lower)
#endif

    OSD_ITEM_COUNT // MUST BE LAST
```

**Rebase Strategy:** Always add immediately before `OSD_ITEM_COUNT`. Never change the order of existing elements.

---

#### 3. `src/main/osd/osd_elements.c`

**Why:** Register drawing functions and display order for new OSD elements.

**Changes (3 locations):**

a) Add drawing functions after `osdElementMotorDiagnostics()`:

```c
static void osdElementMotorDiagnostics(osdElementParms_t *element)
{
    // ... existing code ...
}

#ifdef USE_OSD_OPENFPV
#include "osd/openfpv/openfpv_motor.h"

static void osdElementMotorOutput(osdElementParms_t *element)
{
    // ... OpenFPV motor output rendering ...
}

static void osdElementMotorHeadroom(osdElementParms_t *element)
{
    // ... OpenFPV headroom rendering ...
}
#endif // USE_OSD_OPENFPV
```

b) Register in `osdElementDrawFunction[]` array:

```c
#ifdef USE_PITOT
    [OSD_AIRSPEED]                = osdElementAirspeed,
#endif
#ifdef USE_OSD_OPENFPV
    [OSD_MOTOR_OUTPUT]            = osdElementMotorOutput,
    [OSD_MOTOR_HEADROOM]          = osdElementMotorHeadroom,
#endif
};
```

c) Add to display order list:

```c
    OSD_MOTOR_DIAG,
#ifdef USE_OSD_OPENFPV
    OSD_MOTOR_OUTPUT,
    OSD_MOTOR_HEADROOM,
#endif
#ifdef USE_ACC
    OSD_FLIP_ARROW,
#endif
```

**Rebase Strategy:** Keep these additions near related motor elements. If `osdElementMotorDiagnostics` moves, follow it.

---

#### 4. `src/main/osd/osd.c`

**Why:** Call OpenFPV update function at OSD rate and initialize the module.

**Changes (3 locations):**

a) Add include after `osd_warnings.h`:

```c
#include "osd/osd_warnings.h"
#ifdef USE_OSD_OPENFPV
#include "osd/openfpv/openfpv_motor.h"
#endif
```

b) Call update in `OSD_STATE_UPDATE_CANVAS` case:

```c
case OSD_STATE_UPDATE_CANVAS:
    if (resumeRefreshAt) {
        osdState = OSD_STATE_TRANSFER;
        break;
    }

#ifdef USE_OSD_OPENFPV
    // Update OpenFPV motor data snapshot at OSD rate
    openfpvMotorUpdate();
#endif
```

c) Call init at end of `osdInit()` function:

```c
#ifdef USE_OSD_OPENFPV
    openfpvMotorInit();
#endif
}
```

**Rebase Strategy:** The update call should stay in `OSD_STATE_UPDATE_CANVAS` before element rendering. The init call should stay at the end of `osdInit()`.

---

#### 5. `src/main/cli/settings.c`

**Why:** Expose OSD element positions and OpenFPV settings to CLI.

**Change:** Add settings just before `#endif // end of #ifdef USE_OSD`:

```c
#ifdef USE_PITOT
    { "osd_airspeed", ... },
#endif

#ifdef USE_OSD_OPENFPV
    { "osd_motor_output_pos",    VAR_UINT16  | MASTER_VALUE, .config.minmaxUnsigned = { 0, OSD_POSCFG_MAX }, PG_OSD_ELEMENT_CONFIG, offsetof(osdElementConfig_t, item_pos[OSD_MOTOR_OUTPUT]) },
    { "osd_motor_headroom_pos",  VAR_UINT16  | MASTER_VALUE, .config.minmaxUnsigned = { 0, OSD_POSCFG_MAX }, PG_OSD_ELEMENT_CONFIG, offsetof(osdElementConfig_t, item_pos[OSD_MOTOR_HEADROOM]) },
    { "openfpv_headroom_threshold", VAR_UINT8  | MASTER_VALUE, .config.minmaxUnsigned = { 0, 100 }, PG_OPENFPV_MOTOR_CONFIG, offsetof(openfpvMotorConfig_t, headroom_warning_threshold) },
    { "openfpv_headroom_hysteresis", VAR_UINT8  | MASTER_VALUE, .config.minmaxUnsigned = { 0, 100 }, PG_OPENFPV_MOTOR_CONFIG, offsetof(openfpvMotorConfig_t, headroom_hysteresis) },
    { "openfpv_headroom_dwell_ms", VAR_UINT8  | MASTER_VALUE, .config.minmaxUnsigned = { 0, 250 }, PG_OPENFPV_MOTOR_CONFIG, offsetof(openfpvMotorConfig_t, headroom_dwell_ms) },
#endif // USE_OSD_OPENFPV

#endif // end of #ifdef USE_OSD
```

**Rebase Strategy:** Keep at the end of the OSD settings section.

---

#### 6. `src/main/cms/cms_menu_osd.c`

**Why:** Add menu entries for OSD configurator.

**Change:** Add entries near `MOTOR DIAGNOSTIC`:

```c
    {"MOTOR DIAGNOSTIC",   OME_VISIBLE | DYNAMIC, NULL, &osdConfig_item_pos[OSD_MOTOR_DIAG]},
#ifdef USE_OSD_OPENFPV
    {"MOTOR OUTPUT",       OME_VISIBLE | DYNAMIC, NULL, &osdConfig_item_pos[OSD_MOTOR_OUTPUT]},
    {"MOTOR HEADROOM",     OME_VISIBLE | DYNAMIC, NULL, &osdConfig_item_pos[OSD_MOTOR_HEADROOM]},
#endif
```

**Rebase Strategy:** Keep near related motor menu items.

---

#### 7. `mk/source.mk`

**Why:** Include new source files in the build.

**Change:** Add after `osd_warnings.c`:

```make
            osd/osd_warnings.c \
            osd/openfpv/openfpv_motor.c \
            sensors/barometer.c \
```

**Rebase Strategy:** Keep in the OSD section of SIZE_OPTIMISED_SRC.

---

## Rebase Checklist

When rebasing onto a new Betaflight release:

- [ ] Verify all 7 upstream files still exist at expected locations
- [ ] Re-apply each modification listed above
- [ ] Check if `OSD_ITEM_COUNT` or parameter group IDs have shifted
- [ ] Build for at least one F4, F7, H7, and SITL target
- [ ] Run unit tests: `make test`
- [ ] Verify motors tab numbering matches OSD display
- [ ] Test with DShot, PWM, and motor output limits enabled
- [ ] Confirm elements are OFF by default
- [ ] Check that disarmed state shows "OFF"
- [ ] Validate warning threshold and hysteresis behavior

## Conflict Resolution

If upstream changes conflict with OpenFPV hooks:

1. **Enum additions:** If new OSD elements were added before `OSD_ITEM_COUNT`, re-add OpenFPV elements at the new end position.
2. **Function moves:** If `osdElementMotorDiagnostics` relocated, follow it and re-add OpenFPV functions nearby.
3. **State machine changes:** If OSD update flow restructured, find the new canvas update entry point and re-add `openfpvMotorUpdate()`.
4. **Build system changes:** If `mk/source.mk` structure changed, ensure `openfpv_motor.c` is in the size-optimized section.

## Testing After Rebase

Minimal validation:

```bash
# Build representative targets
make TARGET=STM32F405
make TARGET=STM32F7X2
make TARGET=STM32H730
make TARGET=SITL

# Run unit tests
make test

# Check new feature is gated by USE_OSD_OPENFPV
grep -r "USE_OSD_OPENFPV" src/main/
```

## Notes

- OpenFPV is OFF by default (runtime and element positions)
- No changes to PID, gyro, mixer, arming, or failsafe
- Read-only snapshot of motor outputs; no blocking operations
- All computations run at OSD rate (~10-20 Hz), never in PID loop
- 3D mode and unknown endpoints disable the feature automatically
- Motor numbering matches Betaflight Configurator's Motors tab

## Questions or Issues

If you encounter rebase problems not covered here:

1. Check if Betaflight refactored the OSD system (look for major version changes)
2. Review upstream commit messages for OSD-related changes
3. Test with feature disabled (`USE_OSD_OPENFPV` undefined) to isolate issues
4. Ensure no unintended side effects on standard OSD elements

---

**Last Updated:** 2024-12-09 (Betaflight master @ commit unknown)
