# OpenFPV Rebase Guide

## Relationship to OSD_MOTOR_DIAG

**Decision: Separate element, not an extension**

Existing `OSD_MOTOR_DIAG` displays motor levels as graphical bars using special characters (SYM_AH_BAR9_8). OpenFPV adds complementary numeric percentage display with protocol-aware normalization.

**Why separate:**
- Different data: OSD_MOTOR_DIAG uses raw motor[] values + 8-level bar mapping; OpenFPV normalizes to protocol endpoints (DShot, PWM, output limits)
- Different layout: Bars are vertical/compact; OpenFPV is `M1 43 M2 57` text format
- Independent use: Users can enable bar visualization, numeric percentages, or both
- Minimal code reuse: The motor[] array access is the only common operation

**Future:** Could extend OSD_MOTOR_DIAG with a "type 2" variant for numeric display, but that requires changing existing element semantics vs adding a clean new element.

## Core Design

All OpenFPV logic in `src/main/osd/openfpv/`:
- `openfpv_motor.c` (370 lines) - Calculation, normalization, rendering
- `openfpv_motor.h` (67 lines) - Public API

Upstream changes: **9 files, ~40 lines total** (excluding comments)

## Branch Strategy

```
upstream/master → fork/master → fork/openfpv
```

Rebase `fork/openfpv` onto new releases using this guide.

## Files Modified

### 1. `src/main/pg/pg_ids.h` (+1 line)
Add PG ID after last Betaflight ID:
```c
#define PG_MAVLINK_GCS_CONFIG       572
#define PG_OPENFPV_MOTOR_CONFIG     573
```
**On conflict:** Use next available number, never reuse.

### 2. `src/main/osd/osd.h` (+4 lines)
Add enum entries before `OSD_ITEM_COUNT`:
```c
#ifdef USE_OSD_OPENFPV
    OSD_MOTOR_OUTPUT,
    OSD_MOTOR_HEADROOM,
#endif
    OSD_ITEM_COUNT // MUST BE LAST
```
**Critical:** Never change order of existing elements.

### 3. `src/main/osd/osd_elements.c` (+11 lines)
Thin wrappers calling openfpv/ rendering functions:
```c
#ifdef USE_OSD_OPENFPV
#include "osd/openfpv/openfpv_motor.h"

static void osdElementMotorOutput(osdElementParms_t *element) {
    openfpvRenderMotorOutput(element->buff, element->item);
}
static void osdElementMotorHeadroom(osdElementParms_t *element) {
    openfpvRenderMotorHeadroom(element->buff);
}
#endif
```
Add to draw function array:
```c
#ifdef USE_OSD_OPENFPV
    [OSD_MOTOR_OUTPUT] = osdElementMotorOutput,
    [OSD_MOTOR_HEADROOM] = osdElementMotorHeadroom,
#endif
```
Add to display order list (near OSD_MOTOR_DIAG):
```c
    OSD_MOTOR_DIAG,
#ifdef USE_OSD_OPENFPV
    OSD_MOTOR_OUTPUT,
    OSD_MOTOR_HEADROOM,
#endif
```

### 4. `src/main/osd/osd.c` (+7 lines)
Include header:
```c
#ifdef USE_OSD_OPENFPV
#include "osd/openfpv/openfpv_motor.h"
#endif
```
Call update (OSD_STATE_UPDATE_CANVAS):
```c
#ifdef USE_OSD_OPENFPV
    openfpvMotorUpdate();
#endif
```
Call init (end of osdInit):
```c
#ifdef USE_OSD_OPENFPV
    openfpvMotorInit();
#endif
```

### 5. `src/main/cli/settings.c` (+8 lines)
Include header after osd headers:
```c
#ifdef USE_OSD_OPENFPV
#include "osd/openfpv/openfpv_motor.h"
#endif
```
Add settings before `#endif // USE_OSD`:
```c
#ifdef USE_OSD_OPENFPV
    { "osd_motor_output_pos", VAR_UINT16 | MASTER_VALUE, {0, OSD_POSCFG_MAX}, PG_OSD_ELEMENT_CONFIG, offsetof(osdElementConfig_t, item_pos[OSD_MOTOR_OUTPUT]) },
    { "osd_motor_headroom_pos", VAR_UINT16 | MASTER_VALUE, {0, OSD_POSCFG_MAX}, PG_OSD_ELEMENT_CONFIG, offsetof(osdElementConfig_t, item_pos[OSD_MOTOR_HEADROOM]) },
    { "openfpv_headroom_threshold", VAR_UINT8 | MASTER_VALUE, {0, 100}, PG_OPENFPV_MOTOR_CONFIG, offsetof(openfpvMotorConfig_t, headroom_warning_threshold) },
    { "openfpv_headroom_hysteresis", VAR_UINT8 | MASTER_VALUE, {0, 100}, PG_OPENFPV_MOTOR_CONFIG, offsetof(openfpvMotorConfig_t, headroom_hysteresis) },
    { "openfpv_headroom_dwell_ms", VAR_UINT8 | MASTER_VALUE, {0, 250}, PG_OPENFPV_MOTOR_CONFIG, offsetof(openfpvMotorConfig_t, headroom_dwell_ms) },
#endif
```

### 6. `src/main/cms/cms_menu_osd.c` (+4 lines)
Add menu entries near OSD_MOTOR_DIAG:
```c
#ifdef USE_OSD_OPENFPV
    {"MOTOR OUTPUT", OME_VISIBLE | DYNAMIC, NULL, &osdConfig_item_pos[OSD_MOTOR_OUTPUT]},
    {"MOTOR HEADROOM", OME_VISIBLE | DYNAMIC, NULL, &osdConfig_item_pos[OSD_MOTOR_HEADROOM]},
#endif
```

### 7. `src/main/target/common_post.h` (+5 lines)
Enable feature when USE_OSD defined:
```c
#if defined(USE_OSD) && !defined(USE_OSD_OPENFPV)
#define USE_OSD_OPENFPV
#endif
```

### 8. `mk/source.mk` (+1 line)
Add source file in SIZE_OPTIMISED_SRC:
```c
            osd/osd_warnings.c \
            osd/openfpv/openfpv_motor.c \
            sensors/barometer.c \
```

### 9. `src/test/Makefile` (+7 lines)
Add test definition:
```make
openfpv_motor_unittest_SRC := \
    $(USER_DIR)/osd/openfpv/openfpv_motor.c \
    $(USER_DIR)/common/maths.c \
    $(USER_DIR)/common/time.c \
    $(USER_DIR)/fc/runtime_config.c

openfpv_motor_unittest_DEFINES := USE_OSD_OPENFPV=
```

## Rebase Checklist

- [ ] Verify 9 upstream files exist at expected paths
- [ ] Re-apply each modification (search for `USE_OSD_OPENFPV`)
- [ ] Check if OSD_ITEM_COUNT shifted, adjust enum additions
- [ ] Build F4/F7/H7: `make CONFIG=MATEKF411/MATEKF722/MATEKH743`
- [ ] Verify flash delta: ~1 KB (see build results below)
- [ ] Confirm elements default OFF (`osd_*_pos = 0`)

## Verified Build Results

| MCU | Config | Flash Δ | RAM Δ | % Impact |
|-----|--------|---------|-------|----------|
| F411 | MATEKF411 | +1088 B | +72 B | 0.29% / 0.11% |
| F722 | MATEKF722 | +988 B | +68 B | 0.24% / 0.12% |
| H743 | MATEKH743 | +1064 B | +64 B | 0.18% / 0.06% |

**Average overhead:** 1.0 KB flash, 68 B RAM

## Notes

- Feature OFF by default (positions = 0, runtime disabled)
- 3D mode auto-detected and disabled
- Motor numbering matches Configurator Motors tab
- No changes to PID/gyro/mixer/arming/failsafe
- Update at OSD rate (~10-20 Hz), never in PID loop
