# app_cf_brushless_samp3d_tunnel_ver2: horizontal tunnel, plane-or-mean ToF ranges

This is an improved version of [`app_cf_brushless_samp3d_tunnel`](../app_cf_brushless_samp3d_tunnel) (ver1).
- **Unchanged:** the mission state machine, navigator, gestures, safety paths and logging. See the [ver1 readme](../app_cf_brushless_samp3d_tunnel/readme.md) for how they work.
- **Changed:** this page describes only the differences.

## Changes from ver1

### 1. Plane distance or mean distance, per sensor

Whenever a sensor delivers a new frame, the app fits a plane to its 4×4 zones. The fit is RANSAC + PCA, the same method and default thresholds as `tof_odometry.c`.

| result of the fit | what the navigator gets |
|---|---|
| planar | the distance to the fitted plane **along the sensor's optical axis** (`d_perp / cos(incidence)`) |
| not planar | the zone mean `vl53l8cx.sN`, as in ver1 |

**Pairs: both or neither.** The two pairs below use the plane distance only when **both** sensors in the pair are planar. Otherwise both sensors use the mean.
- s5 / s6 (left / right)
- s0 / s2 (front-left / front-right)

**Why along the axis, and not the perpendicular distance?**
- The zone mean estimates this same quantity, so switching sources makes no jump.
- All of the navigator's beam geometry stays valid: the wall angle from side + fan, the fan guards and centering.
- For a sensor that faces the wall squarely, the two distances are equal.

**Fan angle.** The wall-angle estimate needs the fan beam angle.
- While the fan pair uses planes, it uses the mount angle `samp3dPl.fanAlphaPl` (22.5°).
- While the fan pair uses the mean, it uses the calibrated `samp3d.fanAlphaDeg` (25°).

A sensor counts as **planar** when all of these hold:
- at least `minInl` RANSAC inliers out of the valid zones;
- inliers make up at least `inlRatio` of the valid zones. This rejects a view of two surfaces, such as a side opening;
- planarity λmin / Σλ ≤ `plEps`;
- cos(incidence) ≥ `minCos`, so an 80° grazing wall is rejected.

The fit runs in the sensor's own frame, so it needs no mounting table. It runs only for sensors the deck driver actually reads (`vl53l8cx_NUM_SENSORS`). With the driver's current value of 9, those are s0–s8.

### 2. Horizontal tunnel only

`use3d` is always false, so ADVANCE flies ver1's existing 2D path. That removes:
- climb and descent legs (ASC/DESC);
- shaft anticipation with the tilted beams;
- ceiling/floor centering and the tilted-beam guards.

**Height:**
- ADVANCE holds the absolute height `samp3d.cruiseH` (0.25 m) from the Kalman estimate, which uses the flow deck's down ToF.
- This is the same z control that ADJUST and ENTER already use in ver1.
- The ceiling is not used for height at all.

`samp3d.vertEnable` has been removed. The other vertical parameters still exist but have no effect.

### 3. The up beam is never read as "open above"

The ceiling is a transparent panel, so s8 may read straight through it.

| | ver1 | ver2 |
|---|---|---|
| exit detection | 3 of front / left / right / up open | front **and** left **and** right open |
| environment check | ≥ 3 of F/B/L/R/ceiling/floor, plus a ceiling or a facing pair | ≥ 3 of F/B/L/R/floor, plus the floor or a facing pair |

- **Exit detection in ver1:** a T-junction under an "open" ceiling counted as left + right + up, which is 3 of 4, so the drone landed.
- **Environment check in ver2:** an L-corner (front + one side + floor) still passes.

s8 is still used for these. A near reading there is real.
- the hand trigger before entering the tunnel;
- the override kill switch (up + back or up + right);
- the ceiling-stuck guard.

### 4. Height ceiling from the down ToF

Under a transparent panel, s8 may never see the ceiling, so the ceiling-stuck guard (s8 < 6 cm) may never fire. ver2 adds a guard that does not depend on s8:
- **When:** from the soft-start on: ARM_SOFTSTART, TAKEOFF_RISE, DESCEND, HOVER, ADVANCE_INIT, ADVANCE (and ENTER, which is no longer used). The UAV takes off inside the tunnel (section 5).
- **Trigger:** the flow deck's `range.zrange` stays above `samp3d.zMaxM` (0.45 m) for `samp3d.zMaxS` (0.3 s).
- **Action:** LAND, which also closes the SD log. `samp3d.zMaxHit` = 1 in the log.
- Only valid zrange readings count. `zMaxM` = 0 disables the guard.

| parameter (group `samp3d`) | default | meaning |
|---|---|---|
| `zMaxM` | 0.45 m | height above the floor that triggers the landing (0 = off) |
| `zMaxS` | 0.3 s | how long it must persist |

### 5. Takeoff inside the tunnel, then straight to ADVANCE

The UAV is placed **inside** the tunnel. After the takeoff it starts the tunnel flight by itself, without ADJUST (gestures) or ENTER (straight push).

| state | what happens | time |
|---|---|---|
| IDLE → … → ARM_SOFTSTART | as in ver1 | |
| TAKEOFF_RISE | rises to `riseH` = **0.3 m** (ver1: 0.4 m) | 1.0 s |
| DESCEND | 0.3 m → `cruiseH` 0.25 m | 2.0 s |
| HOVER (`samp3d.state` = 12, new) | holds the takeoff x/y at 0.25 m | `hoverS` − `advanceInitS` = 2.6 s |
| ADVANCE_INIT | navigator priming, zero-velocity hover (as in ver1) | `advanceInitS` = 0.4 s |
| ADVANCE | tunnel flight | |

- ADVANCE starts `samp3d.hoverS` (3 s) after the UAV reaches 0.25 m.
- HOVER is appended at the end of the state list, so the other `samp3d.state` values are the same as in ver1.
- Exit detection still arms only after 1 m (`enterDistM`) of progress from the start of ADVANCE.

## Parameters (group `samp3dPl`)

| parameter | default | meaning |
|---|---|---|
| `enable` | 1 | 0 = zone mean everywhere (ver1 behaviour) |
| `plEps` | 0.01 | maximum planarity λmin / Σλ |
| `minInl` | 10 | minimum RANSAC inliers out of 16 zones |
| `inlRatio` | 0.7 | minimum fraction of the valid zones that are inliers |
| `ransacMm` | 20 | RANSAC inlier distance, mm |
| `minCos` | 0.25 | minimum cos(incidence) |
| `fanAlphaPl` | 22.5° | fan angle for the wall-angle estimate while s0/s2 use planes |

## Logs (group `samp3dPl`)

| variable | content |
|---|---|
| `src` | bit s = sensor s gave the navigator its plane distance (after the pair rule) |
| `ok` | bit s = sensor s was planar (before the pair rule) |
| `pl0`…`pl10` | planarity of each sensor's last fit; −1 = no plane |
| `nFit`, `calcUs` | fits done this tick, and the time they took (µs) |

`samp3dRng.sN` is now the value the navigator uses (plane or mean). The mean alone is `vl53l8cx.sN`. `sdcard/config.txt` logs both.

## Build

```
make cf21bl_defconfig   # once, in this folder
make -j$(nproc)
make cload
```
