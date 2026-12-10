# app_cf_brushless_samp3d_tunnel: tunnel navigation with the 11-sensor v11 deck

On-board application for the **Crazyflie 2.1 Brushless** carrying the **v11 deck**: eleven VL53L8CX time-of-flight sensors. The decks around it are a Flow deck v2 and a micro-SD card deck.

After a trigger, the drone flies a whole mission by itself:
1. arms and takes off;
2. enters a 0.55 m × 0.55 m tunnel;
3. navigates it, including 90° corners (left, right, up, down);
4. lands, logging everything to the SD card.

There is no radio link during flight and no external positioning.

This is the **"v11" condition** of the IEEE Sensors experiments. The Multiranger counterpart is [`app_cf_brushless_samp3d_mr_tunnel`](../app_cf_brushless_samp3d_mr_tunnel). Both run the same navigator; only the sensor input differs.

## Files

| file | content |
|---|---|
| `src/app_cf_brushless_samp3d_tunnel.c` | the whole application: mission state machine, navigator, parameters, logs |
| `src/Kbuild`, `Kbuild`, `Makefile` | out-of-tree build for the Crazyflie firmware |
| `app-config` | enables the app layer (`CONFIG_APP_ENABLE`, priority 1, stack 500 words) |
| `sdcard/config.txt` | copy this to the micro-SD card; it defines what is logged |

## Hardware and firmware

**Decks**
- **v11 deck (top):** 11 VL53L8CX sensors, read by a modified firmware deck driver as `vl53l8cx.s0`…`s10` (see below).
- **Flow deck v2 (bottom):** optical flow plus downward ToF. It gives the Kalman estimate and the height above the floor (`range.zrange`).
- **Micro-SD deck:** logging.

**Firmware:** built against the lab's fork of the Crazyflie firmware with the VL53L8CX deck driver (sarulab-ou/crazyflie-firmware-vl53l8cx).

**Beam layout:** the indices are the `#define SENSOR_*` names at the top of the source. The fan and tilted beams are mounted at 45° and 30°; in flight they behave like **±25° beams** (calibrated, `fanAlphaDeg`).

| index | beam | used for |
|---|---|---|
| s0 / s2 | front-left / front-right fan | wall angle, centering, corner-side evidence, diagonal guards |
| s1 | front | front distance, corner trigger |
| s3 / s4 | front-up / front-down (tilted) | ceiling or floor ending ahead (corner up / down anticipation) |
| s5 / s6 | left / right | centering, wall angle, corner side |
| s7 | back | back clearance |
| s8 | up | ceiling distance, hand trigger and gestures |
| s9 / s10 | down-front / down-back | "open below" for a descent |

If the driver does not publish s3/s4/s8/s9/s10, the vertical features switch off at boot (`samp3d.deck3d` = 0) and the app flies the 2D behaviour.

## How the code works

### Mission state machine (50 Hz app task, `samp3d.state`)

| # | state | what happens |
|---|---|---|
| 0 | IDLE | waits for `samp3d.start` = 1 or a hand held over the up beam (`samp3d.handMm`, 300 mm) |
| 1 | WAIT_FOR_DECK | waits for the flow deck and stable ranges |
| 2 | PREARM | short settle. The Kalman filter is reset here, so x/y start fresh at takeoff |
| 3 | ARMING | arms the motors once the estimator has settled (300 ms after the reset) |
| 4 | ARM_SOFTSTART | eases the thrust up over 300 ms (`softStartMs`) |
| 5 | TAKEOFF_RISE | rises to `riseHeight` (0.4 m) |
| 6 | DESCEND | ramps down to the cruise height `cruiseHeight` (0.25 m) over 2 s |
| 7 | ADJUST | hovers at the entrance. Hand gestures nudge it: single-side push = ±10 cm, two-hand twist = ±15° yaw. A hand over the up beam means "go" |
| 8 | ENTER | straight push into the tunnel at ≤ 0.2 m/s for `enterDistM` (1 m) |
| 9 | ADVANCE_INIT | 0.4 s priming of the navigator |
| 10 | ADVANCE | **autonomous navigation** (navigator below) until the tunnel exit, a time-out, or a fault |
| 11 | LAND | lands holding its heading and closes the SD log |

**Safety paths**
- **Faults → LAND or motors off:** tumble detection, loss of the flow deck, "not a tunnel" at a mode switch, sitting on the ground in ADVANCE, or a ceiling stuck closer than 6 cm.
- **Manual kill:** a hand over up + back or up + right (`samp3d.overrideMm`, 100 mm) stops the flight.
- **Exit detection:** at least 3 of front/left/right/up open (> 1.2 / 1.0 / 1.0 / 0.8 m) for `exitHoldS` → land.

### The navigator (`welrTick`, one call per 50 Hz tick in ADVANCE)

The inputs are the 11 ranges, the flow-deck height and the estimated pose. The outputs are body-frame velocity commands (vx, vy, vz) and an absolute yaw command. The main parts:

1. **Reflex layer.** An invalid reading holds the last valid one. A horizontal beam out of range for more than 0.5 s counts as open (2 m). Velocity is clamped so the drone stops `dMin` (0.12 m, scaled by speed and data age) from any wall.
2. **Forward speed.** Up to `vCruise` (0.16 m/s), slowed by the front distance and by a time-to-collision estimate.
3. **Lateral centering.** From the left/right walls, corrected for the angle to the walls.
4. **Wall-aligned yaw (H).** Each wall is seen by a side beam and a fan beam, which gives the drone's angle to that wall, ψ_wall (`samp3d.wallPsi`). In straight flight the yaw reference is pulled onto the corridor axis (`wallYawTauS` 1 s, at most `wallYawMax` 20°).
5. **Vertical centering.** vz is a **velocity**, not a height. It centres between the ceiling (s8) and the floor (flow-deck `range.zrange`). The estimated z jumps whenever the floor changes level, so an absolute height target would chase that jump.
6. **Corner turn** (`samp3d.cornerMode`):
   - **Trigger:** the front closer than `cornerEnter` (0.24 m), or the drone stuck.
   - **Direction:** the side that looked most open over the last 1.5 s, using max(fan, side) for each side, so the fan beam can see the branch before the side beam.
   - **Turn:** a 90° yaw from the corridor axis. The turn rate scales with the front-left/front-right difference (34–57 °/s).
   - **End:** when the yaw is within 10° of the target and the front is open (> 0.34 m).
   - **Dead end:** the target moves on in further 90° steps (up to 3).
7. **Vertical legs** (`samp3d.navMode`: 0 horizontal, 1 ascend, 2 descend). A dead end with the ceiling open (s8), or the floor open (s9 + s10, or the flow deck), becomes a climb or descent at `vCruiseZ`. The drone centres in the shaft, then re-aligns its yaw to the open side at the end.
8. **Corner up/down anticipation (C).**
   - **Detection:** the tilted beams s3/s4 detect a ceiling or floor that ends ahead. The flat-surface ratio is learned online in straight flight (`tiltCalTauS`, `tiltCalMinN`).
   - **Hole ahead:** when s4 latches "hole ahead" (`samp3d.vbLatch` = 2), the floor-step guard is pre-armed.
9. **Floor-step guard** (`samp3d.zStep`).
   - **Detection:** a jump in `range.zrange` of more than `floorStepM` (0.15 m) within 15 samples; 0.10 m when pre-armed.
   - **Response:** z runs open loop for `stepGuardS` (0.8 s) at the thrust from before the step, damped with the accelerometer vertical speed (`kStepVz`), with the z-velocity integral frozen.
   - **Ceiling cross-check:** if the ceiling moved the opposite way, the drone itself moved; that is not a floor step.
10. **s9/s10 fallback.** If s9 or s10 gives no valid reading for `downStaleS` (2 s), "open below" comes from the flow deck alone (`samp3d.downFb` = 1).
11. **Environment check.** Before any mode switch the drone must still be in a tunnel. That means at least 3 surfaces within 0.6 m, plus a ceiling or a pair of facing walls. Otherwise it hovers, re-checks for 0.5 s, then lands.

`samp3d.sensorSet` = 1 masks the deck to the Multiranger's five directions for ablation runs. The paper uses 0 (all beams).

## Parameters (group `samp3d`, set from cfclient, no reflash)

There are about 130 parameters. The ones most often changed:

| parameter | default | meaning |
|---|---|---|
| `start` | 0 | 1 = start the mission |
| `vCruise` | 0.16 m/s | maximum forward speed |
| `cornerEnter` / `cornerExit` | 0.24 / 0.34 m | front distance that starts / ends a corner |
| `vertEnable` | 1 | vertical legs, anticipation and z-centering on/off |
| `enAnticip` | 1 | tilted-beam corner up/down anticipation |
| `enWallYaw`, `fanAlphaDeg` | 1, 25° | wall-aligned yaw and the effective fan angle |
| `floorStepM`, `stepGuardS`, `kStepVz` | 0.15 m, 0.8 s, 0.5 | floor-step guard |
| `downStaleS` | 2 s | s9/s10 → flow-deck fallback (0 = off) |
| `sensorSet` | 0 | 0 = all beams, 1 = Multiranger-equivalent mask |
| `maxAdvanceS` | 300 s | time cap on ADVANCE |

## Logging (micro-SD)

Copy `sdcard/config.txt` to the card. The app starts the log at takeoff and stops it at landing. It also closes and reopens the file every `logRotS` (15 s), so a crash loses at most the last segment; one flight therefore spans several `logNN` files. Three streams are logged:

| stream | rate | content |
|---|---|---|
| `fixedFrequency` | 50 Hz | `samp3dRng.s0`…`s10` (mm; 14000 = out of range, −1 = invalid), `range.zrange`, navigator modes, vz command |
| `pose` | event, every tick | position, attitude, state, velocity commands, yaw command, corner target, guard flags, thrust |
| `flow` | event | flow-deck quality, velocities, accelerometer, battery voltage, s9/s10 fallback, ψ_wall |

Decode the logs with `decode_usdlog.m` (in the MATLAB folder of this package).

## Build and flash

Place this folder so that `CRAZYFLIE_BASE := ../../..` in the `Makefile` points to the firmware root, e.g. `crazyflie-firmware/examples/apps/<this folder>`. Build for the Crazyflie Brushless platform, then:

```
make -j$(nproc)
make cload
```

## Running a flight
1. Copy `sdcard/config.txt` to the SD card and fit all decks. Use a battery charged to ≥ 4.1 V.
2. Place the drone on the take-off platform in front of the tunnel entrance, facing it.
3. Start the mission: set `samp3d.start` = 1, or hold a hand over the up sensor.
4. The drone rises and settles at 0.25 m. In ADJUST you can nudge it with gestures.
5. Hold a hand over the up sensor again to send it into the tunnel.
