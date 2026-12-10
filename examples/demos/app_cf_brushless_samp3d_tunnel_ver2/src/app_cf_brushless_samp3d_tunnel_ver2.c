/*
 * app_cf_brushless_samp3d_tunnel_ver2.c
 *
 * ver2 = app_cf_brushless_samp3d_tunnel + the three changes below. Everything
 * else (mission state machine, navigator, gestures, logging) is unchanged.
 *
 * (V2-1) Plane distance or mean distance, per sensor.
 *   Every sensor s0..s10 gets a plane fit (RANSAC + PCA, the method of
 *   tof_odometry.c) on its 4x4 zones each time it delivers a new frame.
 *   The fit is done in the sensor's own frame, so it needs no mounting table.
 *     - planar   -> the navigator gets the distance to the fitted plane
 *                   ALONG THE SENSOR AXIS, d_perp / cos(incidence). This is
 *                   the quantity the zone mean approximates, so the switch
 *                   between the two sources causes no jump, and all of the
 *                   navigator's beam geometry (wall angle, fan guards,
 *                   centering) stays valid.
 *     - not planar -> the zone mean vl53l8cx.sN, exactly as in ver1.
 *   "Planar" means: >= samp3dPl.minInl inliers, inliers >= samp3dPl.inlRatio
 *   of the valid zones, planarity lambda_min / sum(lambda) <= samp3dPl.plEps,
 *   and incidence cos >= samp3dPl.minCos.
 *   PAIRS: left/right (s5, s6) and front-left/front-right (s0, s2) use the
 *   plane distance only if BOTH sensors of the pair are planar; otherwise
 *   both use the mean. While the fan pair uses planes, the wall-angle
 *   estimate uses the mount angle samp3dPl.fanAlphaPl (22.5 deg) instead of
 *   the mean-calibrated samp3d.fanAlphaDeg (25 deg).
 *   samp3dPl.enable = 0 gives back the ver1 behavior (mean everywhere).
 *
 * (V2-2) Horizontal tunnel only. No ASC/DESC legs, no shaft anticipation,
 *   no ceiling/floor centering: use3d is always false, so ADVANCE flies the
 *   existing 2D path -- absolute height samp3d.cruiseH from the Kalman
 *   estimate (flow deck down ToF), the same z control as ADJUST/ENTER.
 *   samp3d.vertEnable was removed; the other vertical params are inert.
 *
 * (V2-3) The up beam s8 is never taken as "open above". The ceiling is a
 *   transparent panel, so s8 may read through it.
 *     - exit detection: front AND left AND right must be open (ver1: 3 of
 *       front/left/right/up, so a T-junction under a "open" ceiling landed).
 *     - environment check: the ceiling is not counted; the floor takes its
 *       place (>= confineMin of front/back/left/right/floor within confineM).
 *   s8 is still used for the hand trigger, the override kill switch and the
 *   ceiling-stuck guard (a near reading there is still real).
 *
 * (V2-5) Takeoff inside the tunnel: riseHeight 0.3 m (ver1 0.4), then
 *   after DESCEND hover samp3d.hoverS (3 s) at cruiseHeight and go straight
 *   to the tunnel flight (HOVER -> ADVANCE_INIT -> ADVANCE). ADJUST and
 *   ENTER are no longer used. The last advanceInitS (0.4 s) of the hover is
 *   ADVANCE_INIT. The height ceiling (V2-4) covers the takeoff states too.
 *
 * (V2-4) Height ceiling from the flow deck's down ToF: in ENTER,
 *   ADVANCE_INIT and ADVANCE, range.zrange > samp3d.zMaxM (0.45 m) for
 *   samp3d.zMaxS (0.3 s) -> LAND (samp3d.zMaxHit = 1). It does not depend on
 *   s8, so it still protects against climbing into the transparent ceiling.
 *
 * ---------------------------------------------------------------------------
 * ver1 header follows.
 *
 * app_cf_brushless_samp3d_tunnel.c
 *
 * Standalone app-layer mission for the Crazyflie Brushless with the
 * 11-sensor vl53l8cx deck (layout: ../vl53l8cx-position.md) and a flow
 * deck: arm, take off, then navigate a 3D / MIXED tunnel -- horizontal
 * corridors joined by vertical shafts -- using a port of the MATLAB
 * SAMP-3D controller (matlab_samp3d_vl53l8cx11/ctrl_samp3d_vl53l8cx11.m,
 * validated there on Env33 and a two-level Env104).
 *
 * Built from app_cf_brushless_samp_tunnel.c. Everything outside the
 * navigator -- arming, soft-start, rise/descend takeoff, hand-gesture
 * trim (APP_ADJUST), APP_ENTER push, APP_ADVANCE_INIT priming, landing,
 * crash/override/deck-loss handling, uSD logging -- is that file's code,
 * unchanged except for which beam is "up" (see SENSOR MAP). See
 * app_cf_brushless_samp_tunnel.c / app_cf21_samp_tunnel.c for the
 * rationale of every reused mechanism.
 *
 * SENSOR MAP (vl53l8cx.sN; vl53l8cx-position.md is forward-RIGHT-DOWN,
 * +pitch = down -- confirmed on hardware):
 *   s0 front-left  s1 center  s2 front-right  s3 front-down(30)
 *   s4 front-up(30)  s5 left  s6 right  s7 back
 *   s8 UP  s9 down-front (x=+26.5mm)  s10 down-rear (x=-30mm)
 * The hand trigger / override / exit "up" beam is s8, as in the 9-sensor
 * app. If the deck driver does not log s3/s4/s8/s9/s10, the vertical
 * features are disabled at boot (logged as samp3d.deck3d = 0) and the app
 * flies the 2D SAMP behavior at fixed height. Change the SENSOR_* names
 * below if your board's indices differ.
 *
 * NAVIGATOR = 9-beam SAMP (reflex layer, TTC memory, wall-confidence ->
 * wall_mode carrot, corner_mode, cardinal yaw lock, ablationCfg) PLUS:
 *   (A) H / ASC / DESC navigation modes. A dead end with the ceiling
 *       (floor) open becomes a vertical leg; "forward" is then up (down).
 *       True up (s8) and down (s9/s10) beams, not the tilted proxies.
 *   (B) rD = min(s9,s10) for the floor clamp, DESC progress and down_ok: a
 *       shaft is "open below" only once the UAV is fully over it.
 *   (C) Shaft anticipation: under a flat ceiling the nearest return in
 *       rFU's FoV is h_up / sin(tilt + FoV/2); rFU well above that while
 *       the front closes means the ceiling ends ahead. Same for rFD/floor.
 *       While latched, corner_mode is suppressed and the UAV creeps in
 *       under the opening instead of starting a yaw turn.
 *   (D) 3D centering: in tunnels vz centers between rU (s8) and the floor
 *       from the FLOW DECK ToF (range.zrange) -- s9/s10 only detect holes; in shafts
 *       vx centers between rC and rB, vy between rL and rR. Each axis only
 *       while both its walls are seen (fresh within vertFreshS); otherwise
 *       vz holds the last centered altitude (zHold) and x/y hold still.
 *   (E) Yaw re-align after a vertical leg: hover and yaw to face the open
 *       side, so the forward fan/tilted beams look down the new tunnel;
 *       a grace distance blocks re-entering the shaft just left.
 *   (F) Fan/tilt diagonal guards: each +-45 / +-30 deg beam bounds the
 *       velocity component along its own axis. Navigation front distance
 *       is rC by default (samp3d.frontAgg=0, as validated in MATLAB);
 *       frontAgg=1 restores the 9-beam min(rFL,rC,rFR).
 *   (G) Corner turn direction from the approach: the side that looked
 *       most open over the last sideHistS seconds, plus the yaw pre-turn
 *       the fan centering already made toward it.
 *
 * DIFFERENCES FROM THE MATLAB SIM (hardware-driven):
 *   - Altitude is commanded as z VELOCITY throughout ADVANCE, never as an
 *     absolute height. The flow deck's z comes from its downward ToF, so
 *     the estimated z jumps by the level change whenever the floor under
 *     the UAV changes (top/bottom of a shaft). Velocity commands from
 *     range-based centering are immune to that jump; an absolute target
 *     would chase it. If the ceiling or floor is not seen, vz holds the
 *     last centered altitude (relative, re-captured whenever centering runs).
 *   - up_ok / down_ok must hold for vertConfirmS (0.2 s) before a vertical
 *     mode is entered -- guards against a single spurious range spike
 *     (the MATLAB dropout study showed this failure mode).
 *   - Reflex staleness uses the six horizontal channels, as in the 9-beam
 *     app, not all 11 (an up/down beam with nothing in range would
 *     otherwise inflate dmin_eff).
 *   - No goal: corner tie-breaks fall back to rL>=rR instead of goal yaw.
 *
 * IMPORTANT -- same as app_cf_brushless_slam_tunnel.c: ranges are never
 * read over a live radio LogConfig for this deck; only via the uSD logger
 * and logGetFloat() locally.
 *
 * Trigger: set param `samp3d.start` = 1, or hold a hand within
 * `samp3d.handMm` of the UP beam (s8) -- s9/s10 face the floor.
 * Override kill-switch: up+back or up+right within `samp3d.overrideMm`.
 *
 * UNTESTED ON HARDWARE as of this writing. Fly the 2D behavior first
 * (samp3d.vertEnable = 0) to confirm the sensor map and sign conventions.
 */
#include <math.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>

#include "app.h"
#include "commander.h"
#include "stabilizer_types.h"
#include "supervisor.h"
#include "eventtrigger.h"
#include "FreeRTOS.h"
#include "task.h"
#include "debug.h"
#include "log.h"
#include "param.h"
#include "position_controller.h"   /* positionControllerResetAllPID(x, y, z) -- floor-step guard */
#include "usec_time.h"
#include "vl53l8cx_api.h"   /* (V2-1) vl53l8cxToFDist[][], vl53l8cxSensorSeq[] */
#include "tof_ekf.h"        /* ToF wall distance / yaw increment -> EKF (tof_ekf.c) */

#define DEBUG_MODULE "SAMP3D_BL2"

/* vl53l8cx log variable names per physical beam -- see SENSOR MAP above.
 * vl53l8cx-position.md is in a FORWARD-RIGHT-DOWN frame (+y right, +z
 * down, +pitch toward down) -- confirmed on hardware: s8 faces UP, s9/s10
 * face DOWN (they read the floor on the ground). */
#define SENSOR_FL "s0"
#define SENSOR_C  "s1"
#define SENSOR_FR "s2"
/* Front tilted pair: on the ground s3 read ~1 m and s4 ~0.19 m, i.e. s4
 * sees the nearby floor -> s3 = front-UP, s4 = front-DOWN (as in the
 * 9-sensor app). If that's wrong for your board, set samp3d.tiltSwap = 1
 * (no reflash). A swapped pair is dangerous: the front-down guard then
 * watches the ceiling and pushes the UAV up into it. */
#define SENSOR_FU "s3"
#define SENSOR_FD "s4"
#define SENSOR_L  "s5"
#define SENSOR_R  "s6"
#define SENSOR_B  "s7"
#define SENSOR_U  "s8"    /* md: z=-3.5 (above), pitch -90 (up)   */
#define SENSOR_DF "s9"    /* md: x=+26.5, z=+3.5, pitch +90 (down) */
#define SENSOR_DR "s10"   /* md: x=-30,  z=+3.5, pitch +90 (down) */

/* Mount geometry from vl53l8cx-position.md (m): offset of each sensor
 * along its own axis from the CoM (range + offset = CoM clearance), and
 * the height of the tilted sensors -- used by centering (D) and
 * anticipation (C). */
static const float OFF_C  = 0.051f;    /* s1 x */
static const float OFF_B  = 0.040f;    /* s7 -x */
static const float OFF_S  = 0.0175f;   /* s5/s6, +-y */
static const float OFF_U  = 0.0035f;   /* s8, above CoM */
static const float OFF_D  = 0.0035f;   /* s9/s10, below CoM */
static const float Z_FU   = 0.0075f;   /* front-up tilted sensor, above CoM */
static const float Z_FD   = 0.0075f;   /* front-down tilted sensor, below CoM */
static const float FAN_COS = 0.70710678f, FAN_SIN = 0.70710678f;
static const float FAN_PX = 0.0493f, FAN_PY = 0.011f;   /* s0/s2 mount (vl53l8cx-position.md); unused without a fan */   /* s0/s2 at +-45 deg yaw */
static const float TILT_COS = 0.86602540f, TILT_SIN = 0.5f;        /* s3/s4 at +-30 deg pitch */

/* Zero-payload custom event: the "pose" stream's variable list is
 * defined entirely in config.txt, not in this payload -- see
 * app_cf_brushless_slam_tunnel.c. */
EVENTTRIGGER(pose)
EVENTTRIGGER(flow)   /* flow-deck health in flight (squal, motion flag, ...) -- see sdcard/config.txt */

/* ========================= Mission parameters ========================= */
/* Set to 1 to arm+fly on every boot with no radio trigger at all -- only
 * do this once you trust the mission and the flying area is clear, since
 * there would be no way to prevent it starting via the GUI. */
static uint8_t startMission = 0;

/* --- takeoff / align sequence -- see file header / app_cf21_samp_tunnel.c --- */
/* Opt-in thrust soft-start between ARMING and the existing TAKEOFF_RISE
 * position ramp. Investigated as a fix for an immediate, arbitrary-
 * direction tip right at motor spin-up (suspected asymmetric battery
 * placement -- see the ARMING->APP_ARM_SOFTSTART transition and
 * APP_ARM_SOFTSTART's own comment for the mechanism). Distinct from the
 * TAKEOFF_RISE climb-rate change that was tried and reverted (see that
 * state's comment): this addresses the motors-off -> near-hover-thrust
 * step that happens BEFORE TAKEOFF_RISE's already-gentle z ramp gets a
 * chance to do anything, not the climb itself.
 * softStartMs = 0 disables this state entirely (falls straight through
 * to the original ARMING -> TAKEOFF_RISE behavior, byte-for-byte) --
 * set nonzero via param or here to enable. UNTESTED on hardware as of
 * this writing -- treat as an experiment, A/B against softStartMs=0. */
static float softStartMs = 300.0f;   /* ms, duration of the vz ramp-up; 0 = disabled */
static float softStartVz = 0.15f;    /* m/s, target climb rate reached at the end of soft-start
                                       * (well below a real climb -- this is just enough to ease
                                       * thrust up to roughly hover-equivalent, not to gain altitude) */
static float riseHeight    = 0.3f;   /* m, stable altitude reached before descending (ver2: 0.4 -> 0.3) */
static float hoverS        = 3.0f;   /* s, (V2-5) hover at cruiseHeight before ADVANCE starts (incl. the ADVANCE_INIT priming) */
static float cruiseHeight  = 0.25f;  /* m, final tunnel-transit altitude */
static float descendS      = 2.0f;   /* s, duration of the riseHeight -> cruiseHeight ramp */
static float enterDistM    = 1.0f;   /* m, length of the intentional, straight-only forward push in APP_ENTER
                                       * (see that state / app_cf21_samp_tunnel.c's identical comment) before
                                       * handing off to full SAMP navigation in APP_ADVANCE. Also reused as
                                       * the distance-arming threshold on APP_ADVANCE's own exit detector,
                                       * measured from ADVANCE's own start (not ENTER's). */
static float enterSpeed    = 0.2f;   /* m/s, fixed forward-speed ceiling during APP_ENTER's straight
                                       * push (still clamped down by front distance for safety, never up) */
static float advanceInitS  = 0.4f;   /* s, duration of APP_ADVANCE_INIT -- see that state / the identical
                                       * comment in app_cf21_samp_tunnel.c. Must stay well under
                                       * stuckWindowS (1.0s default) -- see that param's constraint there. */
static float posNudgeM     = 0.10f;  /* m, position step per single-side push gesture */
static float posAdjustMaxM = 0.50f;  /* m, cap on cumulative push-gesture drift from the takeoff point */
static float yawNudgeDeg   = 15.0f;  /* deg, yaw step per two-hand twist gesture */

/* Ablation config -- see app_cf21_samp_tunnel.c file header.
 * 0=baseline 1=memory 2=reflex 3=both. */
static uint8_t ablationCfg = 3;

/* --- reflex safety layer: hold-last-valid + dmin_eff + box clamp --- */
static float dMin        = 0.12f;  /* m, nominal safety margin (before speed/staleness scaling) */
static float kSafe       = 1.2f;   /* envelope gain -- speed allowed per meter of clearance */
static float aMaxSafety  = 1.0f;   /* m/s^2, assumed max deceleration for the speed-scaled margin term */
static float staleCapS   = 0.3f;   /* s, cap on the staleness term. A beam that reads out of range (an open
                                    * side) never refreshes; uncapped, vNow*stale grew without limit and
                                    * stopped the UAV every other tick (MR log04: back = out of range). */

/* --- memory: closing-rate / time-to-contact (TTC) braking --- */
static float ttcStopS    = 0.9f;   /* s, time-to-contact -> full forward-speed cutoff */
static float ttcSlowS    = 2.2f;   /* s, time-to-contact -> starts slowing from full speed */
static float ttcRateEps  = 0.001f; /* m/s, minimum closing rate before TTC is even computed */
static float kTtcMargin  = 1.0f;   /* gain on how much TTC urgency adds to dmin_eff */

/* --- wall-following (carrot) --- */
static float vCruise        = 0.16f;  /* m/s, max forward speed */
static float advanceRampUpS = 1.0f;   /* s, soft-start applied whenever forward motion resumes from a
                                        * genuine stop (APP_ENTER's own push and APP_ADVANCE's own push,
                                        * leaving APP_ADVANCE_INIT's hover) -- see app_cf21_samp_tunnel.c's
                                        * identical comment and rampStartTick's declaration for exactly when
                                        * each reset happens. An unramped step straight to cruise speed in
                                        * one tick requires pitching forward hard, which steals vertical
                                        * thrust for a moment -- observed causing an altitude dip right at
                                        * the trigger, followed by broader instability recovering from it. */
static float kForward       = 1.0f;
static float dSafeFront     = 0.18f;  /* m, wall_mode carrot origin offset */
static float sMax           = 0.35f;  /* m, carrot forward-distance cap */
static float kCarrot        = 1.5f;
static float vSlow          = 0.06f;  /* m/s, extra cap once very close to the wall */
static float slowdownFront  = 0.30f;  /* m, front distance below which vSlow applies */
static float kCenter        = 0.5f;   /* lateral centering gain (direct rL/rR term). 0.9 in the 2D app; log10:
                                        * side-difference noise 0.11 m std x 0.9 already saturated yCenterMax */
static float kCenterFront   = 0.1f;   /* anticipatory centering gain from the front-fan asymmetry. 0.5 in the 2D
                                        * app; log10: s0-s2 noise 0.22 m std (+0.13 m offset) -> zigzag */
static float centerTauS     = 0.30f;  /* s, low-pass time constant on both lateral centering inputs */
static float yCenterMax     = 0.10f;  /* m/s, centering command clamp (applied to the combined direct+anticipatory term) */

/* --- wall-confidence history -> wall_mode enter/exit --- */
#define WALL_HIST_LEN 8
static float wallStdTh            = 0.03f;
static float wallActiveMax        = 0.80f;
static float frontActiveMinMargin = 0.02f;
static int8_t wallConfMax         = 20;
static int8_t wallConfEnter       = 5;
static int8_t wallConfExit        = 0;

/* --- corner negotiation --- */
static float cornerEnter          = 0.24f;  /* m, front distance that triggers corner_mode */
static float cornerExit           = 0.34f;  /* m, front distance that clears corner_mode */
static float tieEps               = 0.02f;  /* m, rL~=rR tie-break threshold */
static float vyCreep              = 0.04f;  /* m/s, lateral creep speed while turning */
static float vProbe               = 0.05f;  /* m/s, forward probe speed while turning */
static float forwardProbeMargin   = 0.04f;  /* m, extra clearance required before probing forward */
static float wzTurnSlowDegS       = 34.4f;  /* deg/s, heading-integration rate while turning (== 0.6 rad/s) */
/* corner creep/turn scaled by how clearly one side of the fan is open
 * (MATLAB k_open_vy/k_open_wz, used by the 3D controller) */
static float kOpenVy              = 0.15f;  /* m/s per m of |frontBias| */
static float vyCreepMax           = 0.10f;  /* m/s */
static float kOpenWzDegS          = 45.8f;  /* deg/s per m of |frontBias| (== 0.8 rad/s/m) */
static float wzTurnMaxDegS        = 57.3f;  /* deg/s (== 1.0 rad/s) */
static float cornerYawTolDeg      = 10.0f;  /* deg, corner turn counts as done within this of its cardinal target */
static float cornerDwellS         = 0.8f;   /* s, facing the target but front still blocked -> turn another 90 */

/* ========================= 3D extensions (A)-(G) ========================= */
/* (V2-2) vertEnable removed: horizontal tunnel only, use3d is always false. */
static uint8_t frontAgg       = 0;      /* 0 = rC (MATLAB-validated, with fan guard), 1 = min(rFL,rC,rFR) */
static uint8_t enAnticip      = 1;      /* (C) OFF by default: log09 showed the real s3 reads
                                         * ~2.3x the ceiling height under a FLAT ceiling (the sim
                                         * model predicted 1.26x), so "shaft ahead" fired in a
                                         * normal tunnel, suppressed the corner turn, and the UAV
                                         * slid sideways. MATLAB: success is unchanged without it.
                                         * Re-enable only after calibrating sinTiltEdge. */
static uint8_t enRealign      = 1;      /* (E) */
static uint8_t enFanGuard     = 1;      /* (F) */
static uint8_t enSideMemory   = 1;      /* (G) */
/* Experiment condition (navigation only): 0 = full 11-sensor module,
 * 1 = Multiranger-equivalent -- front s1, back s7, left s5, right s6, up s8,
 * plus the flow deck's down ToF; s0/s2/s3/s4/s9/s10 are hidden from the
 * navigator. Latched when ADVANCE starts. */
static uint8_t sensorSet      = 0;
static uint8_t sensorSetActive = 0;
static uint8_t tiltSwap       = 0;      /* 1 = swap the front-up / front-down beams (see SENSOR_FU) */
static float vertFreshS       = 0.30f;  /* s, an up/down beam counts as "seen" only if valid this recently */
static float kZHold           = 1.0f;   /* altitude-hold gain when the ceiling or floor isn't seen */
/* A shaft is an opening in a CEILING (floor) the UAV was just flying
 * under (over). Without this, an open-top corridor or a room ceiling far
 * above reads as "open above" everywhere: every dead end became a climb
 * and the UAV flew up to the room ceiling and held there. */
static float ceilCtxS         = 3.0f;   /* s, ceiling (floor) must have been within zcSeenMax this recently */
static float vertMaxDz        = 2.0f;   /* m, a single vertical leg ends after this much height change */
/* Pinned against the ceiling: land (also closes the uSD log cleanly --
 * a power cut leaves the log file at 0 bytes). */
static float ceilStuckM       = 0.06f;  /* m, s8 closer than this ... */
static float ceilStuckS       = 1.0f;   /* s, ... for this long -> LAND */
/* (V2-4) Height ceiling from the flow deck's down ToF. Under a transparent
 * panel s8 may never see the ceiling, so ceilStuckM may never fire. In the
 * tunnel states (ENTER, ADVANCE_INIT, ADVANCE), range.zrange above zMaxM
 * for zMaxS -> LAND. 0.55 m tunnel, cruise 0.25 m. zMaxM = 0 disables it. */
static float zMaxM            = 0.45f;  /* m, height above the floor that triggers the landing */
static float zMaxS            = 0.30f;  /* s, must persist this long */
/* Floor-step guard: the flow deck's down ToF jumps when the floor under the
 * UAV changes level (top / bottom of a shaft). The Kalman estimator reads
 * that as a sudden height change and the z-velocity loop thrusts against
 * it -- at the top of an up-shaft that is a hard climb into the ceiling.
 * On a jump: vz command 0 and the z-velocity PID gains scaled down for
 * stepGuardS, then restored. */
static float floorStepM       = 0.15f;  /* m, zrange change within the ZR_WIN window that counts as a floor step */
static float floorStepPreM    = 0.10f;  /* m, same while pre-armed after a climb (a step is expected) */
static float stepGuardS       = 0.8f;   /* s, guard duration after a step */
/* During the guard z runs OPEN LOOP: mode.z = modeDisable with the thrust
 * from ~0.3 s before the step (stabilizer.thrust). Softening vzKp was not
 * enough -- log07: the estimate fell 0.5 m in 0.15 s at the top of the
 * shaft and the UAV still climbed 0.12 m into the ceiling with the guard
 * on. The Kalman z/vz settle while the controller ignores them. */
static float stepCeilM        = 0.15f;  /* m, s8 nearer than this during the guard ... */
static float stepFloorM       = 0.12f;  /* m, ... or zrange nearer than this ... */
static float stepThrTrim      = 0.05f;  /* ... -> held thrust trimmed by this fraction away from it */
static float stepVzGainScale  = 0.3f;   /* velCtlPid.vzKp multiplier during the guard (1 = off). vzKi is
                                         * never scaled: the z-velocity integral holds the hover-thrust
                                         * correction, and cutting ki cut thrust at once (log04: fell 0.8 m
                                         * right after the climb, when the pre-armed guard engaged). */
static float postVertSettleS  = 0.5f;   /* s, floor re-acquired this long after a vertical leg -> gains restored */
static float postVertMaxS     = 20.0f;  /* s, pre-armed guard ends after this regardless (log07: the step came 5.6 s after the exit) */
/* Real altitude change vs floor step: a zrange change is a floor step only
 * if the ceiling (s8) did NOT move the opposite way by at least this
 * fraction of it. log04: the UAV really fell 0.8 m (s8 0.25 -> 1.0 m) and
 * the guard held vz at 0 as if it were a floor step. */
static float stepCeilFrac     = 0.5f;
/* On the ground while navigating -> motors off (log04: after the fall it
 * sat in ADVANCE on the floor for 25 s, still turning, rolling to 89 deg). */
static float groundCutM       = 0.06f;  /* m, flow-deck range below this ... */
static float groundCutS       = 1.0f;   /* s, ... for this long in ADVANCE -> stop */
/* A horizontal beam with no detection (0) is held by the reflex layer as a
 * dropout. If it persists oorOpenS it means nothing within range: the beam
 * is fed to the navigator as open at oorOpenM. log07: the front read 0 for
 * 4 s at the top of the shaft (the upper tunnel ahead); the held 0.19 m made
 * the re-align turn to the right wall. Up / down / tilted beams are never
 * promoted (an s8 dropout under a ceiling must not read as open).
 * oorOpenS <= 0 disables. */
static float oorOpenS         = 0.5f;
static float oorOpenM         = 2.0f;
/* Down beams s9/s10 fall back to the flow deck: if either hasn't given a
 * valid reading for downStaleS, BOTH are treated as absent, and the
 * navigator decides "floor open below" (descent) from range.zrange,
 * exactly as with the Multiranger. The firmware used for log40/42/50
 * publishes garbage for s9/s10 (0% valid): down_ok needs both beams fresh,
 * so the v11 app could never start a descent (log50: held at the
 * descent hole, then landed). They are used again automatically once both
 * report valid ranges. downStaleS <= 0 disables the fallback. */
static float downStaleS       = 2.0f;
static uint8_t downFbLog      = 0;      /* 1 = s9/s10 ignored, descent decided from zrange */
/* Own tumble detection: roll or pitch magnitude beyond tiltCutDeg for
 * tiltCutMs -> motor cutoff, like the crash path (sys.isTumbled missed a
 * ceiling flip in MR log03). */
static float tiltCutDeg       = 60.0f;
static uint16_t tiltCutMs     = 100;
/* Shaft centering (vertical modes / re-align), separate from the tunnel
 * gains: in log03 the UAV drifted to 27 mm from a shaft wall while the
 * 0.5-gain, 0.10 m/s-capped command pointed the other way. */
static float kCenterShaft     = 1.0f;
static float shaftVMax        = 0.15f;  /* m/s */
/* Environment check before every mode switch (H<->ASC/DESC, corner turn):
 * the switch is only made while the UAV is still in a tunnel -- at least
 * confineMin surfaces within confineM (ver2: of front, back, left, right,
 * floor -- the ceiling is not counted, see V2-3), including the floor, or
 * both side walls, or both front and back walls. Otherwise it hovers and re-checks;
 * still not a tunnel after envCheckS -> LAND. */
static uint8_t envCheckEn     = 1;
static float confineM         = 0.60f;  /* m, a surface this close counts as "confining" */
static uint8_t confineMin     = 3;      /* surfaces needed (ver2: of front, back, left, right, floor) */
static float envCheckS        = 0.50f;  /* s, not-a-tunnel must persist this long before landing */

/* ToF -> EKF fusion (src/deck/drivers/src/tof_ekf.c), started at the
 * APP_ADVANCE_INIT -> APP_ADVANCE transition and stopped as soon as the FSM
 * leaves APP_ADVANCE (LAND / IDLE / crash ...). The wall planes are latched
 * from the EKF state right at that moment (tof_ekf.c re-latches every time it
 * is enabled), so each flight starts with fresh walls.
 *   tofEkfEn  : 1 = feed the ToF wall distances (X/Y update, mm_tof_wall.c)
 *   tofYawEkf : 1 = also feed the ToF odometry yaw increment (mm_yaw_error.c)
 *   tofFlowOff: 1 = switch the flow deck's optical flow OFF while ToF is fed
 *               (motion.disable; the down-ranger height keeps going).
 *               0 (default) = flow + ToF both feed the EKF. */
static uint8_t tofEkfEn       = 1;
static uint8_t tofYawEkf      = 1;
static uint8_t tofFlowOff     = 0;

/* (A) vertical mode switching */
static float vertEnterFront   = 0.22f;  /* m, front this close = dead end, consider up/down */
static float vertEnterOpen    = 0.30f;  /* m, rU/rD beyond this = open */
static float vertSideDiff     = 0.08f;  /* m, open beam must exceed max(rL,rR) by this */
static float vertExitFront    = 0.25f;  /* m, rU (ASC) / rD (DESC) below this + a side open = leave shaft */
static float horizOpenThresh  = 0.30f;  /* m, a horizontal beam beyond this = the shaft's exit side */
static float vertChoiceEps    = 0.05f;  /* m, both open: prefer DESC only if rD > rU + this */
static float vertMinTimeS     = 1.0f;   /* s, minimum time in a vertical mode ... */
static float vertMinDz        = 0.20f;  /* m, ... or minimum height change, before it can exit */
static float vertConfirmS     = 0.20f;  /* s, up_ok/down_ok must persist this long (hardware addition) */
static float vCruiseZ         = 0.10f;  /* m/s, max vertical speed (shaft progress and centering) */

/* (C) anticipation */
static float sinTiltEdge      = 0.42f;  /* flat-ceiling ratio h / rFU. log09 (h ~0.25 m, rFU 0.55-0.65 m)
                                         * gives ~0.42; the 45-deg nearest-in-FoV sim model gave 0.79. */
static float vbMargin         = 0.10f;  /* m, rFU above its flat-ceiling value by this = ceiling ends ahead */
static float vbFrontMax       = 0.80f;  /* m, only while the front is closing in */
static float vbHoldS          = 3.0f;   /* s, latch lifetime without re-confirmation */
/* (C') The anticipation needs the flat-ceiling / flat-floor ratio h / r of
 * the tilted beams. It was a fixed sinTiltEdge, and miscalibrated, which is
 * why (C) was off. It is now learned online in straight tunnel flight
 * (front far, ceiling / floor seen); "shaft ahead" is only declared once
 * tiltCalMinN samples have been learned. sinTiltEdge is the start value. */
static float tiltCalTauS      = 1.0f;   /* s */
static uint16_t tiltCalMinN   = 50;     /* samples (1 s at 50 Hz) */
/* (H) Wall angle from the front fan + side beams: each wall is seen by
 * the side beam (s5/s6) and the 45-deg fan beam (s0/s2); together they give
 * the UAV's yaw relative to the corridor. In straight flight the yaw
 * reference is pulled onto the corridor axis, so the UAV flies along the
 * walls instead of along a cardinal of its drifting gyro yaw. Corner turns
 * are then 90 deg from the corridor axis. Needs the fan beams (v11 only). */
static uint8_t enWallYaw      = 1;
static float wallFanMax       = 1.2f;   /* m, fan beam must hit the wall within this */
static float fanAlphaDeg      = 25.0f;  /* deg, EFFECTIVE fan-beam angle from the nose. Mounted at 45, but the
                                         * zone-averaged vl53l8cx.sN reads like ~25 deg: FL ~ 2.4 x L in straight
                                         * flight (Explogs/NoCorners_v11 log13-18, pooled 24.7 deg). Same effect
                                         * as the tilted beams' sinTiltEdge 0.42 = sin(25). */
static float wallYawAgreeDeg  = 8.0f;   /* deg, left and right estimates must agree within this */
static float wallYawMaxDeg    = 20.0f;  /* deg, max correction away from the straight-entry heading */
static float wallYawTauS      = 1.0f;   /* s, low-pass of the yaw reference toward the corridor axis */
static float graceDist        = 0.30f;  /* m, horizontal travel after a vertical leg before re-entry allowed */

/* (D) centering */
static float zcSeenMax        = 0.40f;  /* m, both walls of an axis nearer than this to center on them */
static float kZc              = 1.0f;   /* vertical centering gain */
static float kCenterX         = 0.9f;   /* fore-aft centering gain (shafts / re-align) */
/* shaft entry / climb robustness */
static float shaftHalfW       = 0.24f;  /* m, CoM-to-wall distance held when only ONE wall of an axis is seen (half the inner shaft width) */
static float shaftSettleTol   = 0.03f;  /* m, centre within this before the vertical leg starts moving */
static float shaftSettleMaxS  = 2.0f;   /* s, ... or after this long regardless */
static float vertStallS       = 2.0f;   /* s, window for "no height progress" */
static float vertStallDz      = 0.03f;  /* m, less height change than this in vertStallS = stalled */
static float vertEscapeS      = 1.0f;   /* s, how long to back away from the nearest wall after a stall */
static float vertEscapeV      = 0.05f;  /* m/s, back-away speed */
static float dCeiling         = 0.12f;  /* m, ceiling push-down threshold */
static float kCeiling         = 1.0f;

/* (E) re-align */
static float wzAlignDegS      = 45.8f;  /* deg/s (== 0.8 rad/s) */
static float alignTolDeg      = 4.0f;

/* (F) fan/tilt guard */
static float dMinFan          = 0.10f;  /* m */

/* (G) side-openness memory */
static float sideEvEps        = 0.02f;  /* m */
static float kSideYaw         = 0.5f;   /* m per rad of yaw pre-turn */

/* --- cardinal yaw lock (straight-corridor detection) --- */
static float wallSeenMax           = 0.60f;  /* m, rL/rR below this means "walls visible on both sides" */
static float horizStraightFrontMin = 0.32f;  /* m, rF above this (+ walls seen) means "confirmed straight" */

/* --- stuck detection (position-delta based, matches the MATLAB controller) --- */
static float stuckWindowS      = 1.0f;   /* s, how often progress is checked */
static float stuckProgressMin  = 0.03f;  /* m, minimum movement over stuckWindowS to NOT count as stuck */
static int8_t stuckCountEnter  = 3;   /* see app_cf21_samp_tunnel.c's identical comment -- stuckCountExit
                                        * was removed entirely, not just unused, once cornerMode's exit no
                                        * longer had a stuckCount threshold of its own. */

/* Exit detection (tunnel opened up into non-confined space) -- same
 * openCount>=3-of-4 idea as app_cf_brushless_slam_tunnel.c, applied to
 * the front fan (conservative min) + left/right/up. vl53l8cx.sN are
 * LOG_FLOAT (mm despite the type); 0 means "no detection", treated as
 * open, same convention as multiranger. */
static float exitFrontMm  = 1200.0f;
static float exitSideMm   = 1000.0f;
/* (V2-3) exitUpMm removed: the up beam is not part of exit detection. */
static float exitHoldTimeS = 0.6f;

/* Safety: land if forward progress stalls for this long, or after this
 * much total time advancing regardless. */
static float stuckTimeoutS    = 10.0f;
static float maxAdvanceTimeS  = 300.0f;   /* 180 in the 2D app; shafts add ~15 s each at vCruiseZ */

/* How long the flow deck's "initialized" flag has to read false,
 * continuously, before an in-flight state treats it as a genuine loss
 * and aborts to LAND -- see the deck-presence debounce comment at its
 * point of use. A single bad tick (I2C glitch, momentary power sag
 * under thrust/vibration) is common and does not by itself mean the
 * deck failed. */
static uint16_t deckLostMs = 300;

/* No-PC-link trigger: hold a hand this close (mm) over the up-facing
 * vl53l8cx sensor (s8 -- s9/s10 face the floor) to start the
 * mission -- fires as soon as debounceMs confirms it, no separate hold
 * duration. */
static uint16_t handTriggerMm     = 300;

/* Override kill-switch proximity threshold -- see app_cf21_samp_tunnel.c's
 * identical param for why this must stay much tighter than handTriggerMm:
 * at 300 mm the override fired on real hardware from genuine narrow-tunnel
 * geometry (ceiling/side walls, not a hand) on the same up/back/right
 * beams the ADJUST gestures use. */
static uint16_t overrideTriggerMm = 100;

/* How long a beam's raw near/far reading has to disagree with its
 * current debounced state before the state actually flips -- filters
 * single-tick sensor/hand-tremor flicker out of every gesture signal
 * (up-beam proceed/land, and the four ADJUST push/twist beams) so a
 * steady hold doesn't unpredictably reset its own timer. See Debounce. */
static uint16_t debounceMs = 100;

/* Landing: descend at a constant, gentle velocity. Motors cut once estZ
 * drops below landCutoffM, or after landMaxTime_s regardless. */
static float landSpeed   = 0.15f;
static float landCutoffM = 0.04f;

static const float takeoffTime_s   = 1.0f;
static const float landMaxTime_s   = 6.0f;
static const uint16_t loopDt_ms    = 20;   /* 50 Hz */
static const float loopDt_s        = 0.020f;
static const uint16_t deckStableMs = 500;
static const uint16_t prearmMs     = 1000;
/* Kalman reset right before takeoff (kalman.resetEstimation). On the
 * ground the flow sensor is too close to the floor to measure (PMW3901,
 * ~1.5 cm), no flow reaches the filter, and x/y + velocity drift on the IMU
 * alone (bench log42: ~1 m/s within 10 s). Taking off with that state made
 * the position hold fight a motion that wasn't there (log31). ARMING waits
 * estResetWaitMs after the reset before it records the takeoff point. */
static uint16_t estResetWaitMs = 300;
/* Floor-step guard, held thrust: damped with the vertical speed integrated
 * from the accelerometer (immune to the floor step) -- plain open loop
 * keeps any vertical speed the z loop gave the UAV before detection. */
static float kStepVz          = 0.5f;   /* thrust fraction per m/s of integrated vertical speed during the guard */
/* Reset the position/velocity PIDs when the guard ends. Off: the reset also
 * drops the velocity-loop integral that holds the hover-thrust correction,
 * so thrust fell right as the guard ended. With the integral frozen during
 * the guard (see applyStepThrust) there is nothing false to clear. */
static uint8_t stepPidReset   = 0;
/* uSD log rotation: the usddeck only finalises a file when logging stops,
 * so a crash or a pulled battery leaves the current file at 0 bytes (the
 * flight after log43 was lost this way). While logging, the file is closed
 * every logRotS and a new one started logRotGapMs later -- a crash then
 * loses at most the last logRotS. 0 = off. */
static float logRotS = 15.0f;
static uint16_t logRotGapMs = 300;
static const uint16_t armingTimeoutMs = 3000;
static const float R_INF = 10.0f;   /* m, stand-in for "no detection" beyond gating logic */
static const float RAD2DEG = 57.29577951308232f;   /* 180/pi -- avoids relying on M_PI's availability */
static const float DEG2RAD = 0.017453292519943295f;   /* pi/180 */

/* 15 samples * 20 ms = 0.3 s lookback window for closing-rate estimation. */
#define TTC_HIST_LEN 15

/* 75 samples * 20 ms = 1.5 s of approach remembered for the corner
 * turn direction -- see (G). */
#define SIDE_HIST_LEN 75

/* 15 samples * 20 ms = 0.3 s window for floor-step detection */
#define ZR_WIN 15

/* ========================= App state machine ========================= */
typedef enum {
  APP_IDLE = 0,
  APP_WAIT_FOR_DECK,
  APP_PREARM,
  APP_ARMING,
  APP_ARM_SOFTSTART,
  APP_TAKEOFF_RISE,
  APP_DESCEND,
  APP_ADJUST,
  APP_ENTER,
  APP_ADVANCE_INIT,
  APP_ADVANCE,
  APP_LAND,
  APP_HOVER       /* (V2-5) = 12: hover at cruiseHeight after DESCEND, then ADVANCE. Appended so the
                   * other samp3d.state values stay as in ver1. */
} appState_t;

static appState_t appState = APP_IDLE;

/* ========================= Logging vars ========================= */
static uint8_t fsmStateLog = 0;
static uint8_t tofEkfOnLog = 0;   /* 1 while the ToF inputs feed the EKF */
static uint8_t isTumbledLog = 0;
static uint8_t usdLoggingActiveLog = 0;
static uint8_t flowOkLog = 0;
static uint8_t armedLog = 0;
static uint8_t handNearLog = 0;
static uint8_t exitDetectedLog = 0;
static uint8_t exitArmedLog = 0;      /* 1 once enterDistM of progress has armed exit detection */

static float estXLog = 0.0f;
static float estYLog = 0.0f;
static float estZLog = 0.0f;
static float estYawDegLog = 0.0f;

static float advanceDistLog = 0.0f;   /* m, straight-line progress since takeoff */
static float closingRateLog = 0.0f;   /* m/s, positive = approaching */
static float ttcLog = 99.0f;          /* s, time-to-contact (99 = sentinel for "not approaching") */
static uint8_t frontHeldLog = 0;      /* 1 if this tick's front-fan reading was a held/stale fallback */
static uint8_t wallModeLog = 0;
static uint8_t cornerModeLog = 0;
static uint8_t hdirLog = 0;           /* 0=F 1=L 2=R 3=B */
static float vxCmdLog = 0.0f;
static float vyCmdLog = 0.0f;
static float frontBiasLog = 0.0f;
static float wallPsiLog = 0.0f;     /* deg, (H) yaw vs corridor walls, -99 = not valid */
static float adjXLog = 0.0f;
static float adjYLog = 0.0f;
static float adjYawDegLog = 0.0f;
static uint8_t landGestureLog = 0;    /* 1 once the up+back/up+right override cutoff has fired this flight */

/* 3D additions */
static uint8_t deck3dLog = 0;         /* 1 if s3/s4/s8/s9/s10 exist in the vl53l8cx log group (vertical features usable) */
static uint8_t sensorSetLog = 0;     /* navigation sensor condition in effect: 0 full, 1 Multiranger-equivalent */
static uint8_t navModeLog = 0;        /* 0=H 1=ASC 2=DESC */
static uint8_t alignOnLog = 0;        /* 1 while yaw re-aligning after a vertical leg (E) */
static uint8_t vbLatchLog = 0;        /* 0 none, 1 shaft up ahead, 2 shaft down ahead (C) */
static uint8_t nVerticalLog = 0;      /* vertical legs started this flight */
static float vzCmdLog = 0.0f;
static float rUpLog = 0.0f;           /* m, min(rUF, rUR) after hold */
static float rDownLog = 0.0f;         /* m, rD after hold */
static float zcErrLog = 0.0f;         /* m, CoM offset from tunnel mid-height (0 when not centering) */
static float sideEvLog = 0.0f;        /* m, evL - evR at the last corner entry (G) */
/* Range-status log (LOGGING ONLY -- never read by the navigator).
 * Per physical sensor s0..s10, the raw vl53l8cx.sN value encoded as:
 *   1..RNG_MAX_MM   valid, mm
 *   RNG_OOR_CODE    out of range: raw > RNG_MAX_MM, or raw == 0 (the
 *                   driver's "no detection" -- nothing within range)
 *   RNG_INV_CODE    invalid: raw < 0
 * The driver collapses "nothing in range" and "sensor not working" into 0,
 * so a dead sensor also reads RNG_OOR_CODE here; telling them apart needs
 * the target status from the deck driver itself. */
#define RNG_MAX_MM   4000.0f
#define RNG_OOR_CODE ((int16_t)(4000 + 10000))
#define RNG_INV_CODE ((int16_t)(-1))
static int16_t rngCodeLog[11];

static inline int16_t rangeCode(float mm)
{
  if (mm < 0.0f) return RNG_INV_CODE;
  if (mm <= 0.0f || mm > RNG_MAX_MM) return RNG_OOR_CODE;   /* <= 0 here means == 0 */
  return (int16_t)(mm + 0.5f);
}

static uint8_t vSeenLog = 0;        /* bit0 s8 up, bit1 s9 down-front, bit2 s10 down-rear: valid within vertFreshS */
static uint8_t shaftPhaseLog = 0;    /* 0 none, 1 settling under/over the opening, 2 climbing/descending, 3 stall escape */
static uint8_t zStepLog = 0;         /* 1 while the floor-step guard is active */
static uint8_t zMaxHitLog = 0;       /* (V2-4) 1 once the height ceiling made this flight land */
static uint8_t envCheckLog = 0;      /* 0 tunnel, 1 not a tunnel (no switch pending), 2 switch held (checking), 3 landing: not a tunnel */
static float floorLog = 0.0f;        /* m, flow-deck floor range used for centering (-1 = invalid) */
static float yawCmdLog = 0.0f;       /* deg, absolute yaw commanded by the navigator */
static float turnTargetLog = 0.0f;   /* deg, cardinal target of the current / last corner turn */

/* ========================= Helpers ========================= */
static inline float clampf(float x, float lo, float hi)
{
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

/* Cubic ease-in/ease-out (zero derivative at both x=0 and x=1) -- see
 * app_cf21_samp_tunnel.c's identical smoothstep() comment: shapes the
 * TAKEOFF_RISE/DESCEND altitude ramps so the commanded climb/descent
 * rate tapers to zero instead of cutting off abruptly, which was
 * causing the altitude to overshoot the target and settle back. */
static inline float smoothstep(float x)
{
  x = clampf(x, 0.0f, 1.0f);
  return x * x * (3.0f - 2.0f * x);
}

static inline float localGate(float d, float d_stop, float d_slow)
{
  if (d <= d_stop) return 0.0f;
  if (d >= d_slow) return 1.0f;
  return (d - d_stop) / (d_slow - d_stop);
}

/* vl53l8cx.sN read as mm (float type, per firmware); <=0 means "no
 * detection". */
static inline float mmToMOrInf(float mm, float fallback)
{
  if (mm <= 0.0f) return fallback;
  return 0.001f * mm;
}

static inline float wrapDeg180(float deg)
{
  while (deg > 180.0f) deg -= 360.0f;
  while (deg < -180.0f) deg += 360.0f;
  return deg;
}

static inline float nearestCardinalDeg(float deg)
{
  float cards[4] = {0.0f, 90.0f, 180.0f, -90.0f};
  float best = cards[0];
  float bestErr = fabsf(wrapDeg180(deg - cards[0]));
  for (int i = 1; i < 4; i++) {
    float err = fabsf(wrapDeg180(deg - cards[i]));
    if (err < bestErr) { bestErr = err; best = cards[i]; }
  }
  return best;
}

#ifndef LOG_VARID_IS_VALID
#define LOG_VARID_IS_VALID(varId) ((varId) != 0xffffu)
#endif
#ifndef PARAM_VARID_IS_VALID
#define PARAM_VARID_IS_VALID(varId) ((varId).id != 0xffffu)
#endif

/* Read a vl53l8cx beam in mm; a beam the driver doesn't log reads as 0
 * ("no detection"), never through an invalid log id. */
static inline float readMm(logVarId_t id, bool present)
{
  return present ? logGetFloat(id) : 0.0f;
}

/* ===================== (V2-1) per-sensor plane fit ===================== *
 * See the file header. Same algorithm and default thresholds as
 * tof_odometry.c (RANSAC 60 iterations, 20 mm, >= 10 inliers, planarity
 * <= 0.01), but its own copy: tof_odometry.c keeps static buffers and runs
 * in the vl53l8cx deck task, so it can't be called from this task. The fit is
 * done in the SENSOR frame (x = optical axis), so the zone orientation and
 * the mounting table don't matter for the result used here. */
/* Sensors the deck driver actually reads (vl53l8cx_api.h). With the
 * driver's default of 9, s9/s10 are never read and get no plane fit
 * (they're not used in ver2 anyway: no vertical features). */
#define PL_NS        ((vl53l8cx_NUM_SENSORS < 11) ? vl53l8cx_NUM_SENSORS : 11)
#define PL_GRID      4
#define PL_NZ        (PL_GRID * PL_GRID)
#define PL_FOV_DEG   45.0f
#define PL_DMIN_MM   30.0f
#define PL_DMAX_MM   4000.0f
#define PL_RANSAC_IT 60

static uint8_t plEnable    = 1;      /* 0 = mean everywhere (ver1 behavior) */
static float plEps         = 0.01f;  /* max planarity lambda_min / sum(lambda) (tof_odometry PLANARITY_EPS) */
static uint8_t plMinInl    = 10;     /* min RANSAC inliers of the 16 zones (tof_odometry MIN_INLIERS) */
static float plInlRatio    = 0.70f;  /* inliers / valid zones: the plane must be most of what the sensor sees */
static float plRansacMm    = 20.0f;  /* RANSAC inlier distance, mm (tof_odometry RANSAC_THRESH_MM) */
static float plMinCos      = 0.25f;  /* min cos(incidence): steeper planes amplify d_perp error by 1/cos */
static float fanAlphaPlDeg = 22.5f;  /* deg, fan angle for the wall-angle estimate while s0/s2 use planes
                                      * (mount angle, docs/vl53l8cx-position.md) */

static float plRay[PL_NZ][3];        /* zone-centre unit rays, sensor frame */
static bool plRayInit = false;
static uint32_t plSeenSeq[11];       /* vl53l8cxSensorSeq of the last fitted frame */
static bool plFitOk[11];             /* last frame was planar (always false beyond PL_NS) */
static float plAxisMm[11];           /* distance to the plane along the axis, mm */
static bool fanPlaneOn = false;      /* this tick s0/s2 use plane distances (wall-angle alpha) */

/* logs */
static float plScoreLog[11] = {-1.0f, -1.0f, -1.0f, -1.0f, -1.0f, -1.0f, -1.0f, -1.0f, -1.0f, -1.0f, -1.0f};   /* planarity of the last fit (-1 = no plane: < minInl valid zones or inliers) */
static uint16_t plOkLog = 0;         /* bit s: sensor s planar (before the pair rule) */
static uint16_t plSrcLog = 0;        /* bit s: sensor s gave the navigator its PLANE distance */
static uint8_t plNFitLog = 0;        /* fits done this tick */
static uint32_t plCalcUsLog = 0;     /* us spent fitting this tick */

static void plInitRays(void)
{
  const float step = PL_FOV_DEG * DEG2RAD / (float)PL_GRID;
  for (int z = 0; z < PL_NZ; z++) {
    float az = ((float)(z % PL_GRID) - 0.5f * (PL_GRID - 1)) * step;
    float el = ((float)(z / PL_GRID) - 0.5f * (PL_GRID - 1)) * step;
    plRay[z][0] = cosf(el) * cosf(az);
    plRay[z][1] = cosf(el) * sinf(az);
    plRay[z][2] = sinf(el);
  }
  for (int s = 0; s < PL_NS; s++) {
    plSeenSeq[s] = vl53l8cxSensorSeq[s];
    plFitOk[s] = false;
    plAxisMm[s] = 0.0f;
    plScoreLog[s] = -1.0f;
  }
  plRayInit = true;
}

/* Jacobi eigen-decomposition of a symmetric 3x3, ascending (tof_odometry.c eigenSym3). */
static void plEigenSym3(const float Ain[3][3], float w[3], float V[3][3])
{
  float A[3][3];
  memcpy(A, Ain, sizeof(A));
  for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) V[i][j] = (i == j) ? 1.0f : 0.0f;

  static const int PQ[3][2] = {{0, 1}, {0, 2}, {1, 2}};
  for (int sweep = 0; sweep < 12; sweep++) {
    float off = fabsf(A[0][1]) + fabsf(A[0][2]) + fabsf(A[1][2]);
    if (off < 1e-14f * (fabsf(A[0][0]) + fabsf(A[1][1]) + fabsf(A[2][2]) + 1e-30f)) break;
    for (int k = 0; k < 3; k++) {
      int p = PQ[k][0], q = PQ[k][1];
      if (fabsf(A[p][q]) < 1e-20f) continue;
      float theta = (A[q][q] - A[p][p]) / (2.0f * A[p][q]);
      float t = ((theta >= 0.0f) ? 1.0f : -1.0f) / (fabsf(theta) + sqrtf(theta * theta + 1.0f));
      float c = 1.0f / sqrtf(t * t + 1.0f);
      float sn = t * c;
      for (int i = 0; i < 3; i++) {
        float aip = A[i][p], aiq = A[i][q];
        A[i][p] = c * aip - sn * aiq;
        A[i][q] = sn * aip + c * aiq;
      }
      for (int i = 0; i < 3; i++) {
        float api = A[p][i], aqi = A[q][i];
        A[p][i] = c * api - sn * aqi;
        A[q][i] = sn * api + c * aqi;
      }
      for (int i = 0; i < 3; i++) {
        float vip = V[i][p], viq = V[i][q];
        V[i][p] = c * vip - sn * viq;
        V[i][q] = sn * vip + c * viq;
      }
    }
  }
  w[0] = A[0][0]; w[1] = A[1][1]; w[2] = A[2][2];
  for (int i = 0; i < 2; i++) {
    int m = i;
    for (int j = i + 1; j < 3; j++) if (w[j] < w[m]) m = j;
    if (m != i) {
      float tw = w[i]; w[i] = w[m]; w[m] = tw;
      for (int r = 0; r < 3; r++) { float tv = V[r][i]; V[r][i] = V[r][m]; V[r][m] = tv; }
    }
  }
}

/* PCA plane of the points P[idx[0..n-1]]: unit normal pointing away from
 * the sensor, perpendicular distance d > 0, planarity lambda_min / sum. */
static void plPca(const float P[PL_NZ][3], const uint8_t *idx, int n, float nrm[3], float *d, float *pl)
{
  float m[3] = {0.0f, 0.0f, 0.0f};
  for (int i = 0; i < n; i++) for (int a = 0; a < 3; a++) m[a] += P[idx[i]][a];
  for (int a = 0; a < 3; a++) m[a] /= (float)n;
  float C[3][3] = {{0}};
  for (int i = 0; i < n; i++) {
    float q[3] = {P[idx[i]][0] - m[0], P[idx[i]][1] - m[1], P[idx[i]][2] - m[2]};
    for (int a = 0; a < 3; a++) for (int b = a; b < 3; b++) C[a][b] += q[a] * q[b];
  }
  for (int a = 0; a < 3; a++) for (int b = a; b < 3; b++) { C[a][b] /= (float)n; C[b][a] = C[a][b]; }
  float w[3], V[3][3];
  plEigenSym3(C, w, V);
  nrm[0] = V[0][0]; nrm[1] = V[1][0]; nrm[2] = V[2][0];
  float sum = w[0] + w[1] + w[2];
  *pl = w[0] / ((sum > 1e-12f) ? sum : 1e-12f);
  float dd = nrm[0] * m[0] + nrm[1] * m[1] + nrm[2] * m[2];
  if (dd < 0.0f) { nrm[0] = -nrm[0]; nrm[1] = -nrm[1]; nrm[2] = -nrm[2]; dd = -dd; }
  *d = dd;
}

static uint32_t plRng = 0x12345678u;
static inline uint32_t plRand(void)
{
  plRng ^= plRng << 13; plRng ^= plRng >> 17; plRng ^= plRng << 5;
  return plRng;
}

/* Fit sensor s's latest frame. Returns -1 if the frame changed while it was
 * being copied (retry next tick), 1 planar, 0 not planar. */
static int plFitSensor(int s, uint32_t *seqOut, float *axisMm, float *score)
{
  /* Consistent copy: the TOFGET task (priority above this app task) writes
   * the 16 zones and then bumps vl53l8cxSensorSeq[s] without blocking in
   * between, so an unchanged seq means an untorn copy. */
  int16_t raw[PL_NZ];
  uint32_t s1 = vl53l8cxSensorSeq[s];
  for (int z = 0; z < PL_NZ; z++) raw[z] = vl53l8cxToFDist[s][z];
  if (vl53l8cxSensorSeq[s] != s1) return -1;
  *seqOut = s1;
  *score = -1.0f;

  static float P[PL_NZ][3];
  int N = 0;
  for (int z = 0; z < PL_NZ; z++) {
    float d = (float)raw[z];
    if (!(d > PL_DMIN_MM) || !(d < PL_DMAX_MM)) continue;
    P[N][0] = plRay[z][0] * d; P[N][1] = plRay[z][1] * d; P[N][2] = plRay[z][2] * d;
    N++;
  }
  int minInl = (plMinInl < 3) ? 3 : (int)plMinInl;
  if (N < minInl) return 0;

  static uint8_t best[PL_NZ], cur[PL_NZ];
  int bestN = 0;
  for (int it = 0; it < PL_RANSAC_IT; it++) {
    int i0 = (int)(plRand() % (uint32_t)N);
    int i1 = (int)(plRand() % (uint32_t)(N - 1)); if (i1 >= i0) i1++;
    int i2 = (int)(plRand() % (uint32_t)(N - 2));
    int lo = (i0 < i1) ? i0 : i1, hi = (i0 < i1) ? i1 : i0;
    if (i2 >= lo) i2++;
    if (i2 >= hi) i2++;
    float e1[3], e2[3];
    for (int a = 0; a < 3; a++) { e1[a] = P[i1][a] - P[i0][a]; e2[a] = P[i2][a] - P[i0][a]; }
    float n[3] = {e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0]};
    float nl = sqrtf(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
    if (nl < 1e-6f) continue;
    n[0] /= nl; n[1] /= nl; n[2] /= nl;
    int c = 0;
    for (int k = 0; k < N; k++) {
      float e = n[0] * (P[k][0] - P[i0][0]) + n[1] * (P[k][1] - P[i0][1]) + n[2] * (P[k][2] - P[i0][2]);
      if (fabsf(e) < plRansacMm) cur[c++] = (uint8_t)k;
    }
    if (c > bestN) {
      bestN = c;
      memcpy(best, cur, (size_t)c);
      if (c == N) break;
    }
  }
  if (bestN < minInl) return 0;

  /* refine on the inliers twice, then the final PCA */
  float nrm[3], d, pl;
  for (int r = 0; r < 2; r++) {
    plPca(P, best, bestN, nrm, &d, &pl);
    int c = 0;
    for (int k = 0; k < N; k++) {
      if (fabsf(nrm[0] * P[k][0] + nrm[1] * P[k][1] + nrm[2] * P[k][2] - d) < plRansacMm) cur[c++] = (uint8_t)k;
    }
    if (c < minInl) break;
    bestN = c;
    memcpy(best, cur, (size_t)c);
  }
  plPca(P, best, bestN, nrm, &d, &pl);
  *score = pl;

  if ((float)bestN < plInlRatio * (float)N) return 0;   /* two surfaces in view */
  if (pl > plEps) return 0;                              /* not flat enough */
  if (nrm[0] < plMinCos) return 0;                       /* too oblique */
  *axisMm = d / nrm[0];                                  /* along the optical axis */
  return 1;
}

/* Fit every sensor that delivered a new frame since the last tick. */
static void plUpdate(void)
{
  if (!plRayInit) plInitRays();
  uint64_t t0 = usecTimestamp();
  uint8_t nFit = 0;
  for (int s = 0; s < PL_NS; s++) {
    if (vl53l8cxSensorSeq[s] == plSeenSeq[s]) continue;
    uint32_t seq;
    float ax = 0.0f, sc = -1.0f;
    int r = plFitSensor(s, &seq, &ax, &sc);
    if (r < 0) continue;
    plSeenSeq[s] = seq;
    plFitOk[s] = (r == 1);
    if (r == 1) plAxisMm[s] = ax;
    plScoreLog[s] = sc;
    nFit++;
  }
  plCalcUsLog = (uint32_t)(usecTimestamp() - t0);
  plNFitLog = nFit;
}

/* Which physical sensors give the navigator their plane distance this tick:
 * a planar sensor on its own, except the pairs (s5, s6) and (s0, s2), which
 * use planes only when both of the pair are planar. */
static uint16_t plSelectMask(void)
{
  uint16_t ok = 0;
  if (plEnable) {
    for (int s = 0; s < PL_NS; s++) if (plFitOk[s]) ok |= (uint16_t)(1u << s);
  }
  plOkLog = ok;
  uint16_t use = ok;
  const uint16_t pairLR = (1u << 5) | (1u << 6);
  const uint16_t pairF  = (1u << 0) | (1u << 2);
  if ((ok & pairLR) != pairLR) use &= (uint16_t)~pairLR;
  if ((ok & pairF) != pairF)   use &= (uint16_t)~pairF;
  fanPlaneOn = (use & pairF) == pairF;
  plSrcLog = use;
  return use;
}


/* Absolute position + yaw setpoint (world/estimator frame). */
static void setAbsSetpoint(setpoint_t *setpoint, float x, float y, float z, float yawDeg)
{
  memset(setpoint, 0, sizeof(setpoint_t));

  setpoint->mode.x = modeAbs;
  setpoint->mode.y = modeAbs;
  setpoint->mode.z = modeAbs;
  setpoint->position.x = x;
  setpoint->position.y = y;
  setpoint->position.z = z;

  setpoint->mode.yaw = modeAbs;
  setpoint->attitude.yaw = yawDeg;
}

/* Body-frame forward/lateral velocity + absolute height/yaw. */
static void setAdvanceSetpoint(setpoint_t *setpoint, float vxBody, float vyBody, float z, float yawDeg)
{
  memset(setpoint, 0, sizeof(setpoint_t));

  setpoint->mode.z = modeAbs;
  setpoint->position.z = z;

  setpoint->mode.yaw = modeAbs;
  setpoint->attitude.yaw = yawDeg;

  setpoint->mode.x = modeVelocity;
  setpoint->mode.y = modeVelocity;
  setpoint->velocity.x = vxBody;
  setpoint->velocity.y = vyBody;
  setpoint->velocity_body = true;
}

/* Body-frame forward/lateral velocity + z VELOCITY + absolute yaw -- the
 * 3D navigator's command in APP_ADVANCE. z is never commanded as an
 * absolute height there: the flow deck's height estimate comes from its
 * downward ToF and jumps whenever the floor below changes level (top or
 * bottom of a shaft). Range-based centering in velocity is immune to that. */
static void setAdvance3DSetpoint(setpoint_t *setpoint, float vxBody, float vyBody, float vz, float yawDeg)
{
  memset(setpoint, 0, sizeof(setpoint_t));

  setpoint->mode.z = modeVelocity;
  setpoint->velocity.z = vz;

  setpoint->mode.yaw = modeAbs;
  setpoint->attitude.yaw = yawDeg;

  setpoint->mode.x = modeVelocity;
  setpoint->mode.y = modeVelocity;
  setpoint->velocity.x = vxBody;
  setpoint->velocity.y = vyBody;
  setpoint->velocity_body = true;
}

/* Floor-step guard: z open loop at the pre-step thrust (see stepGuardS),
 * trimmed away from a near ceiling / floor and damped with the accelerometer
 * vertical speed. velocity.z = the estimator's own vz keeps the z-velocity
 * PID's error -- and so its integral -- at zero during the guard: it keeps
 * running under modeDisable and would otherwise integrate the estimator's
 * false vertical speed through the step (a climb after a step up, a DROP
 * after the floor falls away, e.g. the descent hole). */
static void applyStepThrust(setpoint_t *setpoint, bool on, float thrHold, float upMm, bool zrOk, float zrM, float vzI,
                            bool vzEstOk, float vzEst)
{
  if (!on || (thrHold <= 0.0f)) return;
  if (vzEstOk) setpoint->velocity.z = vzEst;
  float thr = thrHold * clampf(1.0f - kStepVz * vzI, 0.85f, 1.15f);
  if ((upMm > 0.0f) && (upMm < stepCeilM * 1000.0f)) thr *= (1.0f - stepThrTrim);
  else if (zrOk && (zrM < stepFloorM)) thr *= (1.0f + stepThrTrim);
  setpoint->mode.z = modeDisable;
  setpoint->thrust = thr;
}

static void stopSetpoint(setpoint_t *setpoint)
{
  memset(setpoint, 0, sizeof(setpoint_t));
}

/* Fixed x/y position, constant z velocity (negative = descending,
 * positive = climbing). Used for landing, and for the opt-in
 * APP_ARM_SOFTSTART thrust ease-up (see that state's comment). NOT used
 * for TAKEOFF_RISE itself -- see that state's comment for why a
 * commanded climb RATE was tried there instead of the ramped absolute z
 * position it actually uses, and reverted on empirical evidence. */
static void setXYHoldZVelSetpoint(setpoint_t *setpoint, float x, float y, float vz, float yawDeg)
{
  memset(setpoint, 0, sizeof(setpoint_t));

  setpoint->mode.x = modeAbs;
  setpoint->mode.y = modeAbs;
  setpoint->position.x = x;
  setpoint->position.y = y;

  setpoint->mode.z = modeVelocity;
  setpoint->velocity.z = vz;

  setpoint->mode.yaw = modeAbs;
  setpoint->attitude.yaw = yawDeg;
}

/* ===================== SAMP-3D navigator state (11-beam) ===================== */
enum {
  B_FL = 0, B_C, B_FR, B_FU, B_FD, B_L, B_R, B_B, B_U, B_DF, B_DR, NB
};

enum { NAV_H = 0, NAV_ASC = 1, NAV_DESC = 2 };
enum { VB_NONE = 0, VB_UP = 1, VB_DOWN = 2 };

typedef struct {
  /* hold-last-valid + staleness (reflex layer), per beam */
  float lastValid[NB];
  float freshT[NB];

  /* wall confidence -> wall_mode (driven by the virtual-forward range) */
  float rfHist[WALL_HIST_LEN];
  uint8_t rfHistIdx;
  int8_t wallConf;
  bool wallMode;

  /* corner negotiation -- a corner is a YAW TURN to a cardinal target */
  bool cornerMode;
  int8_t turnDir;   /* +1 = left, -1 = right */
  float turnTargetDeg;   /* cardinal heading the turn ends on */
  float turnDoneT;       /* time the target was first reached (front still blocked), -1 = not yet */
  uint8_t turnSteps;     /* 90-deg steps commanded in this corner (2 = U-turn) */

  /* stuck detection (3D position-delta based) */
  float posRefX, posRefY, posRefZ;
  float tRefS;
  uint8_t stuckCount;

  /* last commanded body-frame velocity (speed-scaled dmin_eff) */
  float lastVx, lastVy, lastVz;

  /* persistent horizontal direction selector: 0=F,1=L,2=R,3=B. Stays F
   * while enRealign=1 (E); only used if re-align is disabled. */
  uint8_t hdir;

  /* yaw -- absolute-angle interface, see app_cf21_samp_tunnel.c header */
  bool yawLocked;
  float yawLockRefDeg;
  bool inStraightH, inStraightV;
  float desiredYawDeg;

  /* closing-rate / TTC memory buffer (fed from the virtual-forward range) */
  float ttcHist[TTC_HIST_LEN];
  uint16_t ttcHistIdx;
  bool ttcHistFilled;

  float missionTimeS;

  /* (A) navigation mode + vertical commitment */
  uint8_t navMode;
  float vT0, vZ0;
  uint16_t upOkTicks, downOkTicks;
  uint8_t nVertical;

  /* (D) altitude reference held while the ceiling or floor isn't seen --
   * re-captured from estZ every tick that centering is active */
  float zHold;
  /* last centred ceiling / floor distances, held when the other surface is
   * missing -- range-based, so a flow-deck floor jump can't drive it */
  float ceilRef, floorRef;
  bool ceilRefOk, floorRefOk;

  /* shaft entry / climb robustness: settle gate, stall detector, escape */
  bool vertGo;
  float zProgRef, tProgRef, escapeUntil;
  uint8_t shaftPhase;   /* 0 none, 1 settling, 2 moving, 3 escaping */

  /* environment check before mode switches */
  bool switchBlocked;   /* a mode switch was wanted this tick but the UAV is not in a tunnel */
  float blockT0;        /* when the current blocked period started, -1 = none */
  bool landRequest;     /* not a tunnel for envCheckS at a mode switch -> main loop lands */

  /* floor-step guard pre-armed after a vertical leg (main loop softens the
   * vz gains while set): cleared once the floor is re-acquired */
  bool postVertGuard;
  float pvStart, pvT0;
  uint8_t envState;     /* log: 0 tunnel, 1 not a tunnel (no switch pending), 2 switch held (checking), 3 land requested */

  /* low-passed lateral centering inputs (rL - rR, rFL - rFR) -- see centerTauS */
  float lpLat, lpFront;

  /* (H) corridor heading the yaw reference may be corrected around */
  float yawAnchorDeg;
  /* (C') learned flat-ceiling / flat-floor ratios of the tilted beams */
  float tiltRatioU, tiltRatioD;
  uint16_t tiltCalNU, tiltCalND;

  /* last time (H mode) the ceiling / floor was seen within zcSeenMax --
   * a vertical leg needs this context, see ceilCtxS */
  float tCeilSeen, tFloorSeen;

  /* (C) vertical-branch latch, (E) re-align, grace after a vertical leg */
  uint8_t vb;
  float vbT;
  bool alignOn;
  float alignTargetDeg;
  bool graceOn;
  float graceX, graceY;

  /* (G) side-openness memory: [0]=left max(rFL,rL), [1]=right max(rFR,rR) */
  float sideHist[2][SIDE_HIST_LEN];
  uint16_t sideHistIdx, sideHistCount;
  float lastSideEv;
} WelrState;

enum { HDIR_F = 0, HDIR_L = 1, HDIR_R = 2, HDIR_B = 3 };

/* r0[] seeds the hold-last-valid memory with the ACTUAL current readings
 * at reset time, not a fixed assumption -- see app_cf21_samp_tunnel.c's
 * welrStateReset() comment for why. */
static void welrStateReset(WelrState *s, float startYawDeg, const float r0[NB], float nowX, float nowY, float nowZ)
{
  memset(s, 0, sizeof(*s));
  for (int i = 0; i < NB; i++) s->lastValid[i] = r0[i];
  /* An up/down beam with no valid reading yet must start as "not seen",
   * not as fresh: its held value would be R_INF (10 m), which reads as a
   * wide-open ceiling/floor. Horizontal beams keep the original seeding. */
  const int vertCh[3] = {B_U, B_DF, B_DR};
  for (int k = 0; k < 3; k++) {
    if (r0[vertCh[k]] >= R_INF) s->freshT[vertCh[k]] = -1000.0f;
  }
  s->zHold = nowZ;
  s->blockT0 = -1.0f;
  s->tCeilSeen = -1000.0f;
  s->tFloorSeen = -1000.0f;
  s->hdir = HDIR_F;
  s->navMode = NAV_H;
  s->desiredYawDeg = startYawDeg;
  s->yawLockRefDeg = startYawDeg;
  s->yawAnchorDeg = startYawDeg;
  s->tiltRatioU = sinTiltEdge;
  s->tiltRatioD = sinTiltEdge;
  s->posRefX = nowX; s->posRefY = nowY; s->posRefZ = nowZ;
}

/* Clear the per-mode navigator memory on every H<->vertical transition --
 * rF's meaning changes discontinuously there, so wall confidence, TTC and
 * the approach memory must start over (MATLAB resetNav). */
static void welrResetNav(WelrState *s)
{
  s->cornerMode = false;
  s->wallMode = false;
  s->wallConf = 0;
  s->stuckCount = 0;
  s->yawLocked = false;
  s->inStraightH = false;
  s->inStraightV = false;
  memset(s->ttcHist, 0, sizeof(s->ttcHist));
  s->ttcHistIdx = 0;
  s->ttcHistFilled = false;
  memset(s->rfHist, 0, sizeof(s->rfHist));
  s->rfHistIdx = 0;
  s->sideHistIdx = 0;
  s->sideHistCount = 0;
}

/* Sample-and-hold fallback for a dropout/invalid (<=0 mm) reading -- see
 * app_cf21_samp_tunnel.c's holdIfInvalid() for the full rationale
 * (identical here, just applied per fan-beam). */
static float holdIfInvalid(float rawVal, bool valid, bool enableReflexSafety,
                            float *lastValid, float *freshT, float nowS)
{
  if (valid) {
    *lastValid = rawVal;
    *freshT = nowS;
    return rawVal;
  }
  if (enableReflexSafety) {
    return *lastValid;
  }
  return R_INF;
}

/* Bound the combined [vx,vy] vector by the clearance in its OWN
 * direction of travel -- see app_cf21_samp_tunnel.c's boxSpeedLimit()
 * for the full derivation (identical here). */
static void boxSpeedLimit(float *vx, float *vy, float rF, float rB, float rL, float rR,
                           float dmin, float kSafeGain)
{
  float v = sqrtf((*vx) * (*vx) + (*vy) * (*vy));
  if (v < 1e-6f) return;
  float cosT = *vx / v, sinT = *vy / v;

  float rx = (cosT >= 0.0f) ? rF : rB;
  float ry = (sinT >= 0.0f) ? rL : rR;

  float denom = fabsf(cosT) / fmaxf(rx - dmin, 1e-6f) + fabsf(sinT) / fmaxf(ry - dmin, 1e-6f);
  float vMax = fmaxf(kSafeGain / fmaxf(denom, 1e-6f), 0.0f);

  if (v > vMax) {
    float scale = vMax / v;
    *vx *= scale;
    *vy *= scale;
  }
}

/* Rotates a body-frame (dxBody=forward,dyBody=left) push-gesture nudge
 * into the world/estimator frame using the CURRENT yaw estimate -- see
 * app_cf21_samp_tunnel.c's identical helper for the full rationale and
 * the "ASSUMED SIGN CONVENTION" note in this file's header. */
static void nudgeWorldXY(float dxBody, float dyBody, float yawDeg, float *worldX, float *worldY)
{
  float yawRad = yawDeg * DEG2RAD;
  float c = cosf(yawRad), s = sinf(yawRad);
  *worldX += dxBody * c - dyBody * s;
  *worldY += dxBody * s + dyBody * c;
}

/* A real hand is never perfectly still, and a beam reading right at the
 * handTriggerMm threshold can flicker false for a tick or two even while
 * a gesture is genuinely being held continuously -- see
 * app_cf21_samp_tunnel.c's identical Debounce comment for the full
 * rationale. This debounces a raw boolean against noise in EITHER
 * direction: the confirmed output only flips once the raw signal has
 * disagreed with it continuously for debounceMs. */
typedef struct {
  bool state;             /* debounced/confirmed output */
  uint32_t changeTick;     /* 0 = raw currently agrees with state; else when it first didn't */
} Debounce;

static bool debounceTick(Debounce *db, bool raw, uint32_t nowTick, uint16_t debounceMs)
{
  if (raw == db->state) {
    db->changeTick = 0;
  } else {
    if (db->changeTick == 0) {
      db->changeTick = nowTick;
    } else if ((nowTick - db->changeTick) > M2T(debounceMs)) {
      db->state = raw;
      db->changeTick = 0;
    }
  }
  return db->state;
}

/* ===================== Hand-gesture position/yaw trim (APP_ADJUST) =====================
 * Identical mechanism to app_cf21_samp_tunnel.c's gesturePairTick() --
 * see that file's comment block for the full rationale. The FRONT side
 * of the front/back pair is fed the OR of the 3 front-fan beams here
 * (computed at the call site in APP_ADJUST), everything else is
 * deck-agnostic. */
typedef struct {
  uint32_t aNearSinceTick;   /* 0 = not currently near */
  uint32_t bNearSinceTick;
  bool eventFired;           /* latched once per gesture, cleared once BOTH sides go far */
} GesturePair;

enum { GESTURE_NONE = 0, GESTURE_A = 1, GESTURE_B = 2, GESTURE_BOTH = 3 };

static int gesturePairTick(GesturePair *gp, bool aRaw, bool bRaw, uint32_t nowTick, uint16_t holdMs)
{
  if (aRaw) { if (gp->aNearSinceTick == 0) gp->aNearSinceTick = nowTick; }
  else { gp->aNearSinceTick = 0; }
  if (bRaw) { if (gp->bNearSinceTick == 0) gp->bNearSinceTick = nowTick; }
  else { gp->bNearSinceTick = 0; }

  bool aConfirmed = (gp->aNearSinceTick != 0) && ((nowTick - gp->aNearSinceTick) > M2T(holdMs));
  bool bConfirmed = (gp->bNearSinceTick != 0) && ((nowTick - gp->bNearSinceTick) > M2T(holdMs));

  int result = GESTURE_NONE;
  if (!gp->eventFired) {
    if (aConfirmed && bConfirmed) {
      result = GESTURE_BOTH;
      gp->eventFired = true;
    } else if (aConfirmed && !bRaw) {
      result = GESTURE_A;
      gp->eventFired = true;
    } else if (bConfirmed && !aRaw) {
      result = GESTURE_B;
      gp->eventFired = true;
    }
  }

  if (!aRaw && !bRaw) {
    gp->eventFired = false;
  }

  return result;
}

/* ===================== SAMP-3D helpers ===================== */
static inline bool bothSeen(float a, float b, float thr)
{
  return (a < thr) && (b < thr);
}

/* Bound the velocity component along beam direction (nA,nB) in the (a,b)
 * plane by the clearance that beam reports; remove only the excess along
 * the beam, so the perpendicular component (e.g. centering) is untouched.
 * (F) -- MATLAB dir_guard(). */
static void dirGuard(float *a, float *b, float nA, float nB, float r, float dLim, float kSafeGain)
{
  float comp = (*a) * nA + (*b) * nB;
  float cap = kSafeGain * fmaxf(r - dLim, 0.0f);
  if (comp > cap) {
    *a -= (comp - cap) * nA;
    *b -= (comp - cap) * nB;
  }
}

/* Step an absolute yaw target toward goalDeg by at most maxStepDeg. */
static float yawToward(float curDeg, float goalDeg, float maxStepDeg)
{
  float e = wrapDeg180(goalDeg - curDeg);
  return wrapDeg180(curDeg + clampf(e, -maxStepDeg, maxStepDeg));
}

/* Mode-switch gate: allow the switch only while the UAV is still in a
 * tunnel. Otherwise record that a switch is being held back (the caller
 * hovers, re-checks every tick, and lands after envCheckS). */
static bool envGate(WelrState *s, bool confinedNow)
{
  if (!envCheckEn || confinedNow) return true;
  s->switchBlocked = true;
  return false;
}

typedef struct {
  float vxBody, vyBody, vz, yawDeg;
  float closingRate, ttc, frontBias, rU, rD, zcErr;
  float wallPsiDeg;   /* (H) yaw relative to the corridor walls, deg (-99 = not valid) */
  uint8_t vSeen;   /* bit0 up (s8), bit1 down-front (s9), bit2 down-rear (s10) fresh */
  uint8_t held;
} WelrOut;

/* ===================== SAMP-3D navigator tick ===================== *
 * Port of matlab_samp3d_vl53l8cx11/ctrl_samp3d_vl53l8cx11.m onto the
 * 9-beam app's welrTick() structure (absolute-yaw interface, 50 Hz).
 * Inputs: raw ranges in m (R_INF if invalid) + validity per beam, and the
 * estimator pose (used only for stuck detection, the grace distance and
 * the vertical commitment height -- never as an altitude target). */
static void welrTick(WelrState *s, float dt, float estX, float estY, float estZ, float estYawDeg,
                     const float rIn[NB], const bool vIn[NB], const bool use[NB], bool use3d,
                     float zrM, bool zrValid,
                     bool enableReflexSafety, bool enableMemoryTtc, WelrOut *o)
{
  s->missionTimeS += dt;
  float t = s->missionTimeS;
  float dmin = dMin;

  /* Sensor mask (samp3d.sensorSet): which beam GROUPS the navigator may
   * use. Every feature that needs a masked group is switched off, so the
   * same algorithm runs with less information -- the experiment compares
   * sensing, not planning. */
  bool fanOK   = use[B_FL] && use[B_FR];   /* +-45 deg front fan        */
  bool tiltOK  = use[B_FU] && use[B_FD];   /* +-30 deg tilted pair      */
  bool downOK2 = use[B_DF] && use[B_DR];   /* the two down beams s9/s10 */

  /* -------- hold-last-valid (reflex layer), every beam -------- */
  float r[NB];
  for (int i = 0; i < NB; i++) {
    r[i] = holdIfInvalid(rIn[i], vIn[i], enableReflexSafety, &s->lastValid[i], &s->freshT[i], t);
  }
  o->held = fanOK ? ((vIn[B_FL] && vIn[B_C] && vIn[B_FR]) ? 0 : 1) : (vIn[B_C] ? 0 : 1);

  float rFL0 = r[B_FL], rC0 = r[B_C], rFR0 = r[B_FR];
  float rFU0 = r[B_FU], rFD0 = r[B_FD];
  float rL0 = r[B_L], rR0 = r[B_R], rB0 = r[B_B];
  /* Up/down beams count only while FRESH (valid within vertFreshS). A
   * held value can be R_INF from a beam that never reported, which would
   * otherwise read as "ceiling/floor wide open": centering silently off,
   * down_ok true at every dead end, and no floor protection. */
  bool uSeen  = (t - s->freshT[B_U])  < vertFreshS;
  bool dfSeen = (t - s->freshT[B_DF]) < vertFreshS;
  bool drSeen = (t - s->freshT[B_DR]) < vertFreshS;
  bool dSeenAny  = dfSeen || drSeen;
  bool dSeenBoth = dfSeen && drSeen;

  /* Fresh values -- for OPENING decisions (shaft ahead, up_ok/down_ok). */
  float rU0 = uSeen ? r[B_U] : R_INF;
  float rD0 = R_INF, rDmax = 0.0f;           /* (B) min = conservative "below", max = "some opening below" */
  if (dfSeen) { rD0 = fminf(rD0, r[B_DF]); rDmax = fmaxf(rDmax, r[B_DF]); }
  if (drSeen) { rD0 = fminf(rD0, r[B_DR]); rDmax = fmaxf(rDmax, r[B_DR]); }
  if (!downOK2) {
    /* Multiranger-equivalent set: no down beams, the only "below" sensor
     * is the flow deck's ToF -- it alone decides "floor open below". */
    dfSeen = drSeen = false;
    dSeenAny = dSeenBoth = zrValid;
    rD0 = zrValid ? zrM : R_INF;
    rDmax = zrValid ? zrM : 0.0f;
  }

  /* SAFETY values -- for the ceiling/floor clamps. Never "unknown = open":
   * the ceiling keeps its last valid reading (hold-last-valid) even if s8
   * drops out for a while (too close, bad zone status) -- otherwise the
   * clamp vanishes exactly when the UAV is pressed against the ceiling.
   * The floor is the flow deck's own straight-down ToF (range.zrange),
   * which is what takeoff and the estimator already rely on. */
  float rUsafe = r[B_U];
  float rDsafe = zrValid ? zrM : (downOK2 ? fminf(r[B_DF], r[B_DR]) : R_INF);

  /* Floor distance for CENTERING: the flow deck's zrange (straight down,
   * under the CoM). s9/s10 are used only to detect holes (DESC). A
   * down-facing vl53l8cx that sees the UAV's own battery/legs/flow deck
   * reads a few cm; centering on that drove the UAV to the ceiling. */
  bool floorKnown = zrValid;
  float floorM = zrM;

  float rF0 = (frontAgg == 1 && fanOK) ? fminf(rFL0, fminf(rC0, rFR0)) : rC0;   /* (F) */
  float frontBias = fanOK ? (rFL0 - rFR0) : 0.0f;    /* >0: more open to the left */
  float frontOpen = fanOK ? fmaxf(rFL0, fmaxf(rC0, rFR0)) : rC0;
  o->frontBias = frontBias;
  o->rU = rU0;
  o->rD = rD0;
  o->vSeen = (uint8_t)((uSeen ? 1 : 0) | (dfSeen ? 2 : 0) | (drSeen ? 4 : 0));

  /* -------- environment check (used before every mode switch) -------- */
  bool envF = rC0 < confineM, envB = rB0 < confineM;
  bool envL = rL0 < confineM, envR = rR0 < confineM;
  /* (V2-3) the ceiling is a transparent panel: s8 can't tell "ceiling" from
   * "open", so it is not counted. The floor takes its place in the second
   * condition -- an L-corner (front + one side + floor) must still pass. */
  bool envD = floorKnown ? (floorM < confineM) : (dSeenAny && (rD0 < confineM));
  int envN = (envF?1:0) + (envB?1:0) + (envL?1:0) + (envR?1:0) + (envD?1:0);
  bool confinedNow = (envN >= (int)confineMin) && (envD || (envL && envR) || (envF && envB));
  s->switchBlocked = false;

  /* -------- ceiling / floor context --------
   * Only an opening in a ceiling (floor) the UAV was actually flying under
   * (over) can be a shaft -- see ceilCtxS. */
  bool inH = (s->navMode == NAV_H);
  if (inH && uSeen && (rU0 < zcSeenMax)) s->tCeilSeen = t;
  if (inH && floorKnown && (floorM < zcSeenMax)) s->tFloorSeen = t;
  bool ceilCtx  = (t - s->tCeilSeen)  < ceilCtxS;
  bool floorCtx = (t - s->tFloorSeen) < ceilCtxS;

  /* -------- (H) wall angle from the front fan + side beams --------
   * Side beam: the wall is (L + OFF_S) cos(psi) away. Fan beam (mounted at
   * FAN_PX, FAN_PY, 45 deg): FAN_PX sin(psi) + FAN_PY cos(psi) + FL sin(45+psi).
   * Equal for the same wall, so
   *   tan(psi) = (L + OFF_S - FAN_PY - FL sin(a)) / (FL cos(a) + FAN_PX),  a = fanAlphaDeg
   * and mirrored on the right. psi > 0: nose turned left of the corridor.
   * Both walls must be seen and agree; a side opening ahead lengthens one
   * fan beam and breaks the agreement. */
  bool psiValid = false;
  float psiRad = 0.0f;
  if (fanOK && enWallYaw && inH && !s->cornerMode && !s->alignOn && (s->hdir == HDIR_F) &&
      vIn[B_L] && vIn[B_R] && vIn[B_FL] && vIn[B_FR] &&
      (rL0 < wallSeenMax) && (rR0 < wallSeenMax) && (rFL0 < wallFanMax) && (rFR0 < wallFanMax)) {
    /* (V2-1) plane distances are along the true axis -> mount angle;
     * zone means read like a ~25 deg beam -> calibrated fanAlphaDeg */
    float aDeg = fanPlaneOn ? fanAlphaPlDeg : fanAlphaDeg;
    float sa = sinf(aDeg * DEG2RAD), ca = cosf(aDeg * DEG2RAD);   /* effective beam angle */
    float pL = atanf((rL0 + OFF_S - FAN_PY - rFL0 * sa) / (rFL0 * ca + FAN_PX));
    float pR = -atanf((rR0 + OFF_S - FAN_PY - rFR0 * sa) / (rFR0 * ca + FAN_PX));
    float pM = 0.5f * (pL + pR);
    if ((fabsf(pL - pR) < wallYawAgreeDeg * DEG2RAD) && (fabsf(pM) < wallYawMaxDeg * DEG2RAD)) {
      psiValid = true;
      psiRad = pM;
    }
  }
  o->wallPsiDeg = psiValid ? psiRad * RAD2DEG : -99.0f;

  /* -------- (C') learn the tilted beams' flat ratios (see tiltCalTauS) -------- */
  if (tiltOK && inH && s->inStraightH && !s->cornerMode && !s->alignOn && (rF0 > vbFrontMax)) {
    float ac = dt / (tiltCalTauS + dt);
    if (uSeen && (rU0 < zcSeenMax) && vIn[B_FU] && (rFU0 > 0.05f)) {
      float ratio = (rU0 + OFF_U - Z_FU) / rFU0;
      if ((ratio > 0.15f) && (ratio < 1.0f)) {
        s->tiltRatioU += ac * (ratio - s->tiltRatioU);
        if (s->tiltCalNU < 60000) s->tiltCalNU++;
      }
    }
    if (dSeenAny && (rD0 < zcSeenMax) && vIn[B_FD] && (rFD0 > 0.05f)) {
      float ratio = (rD0 + OFF_D - Z_FD) / rFD0;
      if ((ratio > 0.15f) && (ratio < 1.0f)) {
        s->tiltRatioD += ac * (ratio - s->tiltRatioD);
        if (s->tiltCalND < 60000) s->tiltCalND++;
      }
    }
  }

  /* -------- (C) vertical-branch anticipation -------- */
  if (s->graceOn) {
    float dg = sqrtf((estX - s->graceX) * (estX - s->graceX) + (estY - s->graceY) * (estY - s->graceY));
    if (dg > graceDist) s->graceOn = false;
  }
  /* A shaft junction is a dead end with BOTH sides closed. If a side is
   * open it's a horizontal corner: never latch, and drop an existing
   * latch, so corner_mode can turn (log09: an open left side + latch =
   * sideways slide with the yaw held). */
  bool sidesClosed = (rL0 < wallSeenMax) && (rR0 < wallSeenMax);
  if (use3d && enAnticip && tiltOK && inH && !s->graceOn && !s->alignOn && sidesClosed) {
    float hU = rU0 + OFF_U - Z_FU;            /* ceiling height above the rFU mount */
    float hD = rD0 + OFF_D - Z_FD;            /* floor depth below the rFD mount */
    float fuFlat = hU / s->tiltRatioU;   /* (C') learned, see tiltCalTauS */
    float fdFlat = hD / s->tiltRatioD;
    bool closing = (rF0 < vbFrontMax);
    bool upAhead   = closing && (s->tiltCalNU >= tiltCalMinN) && uSeen && (rU0 < zcSeenMax) && (rFU0 > fuFlat + vbMargin);
    bool downAhead = closing && (s->tiltCalND >= tiltCalMinN) && dSeenAny && (rD0 < zcSeenMax) && (rFD0 > fdFlat + vbMargin);
    if (upAhead || (closing && ceilCtx && uSeen && rU0 > vertEnterOpen)) {
      s->vb = VB_UP; s->vbT = t;
    } else if (downAhead || (closing && floorCtx && dSeenAny && rDmax > vertEnterOpen)) {
      s->vb = VB_DOWN; s->vbT = t;
    }
  }
  if ((s->vb != VB_NONE) && (((t - s->vbT) > vbHoldS) || !inH || !sidesClosed)) {
    s->vb = VB_NONE;
  }

  /* -------- (A) navigation mode selection -------- */
  bool frontTight = (rF0 < vertEnterFront);
  bool upOk   = ceilCtx && uSeen && (rU0 > vertEnterOpen) && ((rU0 - fmaxf(rL0, rR0)) > vertSideDiff);
  bool downOk = floorCtx && dSeenBoth && (rD0 > vertEnterOpen) && ((rD0 - fmaxf(rL0, rR0)) > vertSideDiff) &&
                (!floorKnown || (floorM > vertEnterOpen));   /* the flow deck must agree the floor dropped away */
  /* hardware addition: must persist vertConfirmS (see file header) */
  s->upOkTicks   = upOk   ? (uint16_t)(s->upOkTicks + (s->upOkTicks < 60000 ? 1 : 0))   : 0;
  s->downOkTicks = downOk ? (uint16_t)(s->downOkTicks + (s->downOkTicks < 60000 ? 1 : 0)) : 0;
  bool upOkC   = ((float)s->upOkTicks * dt) >= vertConfirmS;
  bool downOkC = ((float)s->downOkTicks * dt) >= vertConfirmS;

  if (use3d) {
    if (inH) {
      if (frontTight && !s->graceOn && !s->alignOn) {
        uint8_t m = NAV_H;
        if (upOkC && !downOkC) {
          m = NAV_ASC;
        } else if (downOkC && !upOkC) {
          m = NAV_DESC;
        } else if (upOkC && downOkC) {
          m = ((s->vb == VB_DOWN) || (rD0 > rU0 + vertChoiceEps)) ? NAV_DESC : NAV_ASC;
        }
        if ((m != NAV_H) && !envGate(s, confinedNow)) m = NAV_H;   /* check the environment first */
        if (m != NAV_H) {
          DEBUG_PRINT("H -> %s (rC=%.2f rU=%.2f rD=%.2f)\n", (m == NAV_ASC) ? "ASC" : "DESC",
                      (double)rC0, (double)rU0, (double)rD0);
          s->navMode = m;
          s->vT0 = t;
          s->vertGo = false;          /* settle before moving -- see the vertical branch */
          s->escapeUntil = -1.0f;
          s->vZ0 = estZ;
          if (s->nVertical < 255) s->nVertical++;
          s->vb = VB_NONE;
          welrResetNav(s);
          s->yawLockRefDeg = nearestCardinalDeg(estYawDeg);
          s->yawLocked = true;
          s->desiredYawDeg = s->yawLockRefDeg;
        }
      }
    } else {
      bool commitOk = ((t - s->vT0) > vertMinTimeS) || (fabsf(estZ - s->vZ0) > vertMinDz);
      float rEnd = (s->navMode == NAV_ASC) ? rU0 : (floorKnown ? floorM : rD0);
      float hv[4];
      hv[0] = rC0; hv[1] = rL0; hv[2] = rR0; hv[3] = rB0;
      int idxMax = 0;
      for (int i = 1; i < 4; i++) if (hv[i] > hv[idxMax]) idxMax = i;
      bool horizOpen = hv[idxMax] > horizOpenThresh;
      /* hard cap on a single vertical leg -- never climb/descend forever */
      bool tooFar = fabsf(estZ - s->vZ0) > vertMaxDz;
      if (tooFar) {
        DEBUG_PRINT("Vertical leg exceeded vertMaxDz -> H (hold)\n");
        idxMax = 0;
      }
      bool exitWanted = tooFar || (commitOk && (rEnd < vertExitFront) && horizOpen);
      if (exitWanted && envGate(s, confinedNow)) {   /* check the environment first */
        const float dpsi[4] = {0.0f, 90.0f, -90.0f, 180.0f};
        DEBUG_PRINT("%s -> H, open side %d\n", (s->navMode == NAV_ASC) ? "ASC" : "DESC", idxMax);
        s->navMode = NAV_H;
        s->alignTargetDeg = nearestCardinalDeg(estYawDeg + dpsi[idxMax]);
        s->alignOn = enRealign && (idxMax != 0);
        if (!enRealign) s->hdir = (uint8_t)idxMax;
        s->graceOn = true;
        s->graceX = estX;
        s->graceY = estY;
        s->zHold = estZ;
        s->postVertGuard = true; s->pvStart = t; s->pvT0 = -1.0f;   /* a floor step is coming */
        s->ceilRef = rU0;     s->ceilRefOk  = uSeen && (rU0 < zcSeenMax);       /* e.g. top of an up-shaft */
        s->floorRef = floorM; s->floorRefOk = floorKnown && (floorM < zcSeenMax); /* e.g. bottom of a down-shaft */
        welrResetNav(s);
      }
    }
  }
  inH = (s->navMode == NAV_H);

  /* -------- pre-armed floor-step guard: clear once the floor is back -------- */
  if (s->postVertGuard) {
    if (inH && floorKnown && (floorM < zcSeenMax)) {
      if (s->pvT0 < 0.0f) s->pvT0 = t;
      if ((t - s->pvT0) > postVertSettleS) s->postVertGuard = false;
    } else {
      s->pvT0 = -1.0f;
    }
    if ((t - s->pvStart) > postVertMaxS) s->postVertGuard = false;
  }

  /* -------- virtual frame -------- */
  float rF, rB, rL, rR;
  if (s->navMode == NAV_ASC) {
    /* SAFETY (held) values: a fresh-only rU would read R_INF the moment s8
     * drops out near the top of a shaft -- full-speed climb into the ceiling. */
    rF = rUsafe; rB = rDsafe; rL = rL0; rR = rR0;
  } else if (s->navMode == NAV_DESC) {
    rF = floorKnown ? floorM : rDsafe; rB = rUsafe; rL = rL0; rR = rR0;
  } else {
    switch (s->hdir) {
      case HDIR_L: rF = rL0; rB = rR0; rL = rB0; rR = rF0; break;
      case HDIR_R: rF = rR0; rB = rL0; rL = rF0; rR = rB0; break;
      case HDIR_B: rF = rB0; rB = rF0; rL = rR0; rR = rL0; break;
      default:     rF = rF0; rB = rB0; rL = rL0; rR = rR0; break;
    }
  }

  float vxUb = kSafe * fmaxf(rF - dmin, 0.0f);
  float vxLb = -kSafe * fmaxf(rB - dmin, 0.0f);
  float vyUb = kSafe * fmaxf(rL - dmin, 0.0f);
  float vyLb = -kSafe * fmaxf(rR - dmin, 0.0f);

  /* -------- wall-confidence history -> wall_mode -------- */
  s->rfHist[s->rfHistIdx] = rF;
  s->rfHistIdx = (uint8_t)((s->rfHistIdx + 1) % WALL_HIST_LEN);
  float rfMean = 0.0f;
  for (int i = 0; i < WALL_HIST_LEN; i++) rfMean += s->rfHist[i];
  rfMean /= (float)WALL_HIST_LEN;
  float rfVar = 0.0f;
  for (int i = 0; i < WALL_HIST_LEN; i++) {
    float d = s->rfHist[i] - rfMean;
    rfVar += d * d;
  }
  float rfStd = sqrtf(rfVar / (float)WALL_HIST_LEN);
  bool wallSuggest = (rfMean < wallActiveMax) && (rfMean > (dmin + frontActiveMinMargin)) && (rfStd < wallStdTh);
  int16_t wc = s->wallConf + (wallSuggest ? 1 : -1);
  if (wc > wallConfMax) wc = wallConfMax;
  if (wc < -wallConfMax) wc = -wallConfMax;
  s->wallConf = (int8_t)wc;
  if (!s->wallMode) {
    if (s->wallConf >= wallConfEnter) s->wallMode = true;
  } else {
    if (s->wallConf <= wallConfExit) s->wallMode = false;
  }

  /* -------- closing-rate / time-to-contact (TTC) -------- */
  float gateTtc = 1.0f;
  float closingRate = 0.0f;
  float ttc = 99.0f;
  if (enableMemoryTtc) {
    float oldestRF = s->ttcHist[s->ttcHistIdx];
    s->ttcHist[s->ttcHistIdx] = rF;
    s->ttcHistIdx = (uint16_t)((s->ttcHistIdx + 1) % TTC_HIST_LEN);
    if (s->ttcHistIdx == 0) s->ttcHistFilled = true;
    if (s->ttcHistFilled) {
      closingRate = (oldestRF - rF) / ((float)TTC_HIST_LEN * loopDt_s);
      if (closingRate > ttcRateEps) ttc = rF / closingRate;
    }
    gateTtc = localGate(ttc, ttcStopS, ttcSlowS);
    if (s->wallMode || s->cornerMode) gateTtc = 1.0f;
  }
  o->closingRate = closingRate;
  o->ttc = ttc;

  /* -------- stuck detection (3D progress; not while re-aligning) -------- */
  if ((t - s->tRefS) >= stuckWindowS) {
    float dx = estX - s->posRefX, dy = estY - s->posRefY, dz = estZ - s->posRefZ;
    float dp = sqrtf(dx * dx + dy * dy + dz * dz);
    s->posRefX = estX; s->posRefY = estY; s->posRefZ = estZ;
    s->tRefS = t;
    if ((dp < stuckProgressMin) && !s->alignOn) {
      if (s->stuckCount < 50) s->stuckCount++;
    } else {
      if (s->stuckCount > 0) s->stuckCount--;
    }
  }

  /* -------- (G) side-openness memory -------- */
  if (inH && !s->cornerMode && !s->alignOn) {
    s->sideHist[0][s->sideHistIdx] = fanOK ? fmaxf(rFL0, rL0) : rL0;
    s->sideHist[1][s->sideHistIdx] = fanOK ? fmaxf(rFR0, rR0) : rR0;
    s->sideHistIdx = (uint16_t)((s->sideHistIdx + 1) % SIDE_HIST_LEN);
    if (s->sideHistCount < SIDE_HIST_LEN) s->sideHistCount++;
  }
  float evL = 0.0f, evR = 0.0f;
  for (uint16_t i = 0; i < s->sideHistCount; i++) {
    evL = fmaxf(evL, s->sideHist[0][i]);
    evR = fmaxf(evR, s->sideHist[1][i]);
  }

  /* -------- corner mode (horizontal only) -------- */
  bool vbActive = inH && (s->vb != VB_NONE);
  if (!inH || s->alignOn) {
    s->cornerMode = false;
  } else if (!s->cornerMode) {
    if (!vbActive && ((rF < cornerEnter) || (s->stuckCount >= (uint8_t)stuckCountEnter)) &&
        envGate(s, confinedNow)) {   /* check the environment first */
      s->cornerMode = true;
      /* (H) turn relative to the corridor axis when the yaw was aligned to the walls */
      float cornerBaseDeg = s->yawLocked ? s->yawLockRefDeg : nearestCardinalDeg(estYawDeg);
      float yawDevRad = wrapDeg180(estYawDeg - cornerBaseDeg) * DEG2RAD;
      float ev = (evL - evR) + kSideYaw * yawDevRad;
      s->lastSideEv = ev;
      if (enSideMemory && (s->hdir == HDIR_F) && (fabsf(ev) > sideEvEps)) {
        s->turnDir = (ev > 0.0f) ? 1 : -1;
      } else if (fabsf(rL - rR) < tieEps) {
        if ((s->hdir == HDIR_F) && (fabsf(frontBias) > tieEps)) {
          s->turnDir = (frontBias > 0.0f) ? 1 : -1;
        } else {
          s->turnDir = (rL >= rR) ? 1 : -1;
        }
      } else {
        s->turnDir = (rL >= rR) ? 1 : -1;
      }
      /* The turn is a 90-deg yaw to the next cardinal heading on the
       * open side -- the UAV must END facing the new corridor so its
       * forward sensors look down it. */
      s->turnTargetDeg = wrapDeg180(cornerBaseDeg + 90.0f * (float)s->turnDir);
      s->turnDoneT = -1.0f;
      s->turnSteps = 1;
      s->desiredYawDeg = estYawDeg;   /* start the yaw ramp from where the UAV actually is */
      s->yawLocked = false;
      s->inStraightH = false;
      s->inStraightV = false;
      DEBUG_PRINT("Corner: turn %s to %.0f deg\n", (s->turnDir > 0) ? "LEFT" : "RIGHT", (double)s->turnTargetDeg);
    }
  } else {
    /* Exit only once the yaw turn is COMPLETE and the front is open.
     * Exiting on front distance alone (the 2D app's rule) ended corners
     * after a partial turn whenever the centre beam glimpsed down the new
     * branch -- the UAV then flew on at that partial heading, or slid
     * sideways. stuckCount still doesn't gate the exit (see the 2D app). */
    bool turnDone = fabsf(wrapDeg180(s->turnTargetDeg - estYawDeg)) < cornerYawTolDeg;
    if (turnDone && (rF > cornerExit)) {
      s->cornerMode = false;
      s->yawLockRefDeg = s->turnTargetDeg;   /* hold the new corridor heading */
      s->yawLocked = true;
      s->desiredYawDeg = s->turnTargetDeg;
      s->sideHistCount = 0;   /* the branch just taken is no longer "ahead" */
      s->sideHistIdx = 0;
      s->stuckCount = 0;
    } else if (turnDone) {
      /* Facing the target but still blocked: give it cornerDwellS to creep
       * in, then treat it as a dead end and turn another 90 deg the same way. */
      if (s->turnDoneT < 0.0f) s->turnDoneT = t;
      if (((t - s->turnDoneT) > cornerDwellS) && (s->turnSteps < 3)) {
        s->turnTargetDeg = wrapDeg180(s->turnTargetDeg + 90.0f * (float)s->turnDir);
        s->turnSteps++;
        s->turnDoneT = -1.0f;
        DEBUG_PRINT("Corner: still blocked -> extend turn to %.0f deg\n", (double)s->turnTargetDeg);
      }
    } else {
      s->turnDoneT = -1.0f;
    }
  }

  /* -------- straight-tunnel / straight-shaft detection + cardinal yaw lock -------- */
  bool straightHNow = inH && !s->cornerMode && !s->alignOn && (rF > horizStraightFrontMin) &&
                      (rL < wallSeenMax) && (rR < wallSeenMax);
  bool straightVNow = !inH && (rC0 < wallSeenMax) && (rB0 < wallSeenMax) &&
                      (rL0 < wallSeenMax) && (rR0 < wallSeenMax);
  if (straightHNow && !s->inStraightH) {
    s->inStraightH = true; s->inStraightV = false;
    /* (H) keep a corridor-aligned reference from before (corner exit, an
     * earlier straight) if it's close; otherwise the nearest cardinal */
    s->yawAnchorDeg = (fabsf(wrapDeg180(estYawDeg - s->yawLockRefDeg)) < 30.0f) ? s->yawLockRefDeg
                                                                                : nearestCardinalDeg(estYawDeg);
    s->yawLockRefDeg = s->yawAnchorDeg;
    if (psiValid) s->yawLockRefDeg = wrapDeg180(estYawDeg - psiRad * RAD2DEG);
    s->yawLocked = true;
    s->desiredYawDeg = s->yawLockRefDeg;
  } else if (!straightHNow && s->inStraightH) {
    s->inStraightH = false;
    if (inH) s->yawLocked = false;
  }
  /* (H) in straight flight, pull the yaw reference onto the corridor axis */
  if (s->inStraightH && s->yawLocked && psiValid) {
    float aw = dt / (wallYawTauS + dt);
    float hw = wrapDeg180(estYawDeg - psiRad * RAD2DEG);
    s->yawLockRefDeg = wrapDeg180(s->yawLockRefDeg + aw * wrapDeg180(hw - s->yawLockRefDeg));
    float dA = clampf(wrapDeg180(s->yawLockRefDeg - s->yawAnchorDeg), -wallYawMaxDeg, wallYawMaxDeg);
    s->yawLockRefDeg = wrapDeg180(s->yawAnchorDeg + dA);
  }
  if (straightVNow && !s->inStraightV) {
    s->inStraightV = true; s->inStraightH = false;
    s->yawLockRefDeg = nearestCardinalDeg(estYawDeg);
    s->yawLocked = true;
    s->desiredYawDeg = s->yawLockRefDeg;
  } else if (!straightVNow && s->inStraightV) {
    s->inStraightV = false;
  }

  /* -------- (D) centering terms --------
   * Lateral inputs are low-passed (centerTauS): on hardware the side
   * difference and the front-fan asymmetry are noisy enough that the raw
   * terms alone saturated yCenterMax, giving a bang-bang +-0.10 m/s
   * sideways zigzag (log10). The filters restart from the raw value while
   * turning / re-aligning / in a shaft, where "left/right" changes meaning. */
  {
    float a = dt / (centerTauS + dt);
    if (s->cornerMode || s->alignOn || !inH) {
      s->lpLat = rL - rR;
      s->lpFront = frontBias;
    } else {
      /* (H) perpendicular wall distances when the wall angle is known */
      float latIn = psiValid ? ((rL0 - rR0) * cosf(psiRad)) : (rL - rR);
      s->lpLat += a * (latIn - s->lpLat);
      s->lpFront += a * (frontBias - s->lpFront);
    }
  }
  float yCenterLat = kCenter * s->lpLat;

  /* Shaft / re-align centering (vertical modes and align only). With BOTH
   * walls of an axis seen: centre between them. With only ONE seen, hold
   * the CoM shaftHalfW from it -- at the bottom of an up-shaft the back
   * beam looks down the tunnel just left, so the old both-walls-only rule
   * did no fore-aft centering at all and the UAV drifted into (and stalled
   * against) the front wall while climbing. xErr / yErr: CoM offset from
   * the shaft centre, + = toward front / left. */
  float xErr = 0.0f, yErr = 0.0f;
  bool haveX = true, haveY = true;
  if (bothSeen(rC0, rB0, zcSeenMax))  xErr = 0.5f * ((rC0 + OFF_C) - (rB0 + OFF_B));
  else if (rC0 < zcSeenMax)           xErr = (rC0 + OFF_C) - shaftHalfW;
  else if (rB0 < zcSeenMax)           xErr = shaftHalfW - (rB0 + OFF_B);
  else                                haveX = false;
  if (bothSeen(rL0, rR0, zcSeenMax))  yErr = 0.5f * ((rL0 + OFF_S) - (rR0 + OFF_S));
  else if (rL0 < zcSeenMax)           yErr = (rL0 + OFF_S) - shaftHalfW;
  else if (rR0 < zcSeenMax)           yErr = shaftHalfW - (rR0 + OFF_S);
  else                                haveY = false;
  float xCenter = clampf(kCenterX * xErr, -shaftVMax, shaftVMax);
  float yCenterShaft = clampf(kCenterShaft * yErr, -shaftVMax, shaftVMax);

  /* -------- build reference -------- */
  s->shaftPhase = 0;   /* set again below while in a vertical mode */
  float vx = 0.0f, vy = 0.0f, vz = 0.0f;
  float vnavVert = 0.0f;

  if (s->alignOn) {
    /* (E) hold position, yaw to the open side */
    s->desiredYawDeg = yawToward(s->desiredYawDeg, s->alignTargetDeg, wzAlignDegS * dt);
    vx = xCenter;
    vy = yCenterShaft;
    if (fabsf(wrapDeg180(s->alignTargetDeg - estYawDeg)) < alignTolDeg) {
      DEBUG_PRINT("Re-align done, yaw=%.0f\n", (double)s->alignTargetDeg);
      s->alignOn = false;
      s->hdir = HDIR_F;
      s->yawLockRefDeg = s->alignTargetDeg;
      s->yawLocked = true;
      s->desiredYawDeg = s->alignTargetDeg;
      s->stuckCount = 0;
      s->posRefX = estX; s->posRefY = estY; s->posRefZ = estZ;
      s->tRefS = t;
    }

  } else if (!inH) {
    /* vertical shaft: progress along the shaft, center in x and y */
    if (s->wallMode) {
      float sC = clampf(rF - dSafeFront, 0.0f, sMax);
      vnavVert = clampf(kCarrot * sC, 0.0f, vCruiseZ);
      if (rF < slowdownFront) vnavVert = fminf(vnavVert, vSlow);
    } else {
      vnavVert = fminf(vCruiseZ, kForward * fmaxf(rF - dmin, 0.0f));
    }
    vnavVert *= gateTtc;
    vx = xCenter;
    vy = yCenterShaft;

    /* Settle before climbing / descending: centre under (over) the opening
     * first, so the UAV doesn't start the vertical leg against a wall. */
    if (!s->vertGo) {
      bool centred = (!haveX || fabsf(xErr) < shaftSettleTol) && (!haveY || fabsf(yErr) < shaftSettleTol);
      if (centred || ((t - s->vT0) > shaftSettleMaxS)) {
        s->vertGo = true;
        s->zProgRef = estZ; s->tProgRef = t;
      } else {
        vnavVert = 0.0f;
      }
    }
    s->shaftPhase = s->vertGo ? 2 : 1;

    /* Stall escape: no height progress while climbing / descending ->
     * back away from the nearest wall for vertEscapeS, then retry. */
    if (s->vertGo) {
      if ((t - s->tProgRef) >= vertStallS) {
        if (fabsf(estZ - s->zProgRef) < vertStallDz) {
          s->escapeUntil = t + vertEscapeS;
          DEBUG_PRINT("Shaft stall -> back away from the nearest wall\n");
        }
        s->zProgRef = estZ; s->tProgRef = t;
      }
      if (t < s->escapeUntil) {
        float nearX = fminf(rC0, rB0), nearY = fminf(rL0, rR0);
        if (nearX <= nearY && nearX < shaftHalfW) vx = (rC0 < rB0) ? -vertEscapeV : vertEscapeV;
        else if (nearY < shaftHalfW)              vy = (rL0 < rR0) ? -vertEscapeV : vertEscapeV;
        s->shaftPhase = 3;
      }
    }
    if (s->yawLocked) s->desiredYawDeg = s->yawLockRefDeg;

  } else {
    bool frontFanValid = (s->hdir == HDIR_F);
    float yCenterFront = frontFanValid ? (kCenterFront * s->lpFront) : 0.0f;
    float yCenter = clampf(yCenterLat + yCenterFront, -yCenterMax, yCenterMax);

    if (vbActive) {
      /* (C) shaft ahead: no corner turn, normal speed until slowdownFront,
       * then creep in under the opening */
      if (rF > slowdownFront) {
        vx = fminf(vCruise, kForward * fmaxf(rF - dmin, 0.0f));
      } else {
        vx = fminf(vProbe, kForward * fmaxf(rF - (dmin + forwardProbeMargin), 0.0f));
      }
      vy = clampf(yCenterLat, -yCenterMax, yCenterMax);
      if (s->yawLocked) s->desiredYawDeg = s->yawLockRefDeg;

    } else if (s->cornerMode) {
      float wzDegS;
      if (frontFanValid) {
        float openMag = fabsf(frontBias);
        vy = (float)s->turnDir * fminf(vyCreep + kOpenVy * openMag, vyCreepMax);
        wzDegS = (float)s->turnDir * fminf(wzTurnSlowDegS + kOpenWzDegS * openMag, wzTurnMaxDegS);
        if (rF > (dmin + forwardProbeMargin)) {
          vx = fminf(vProbe, kForward * fmaxf(frontOpen - dmin, 0.0f));
        }
      } else {
        vy = (float)s->turnDir * vyCreep;
        wzDegS = (float)s->turnDir * wzTurnSlowDegS;
        if (rF > (dmin + forwardProbeMargin)) {
          vx = fminf(vProbe, kForward * fmaxf(rF - dmin, 0.0f));
        }
      }
      /* rate-limited ramp of the absolute yaw command to the cardinal target */
      s->desiredYawDeg = yawToward(s->desiredYawDeg, s->turnTargetDeg, fabsf(wzDegS) * dt);

    } else if (s->wallMode) {
      float sC = clampf(rF - dSafeFront, 0.0f, sMax);
      float psi = atan2f(yCenter, fmaxf(sC, 1e-6f));
      float vmag = clampf(kCarrot * sC, 0.0f, vCruise);
      vx = vmag * cosf(psi);
      vy = vmag * sinf(psi);
      if (rF < slowdownFront) vx = fminf(vx, vSlow);
      /* Steer relative to the corridor's cardinal heading, never the current
       * yaw: estYaw + psi re-applied every tick ratcheted yaw toward the open
       * side before the corner even started (log10: yawCmd 43 deg pre-corner). */
      float baseDeg = s->yawLockRefDeg;
      s->desiredYawDeg = wrapDeg180(baseDeg + clampf(psi * RAD2DEG, -20.0f, 20.0f));

    } else {
      vx = fminf(vCruise, kForward * fmaxf(rF - dmin, 0.0f));
      vy = yCenter;
      if (s->yawLocked) s->desiredYawDeg = s->yawLockRefDeg;
    }
    vx *= gateTtc;

    /* clamp in virtual frame */
    vx = clampf(vx, vxLb, vxUb);
    vy = clampf(vy, vyLb, vyUb);
    if ((sqrtf(vx * vx + vy * vy) < 0.01f) && !vbActive) {
      if (s->stuckCount < 50) s->stuckCount++;
    }
  }

  /* -------- environment check outcome --------
   * A switch held back by envGate: hover (no horizontal motion) and keep
   * checking; persists envCheckS -> request a landing. */
  if (s->switchBlocked) {
    if (s->blockT0 < 0.0f) s->blockT0 = t;
    if ((t - s->blockT0) >= envCheckS) s->landRequest = true;
    vx = 0.0f; vy = 0.0f;
  } else {
    s->blockT0 = -1.0f;
  }
  s->envState = s->landRequest ? 3 : (s->switchBlocked ? 2 : (confinedNow ? 0 : 1));

  /* -------- vertical command -------- */
  float zcErr = 0.0f;
  if (inH) {
    /* (D) center between ceiling and floor -- velocity only, see header */
    if (use3d && uSeen && floorKnown && bothSeen(rU0, floorM, zcSeenMax)) {
      /* ceiling clearance from the CoM minus floor clearance from the CoM */
      zcErr = 0.5f * ((rU0 + OFF_U) - floorM);
      vz = kZc * zcErr;
      s->zHold = estZ + zcErr;   /* where centering wants to be */
      s->ceilRef = rU0;  s->ceilRefOk = true;    /* remember the centred distances */
      s->floorRef = floorM; s->floorRefOk = true;
    } else if (use3d && uSeen && (rU0 < zcSeenMax) && s->ceilRefOk) {
      /* Floor not usable (e.g. over a shaft opening, or the flow deck just
       * switched from the lower to the upper floor): hold the last centred
       * CEILING distance. Range-based on purpose -- estZ is NOT continuous
       * here: the flow deck's floor jumps ~1.2 m at the top of a shaft,
       * the estimate "drops" by the same amount, and holding zHold - estZ
       * commanded a climb straight into the ceiling. */
      vz = kZHold * (rU0 - s->ceilRef);
    } else if (use3d && floorKnown && (floorM < zcSeenMax) && s->floorRefOk) {
      /* ceiling not usable: hold the last centred FLOOR distance */
      vz = kZHold * (s->floorRef - floorM);
    } else {
      /* neither surface usable: fall back to the estimated height */
      vz = kZHold * (s->zHold - estZ);
    }
    if (rUsafe < dCeiling) {
      vz = fminf(vz, 0.0f) - kCeiling * (dCeiling - rUsafe);
    }
    vz = clampf(vz, -vCruiseZ, vCruiseZ);
  } else {
    /* Never climb toward a ceiling that isn't freshly seen, never descend
     * toward a floor that isn't: a stale or invalid beam means "stop", not "open". */
    bool floorSeenNow = floorKnown || dSeenAny;
    if (s->navMode == NAV_ASC) vz = uSeen ? vnavVert : 0.0f;
    else                       vz = floorSeenNow ? -vnavVert : 0.0f;
  }
  o->zcErr = zcErr;

  /* -------- map virtual -> body frame (H, non-F hdir) -------- */
  float vxBody = vx, vyBody = vy;
  if (inH && !s->alignOn) {
    switch (s->hdir) {
      case HDIR_L: vxBody = -vy; vyBody = +vx; break;
      case HDIR_R: vxBody = +vy; vyBody = -vx; break;
      case HDIR_B: vxBody = -vx; vyBody = -vy; break;
      default: break;
    }
  }

  /* -------- hard reflex clamp (raw frame) --------
   * staleness over the six horizontal channels, as in the 9-beam app. */
  float dminEff;
  if (enableReflexSafety) {
    float vNow = sqrtf(s->lastVx * s->lastVx + s->lastVy * s->lastVy + s->lastVz * s->lastVz);
    float stale = 0.0f;
    const int xyCh[6] = {B_FL, B_C, B_FR, B_B, B_L, B_R};
    for (int i = 0; i < 6; i++) {
      if (use[xyCh[i]]) stale = fmaxf(stale, t - s->freshT[xyCh[i]]);   /* masked beams never count as stale */
    }
    float ttcMargin = enableMemoryTtc ? (kTtcMargin * (1.0f - gateTtc) * vNow * ttcStopS) : 0.0f;
    dminEff = dmin + (vNow * vNow) / (2.0f * aMaxSafety) + vNow * fminf(stale, staleCapS) + ttcMargin;
  } else {
    dminEff = dmin;
  }

  vxBody = clampf(vxBody, -kSafe * fmaxf(rB0 - dminEff, 0.0f), kSafe * fmaxf(rF0 - dminEff, 0.0f));
  vyBody = clampf(vyBody, -kSafe * fmaxf(rR0 - dminEff, 0.0f), kSafe * fmaxf(rL0 - dminEff, 0.0f));

  if (enableReflexSafety) {
    boxSpeedLimit(&vxBody, &vyBody, rF0, rB0, rL0, rR0, dminEff, kSafe);
  }
  if (enFanGuard) {
    float dFan = dminEff - dmin + dMinFan;
    if (fanOK) {
      dirGuard(&vxBody, &vyBody, FAN_COS, +FAN_SIN, rFL0, dFan, kSafe);
      dirGuard(&vxBody, &vyBody, FAN_COS, -FAN_SIN, rFR0, dFan, kSafe);
    }
    if (use3d && tiltOK) {
      /* Tilted beams may only slow FORWARD motion. Removing the excess
       * along the beam (as the fan guards do) would also ADD vertical
       * speed away from the surface -- the front-down guard would lift the
       * UAV, bypassing the ceiling clamp. */
      float capU = kSafe * fmaxf(rFU0 - dFan, 0.0f);
      float capD = kSafe * fmaxf(rFD0 - dFan, 0.0f);
      if (vxBody * TILT_COS + vz * TILT_SIN > capU) vxBody = fminf(vxBody, fmaxf((capU - vz * TILT_SIN) / TILT_COS, 0.0f));
      if (vxBody * TILT_COS - vz * TILT_SIN > capD) vxBody = fminf(vxBody, fmaxf((capD + vz * TILT_SIN) / TILT_COS, 0.0f));
    }
  }

  /* Ceiling / floor clamp LAST, so nothing above can push past it. */
  if (use3d) {
    vz = clampf(vz, -kSafe * fmaxf(rDsafe - dminEff, 0.0f), kSafe * fmaxf(rUsafe - dminEff, 0.0f));
    /* blind vertical leg: no motion toward the unseen side (H mode keeps
     * its altitude hold -- an open room overhead is normal there) */
    if ((s->navMode == NAV_ASC) && !uSeen) vz = fminf(vz, 0.0f);
    if ((s->navMode == NAV_DESC) && !(floorKnown || dSeenAny)) vz = fmaxf(vz, 0.0f);
  } else {
    vz = 0.0f;
  }

  s->lastVx = vxBody;
  s->lastVy = vyBody;
  s->lastVz = vz;

  o->vxBody = vxBody;
  o->vyBody = vyBody;
  o->vz = vz;
  o->yawDeg = s->desiredYawDeg;
}


/* ToF -> EKF on/off. Idempotent; flow is only touched when tofFlowOff = 1
 * (and always restored on stop, in case the param changed mid-flight). */
static void tofEkfStart(paramVarId_t idFlowDisable)
{
  if (!tofEkfEn && !tofYawEkf) return;
  tofEkfSetWallEnable(tofEkfEn != 0);
  tofEkfSetYawEnable(tofYawEkf != 0);
  if (tofFlowOff && PARAM_VARID_IS_VALID(idFlowDisable)) paramSetInt(idFlowDisable, 1);
  tofEkfOnLog = 1;
}

static void tofEkfStop(paramVarId_t idFlowDisable)
{
  tofEkfSetWallEnable(false);
  tofEkfSetYawEnable(false);
  if (PARAM_VARID_IS_VALID(idFlowDisable)) paramSetInt(idFlowDisable, 0);
  tofEkfOnLog = 0;
}

void appMain(void)
{
  static setpoint_t setpoint;
  static WelrState welr;

  vTaskDelay(M2T(3000));

  /* State estimate */
  logVarId_t idX = logGetVarId("stateEstimate", "x");
  logVarId_t idY = logGetVarId("stateEstimate", "y");
  logVarId_t idZ = logGetVarId("stateEstimate", "z");
  logVarId_t idYaw = logGetVarId("stabilizer", "yaw");
  logVarId_t idRoll = logGetVarId("stabilizer", "roll");
  logVarId_t idPitch = logGetVarId("stabilizer", "pitch");
  uint32_t tiltSinceTick = 0;   /* 0 = attitude within tiltCutDeg */
  logVarId_t idIsTumbled = logGetVarId("sys", "isTumbled");
  logVarId_t idZrange = logGetVarId("range", "zrange");   /* flow deck down ToF, mm */
  bool zrPresent = LOG_VARID_IS_VALID(idZrange);

  /* vl53l8cx: all 11 beams -- see SENSOR MAP in the file header. A beam
   * the deck driver doesn't log reads as 0 ("no detection") via
   * readMm(); if the vertical beams (s3/s4/s8/s9/s10) are missing the 3D
   * features are disabled for the whole session (deck3d = 0). */
  static const char *beamName[NB] = {
    SENSOR_FL, SENSOR_C, SENSOR_FR, SENSOR_FU, SENSOR_FD,
    SENSOR_L, SENSOR_R, SENSOR_B, SENSOR_U, SENSOR_DF, SENSOR_DR
  };
  logVarId_t idBeam[NB];
  bool beamPresent[NB];
  for (int i = 0; i < NB; i++) {
    idBeam[i] = logGetVarId("vl53l8cx", beamName[i]);
    beamPresent[i] = LOG_VARID_IS_VALID(idBeam[i]);
    if (!beamPresent[i]) {
      DEBUG_PRINT("WARNING: vl53l8cx.%s not found\n", beamName[i]);
    }
  }
  /* physical sensor number of each beam ("s10" -> 10), for the
   * range-status log, which is indexed by sN, not by beam role */
  int physIdx[NB];
  for (int i = 0; i < NB; i++) {
    int v = 0;
    const char *c = beamName[i] + 1;
    while (*c >= '0' && *c <= '9') { v = v * 10 + (*c - '0'); c++; }
    physIdx[i] = (beamName[i][0] == 's' && v < 11) ? v : -1;
  }

  bool deck3d = beamPresent[B_FU] && beamPresent[B_FD] && beamPresent[B_U] &&
                beamPresent[B_DF] && beamPresent[B_DR];
  deck3dLog = deck3d ? 1 : 0;
  if (!deck3d) {
    DEBUG_PRINT("Vertical beams missing -> 3D features disabled (2D SAMP at cruiseH)\n");
  }

  /* Deck / uSD / estimator params */
  paramVarId_t idPositioningDeck = paramGetVarId("deck", "bcFlow2");
  paramVarId_t idUsdLogging = paramGetVarId("usd", "logging");
  paramVarId_t idEstimator = paramGetVarId("stabilizer", "estimator");
  paramVarId_t idKalmanReset = paramGetVarId("kalman", "resetEstimation");
  paramVarId_t idFlowDisable = paramGetVarId("motion", "disable");
  uint32_t estResetTick = 0;

  /* z-velocity PID gains, softened by the floor-step guard and restored.
   * Originals are read once here; if the params don't exist in this
   * firmware the guard only zeroes the vz command. */
  paramVarId_t idVzKp = paramGetVarId("velCtlPid", "vzKp");
  bool vzGainsKnown = PARAM_VARID_IS_VALID(idVzKp);
  /* commanded thrust, held open loop during the floor-step guard */
  logVarId_t idThrust = logGetVarId("stabilizer", "thrust");
  logVarId_t idAccZ = logGetVarId("acc", "z");   /* body z specific force, g */
  bool accKnown = LOG_VARID_IS_VALID(idAccZ);
  logVarId_t idVzEst = logGetVarId("stateEstimate", "vz");   /* world vz, m/s */
  bool vzEstKnown = LOG_VARID_IS_VALID(idVzEst);
  bool thrustKnown = LOG_VARID_IS_VALID(idThrust);
  if (!thrustKnown) DEBUG_PRINT("stabilizer.thrust not found: floor-step guard without thrust hold\n");
  float origVzKp = vzGainsKnown ? paramGetFloat(idVzKp) : 0.0f;
  if (!vzGainsKnown) DEBUG_PRINT("velCtlPid.vzKp not found: floor-step guard without gain softening\n");

  uint32_t stateStartTick = xTaskGetTickCount();
  uint32_t deckSeenTick = 0;
  bool deckSeenStarted = false;
  bool usdLoggingActive = false;
  uint32_t logRotStartTick = 0;   /* current uSD file opened */
  uint32_t logRotOffTick = 0;     /* != 0: closed for rotation, reopen after logRotGapMs */

  /* Deck-presence loss debounce -- see the comment at its point of use. */
  uint32_t deckLostTick = 0;

  /* IDLE's hand-wave start trigger -- edge-triggered off a debounced
   * near reading, same pattern as every other gesture in this file. */
  Debounce startDb = {false, 0};
  bool startTriggerFired = false;

  uint32_t exitSeenTick = 0;
  bool exitSeenStarted = false;

  uint32_t stuckSeenTick = 0;
  bool stuckSeenStarted = false;

  uint32_t ceilStuckTick = 0;   /* 0 = not currently pinned to the ceiling */
  uint32_t zMaxTick = 0;        /* (V2-4) 0 = height below zMaxM */

  /* floor-step guard state */
  float zrWin[ZR_WIN];
  float upWin[ZR_WIN];          /* s8 (m, -1 = none) paired with each zrWin sample */
  float upPrevM = -1.0f;        /* s8 from the previous tick (read after this guard) */
  bool stepSeen = false;        /* a step was detected while the gains were soft -> reset PIDs on restore */
  uint32_t groundTick = 0;      /* 0 = not on the ground in ADVANCE */
  float thrRing[ZR_WIN];        /* stabilizer.thrust history (not updated during the guard) */
  uint8_t thrIdx = 0, thrN = 0;
  float thrHold = 0.0f;         /* thrust held open loop during the guard */
  uint16_t oorTicks[NB] = {0};  /* consecutive no-detection ticks per beam */
  float accRing[ZR_WIN];        /* vertical specific force (g), paired with thrRing */
  float az0 = 1.0f;             /* pre-step mean of accRing: 1 g reference, bias included */
  float vzI = 0.0f;             /* vertical speed integrated from acc since the guard started */
  uint32_t downValidTick[2] = {0, 0};   /* last valid s9 / s10 reading (0 = never) */
  uint8_t zrWinIdx = 0, zrWinN = 0;
  uint32_t stepUntilTick = 0;
  bool stepGuardOn = false;
  bool vzGainsSoft = false;

  /* Shared up-beam gesture tracking (APP_ADJUST "proceed" + global
   * abort-and-land) -- see gesturePairTick()'s comment block and the
   * file header. Deliberately separate from startDb above, which only
   * ever runs in APP_IDLE for the initial start trigger. */
  uint32_t upGestureNearTick = 0;

  /* Left/right -> y trim or CW yaw twist; front/back -> x trim or CCW
   * yaw twist -- see gesturePairTick(). Only ticked while in APP_ADJUST. */
  GesturePair lrGesture = {0, 0, false};
  GesturePair fbGesture = {0, 0, false};

  /* Debounced near/far state per beam -- see Debounce/debounceTick().
   * upDb feeds the shared up-beam proceed/land tracker (any flight
   * state); the other four feed ADJUST's push/twist gestures only. */
  Debounce upDb = {false, 0};
  Debounce leftDb = {false, 0};
  Debounce rightDb = {false, 0};
  Debounce frontDb = {false, 0};
  Debounce backDb = {false, 0};

  /* Separate debounced state for the override kill-switch, at
   * overrideTriggerMm instead of handTriggerMm -- see that param's
   * declaration for why this can't just reuse upDb/backDb/rightDb above. */
  Debounce overrideUpDb = {false, 0};
  Debounce overrideBackDb = {false, 0};
  Debounce overrideRightDb = {false, 0};

  /* Fixed reference points, captured once per state entry -- NOT
   * re-sampled from the live estimate every tick (see
   * app_cf_brushless_hover_move.c for why). */
  float takeoffX = 0.0f, takeoffY = 0.0f;

  /* Captured alongside takeoffX/Y at the ARMING -> TAKEOFF_RISE
   * transition -- see app_cf21_samp_tunnel.c's identical takeoffZ for
   * why: TAKEOFF_RISE's ramp used to assume the ground reference was
   * exactly z=0, but the estimator's real resting value is whatever it
   * is. Commanding z=0 at t=0 when the UAV is actually at some other
   * (small but real) z produces a step at the very start of "takeoff",
   * sized however that flight's resting offset happened to be -- a
   * real, flight-to-flight-variable cause of inconsistent takeoff
   * altitude. Ramping from the actual measured value removes it. */
  float takeoffZ = 0.0f;
  float landX = 0.0f, landY = 0.0f;
  float landYawDeg = 0.0f;   /* heading held while landing (was a fixed 0 deg: the UAV yawed back to 0 on the way down) */

  /* Cumulative hand-gesture trim, applied on top of takeoffX/Y/yaw=0
   * once APP_ADJUST begins -- see the file header. */
  float adjustX = 0.0f, adjustY = 0.0f, adjustYawDeg = 0.0f;

  /* Straight-line reference point, captured once at the ADJUST -> APP_ENTER
   * transition to measure APP_ENTER's own forward push, then RE-captured at
   * the APP_ADVANCE_INIT -> APP_ADVANCE transition -- see
   * app_cf21_samp_tunnel.c's identical comment for why. */
  float advanceStartX = 0.0f, advanceStartY = 0.0f;

  /* Soft-start ramp timer for advanceRampUpS -- reset at ADJUST -> APP_ENTER
   * and AGAIN at APP_ADVANCE_INIT -> APP_ADVANCE -- see
   * app_cf21_samp_tunnel.c's identical declaration/comment for why each
   * reset corresponds to motion actually starting from a genuine stop. */
  uint32_t rampStartTick = 0;

  /* APP_ENTER: hold-last-valid on the front-fan min only (straight push,
   * no turning) -- seeded fresh from a live reading at ADJUST -> APP_ENTER,
   * same rationale as welrStateReset()'s seeding. */
  float enterLastValidF = dSafeFront;

  DEBUG_PRINT("Set estimator to Kalman\n");
  paramSetInt(idEstimator, 2);

  DEBUG_PRINT("Brushless SAMP-3D tunnel ver2 started (deck3d=%d, horizontal only, plane/mean ranges)\n", deck3d ? 1 : 0);

  tofEkfStop(idFlowDisable);   /* start from the normal flow-deck EKF */

  while (1) {
    vTaskDelay(M2T(loopDt_ms));

    /* ToF -> EKF only while in APP_ADVANCE: whatever path left it (LAND,
     * crash, deck lost, stop ...), switch back to the normal inputs. */
    if (tofEkfOnLog && appState != APP_ADVANCE) {
      DEBUG_PRINT("Left ADVANCE -> ToF EKF input off\n");
      tofEkfStop(idFlowDisable);
    }

    uint8_t positioningInit = paramGetUint(idPositioningDeck);
    bool armed = supervisorIsArmed();

    float estX = logGetFloat(idX);
    float estY = logGetFloat(idY);
    float estZ = logGetFloat(idZ);
    float yawDeg = logGetFloat(idYaw);
    uint8_t isTumbled = logGetUint(idIsTumbled);

    /* Flow deck straight-down ToF (mm): the floor reference for vertical
     * centering and the floor clamp -- see welrTick(). Valid 10..4000 mm. */
    float zrMmRaw = zrPresent ? (float)logGetUint(idZrange) : 0.0f;
    bool zrOk = (zrMmRaw > 10.0f) && (zrMmRaw < 4000.0f);
    float zrM = 0.001f * zrMmRaw;

    /* -------- floor-step guard (see floorStepM) --------
     * (1) Detected over a ZR_WIN window, not tick to tick: on hardware the
     *     flow deck's range crosses a floor edge in several partial steps
     *     (MR log03: 0.80 -> 0.32 m over ~0.25 s, largest single step
     *     0.21 m). A tick-to-tick test never fired, and the estimator-driven
     *     thrust threw the UAV into the ceiling.
     * (2) Pre-armed after every vertical leg (welr.postVertGuard): the step
     *     at the top / bottom of a shaft is certain, so the vz gains stay
     *     softened until the floor has been re-acquired.
     * (3) When the gains are restored the position/velocity PIDs are reset,
     *     so the false "falling" error integrated during the step can't
     *     kick in afterwards. */
    if (zrOk) {
      zrWin[zrWinIdx] = zrM;
      upWin[zrWinIdx] = upPrevM;
      zrWinIdx = (uint8_t)((zrWinIdx + 1) % ZR_WIN);
      if (zrWinN < ZR_WIN) zrWinN++;
    }
    /* (4) A floor step leaves the ceiling where it was; a real climb / fall
     *     moves the ceiling the opposite way (log04: zrange 0.80 -> 0.03 m
     *     while s8 went 0.25 -> 1.0 m). A real move cancels the guard. */
    float thrNow = thrustKnown ? logGetFloat(idThrust) : 0.0f;
    float azNow = 1.0f;
    if (accKnown) {
      float rollR = logGetFloat(idRoll) * DEG2RAD, pitchR = logGetFloat(idPitch) * DEG2RAD;
      azNow = logGetFloat(idAccZ) * cosf(rollR) * cosf(pitchR);
    }
    if (stepGuardOn) vzI += (azNow - az0) * 9.81f * loopDt_s;
    if (!stepGuardOn) {   /* previous tick's guard state: keep the pre-step thrust */
      accRing[thrIdx] = azNow;
      thrRing[thrIdx] = thrNow;
      thrIdx = (uint8_t)((thrIdx + 1) % ZR_WIN);
      if (thrN < ZR_WIN) thrN++;
    }
    /* (C) the tilted down beam saw the floor end ahead: a step is expected */
    float stepThr = (welr.postVertGuard || (welr.vb == VB_DOWN)) ? floorStepPreM : floorStepM;
    bool stepNow = false, realMove = false;
    if (zrOk && (zrWinN >= 2)) {
      for (int k = 0; k < zrWinN; k++) {
        float dz = zrM - zrWin[k];
        if (fabsf(dz) <= stepThr) continue;
        float du = upPrevM - upWin[k];
        bool ceilBoth = (upPrevM > 0.0f) && (upWin[k] > 0.0f);
        if (ceilBoth && (du * dz < 0.0f) && (fabsf(du) >= stepCeilFrac * fabsf(dz))) realMove = true;
        else stepNow = true;
      }
      if (realMove) stepNow = false;
    }
    if (realMove && (appState == APP_ADVANCE) && (welr.postVertGuard || (stepUntilTick != 0))) {
      DEBUG_PRINT("Real height change (zrange %.2f m, s8 agrees): z guard off\n", (double)zrM);
      welr.postVertGuard = false;
      stepUntilTick = 0;
    }
    if (stepNow && (appState == APP_ADVANCE)) {
      DEBUG_PRINT("Floor step (zrange now %.2f m): z guard\n", (double)zrM);
      if (!stepGuardOn) {
        /* oldest thrust in the window = before the estimator started to move */
        thrHold = (thrN == 0) ? thrNow : ((thrN >= ZR_WIN) ? thrRing[thrIdx] : thrRing[0]);
        az0 = 0.0f;
        for (int k = 0; k < thrN; k++) az0 += accRing[k];
        az0 = (thrN > 0) ? (az0 / (float)thrN) : azNow;
        vzI = 0.0f;
      }
      stepUntilTick = xTaskGetTickCount() + M2T((uint32_t)(stepGuardS * 1000.0f));
      stepSeen = true;
      welr.postVertGuard = false;   /* the expected step has happened */
      zrWinN = 0; zrWinIdx = 0;   /* restart the window: one step triggers once */
    }
    stepGuardOn = (appState == APP_ADVANCE) && (stepUntilTick != 0) &&
                  ((int32_t)(stepUntilTick - xTaskGetTickCount()) > 0);
    bool vzSoftWanted = stepGuardOn;   /* pre-armed only lowers the detection threshold now */
    if (vzGainsKnown && (vzSoftWanted != vzGainsSoft)) {
      /* any state change -- including leaving ADVANCE (land, crash, override) -- restores the gains */
      paramSetFloat(idVzKp, vzSoftWanted ? origVzKp * stepVzGainScale : origVzKp);
      /* drop what was integrated during the step. Current firmware signature:
       * positionControllerResetAllPID(xActual, yActual, zActual) -- the
       * position PIDs restart at the current estimate, the velocity PIDs at 0. */
      if (!vzSoftWanted && stepSeen && stepPidReset) positionControllerResetAllPID(estX, estY, estZ);   /* off by default, see stepPidReset */
      if (!vzSoftWanted) stepSeen = false;
      vzGainsSoft = vzSoftWanted;
    }

    float beamMm[NB];
    for (int i = 0; i < NB; i++) {
      beamMm[i] = readMm(idBeam[i], beamPresent[i]);
      /* 0 < raw < 1 mm is not a measurement: s9/s10 publish denormal
       * floats (1e-39..1e-34, every sample) -- the driver exposes a memory
       * slot that is not their range. Treat as invalid (logged as -1). */
      if ((beamMm[i] > 0.0f) && (beamMm[i] < 1.0f)) beamMm[i] = -1.0f;
    }
    /* (V2-1) plane distance where the sensor (pair) is planar, else the
     * zone mean read above. Only replaces a valid mean reading. */
    plUpdate();
    {
      uint16_t usePl = plSelectMask();
      for (int i = 0; i < NB; i++) {
        int p = physIdx[i];
        if ((p >= 0) && beamPresent[i] && (beamMm[i] > 0.0f) && (usePl & (1u << p))) {
          beamMm[i] = plAxisMm[p];
        }
      }
    }
    /* range-status log, indexed by PHYSICAL sensor sN (before tiltSwap);
     * logging only -- see rangeCode(). A beam the driver doesn't publish
     * at all is logged as invalid. ver2: this is the value the navigator
     * gets (plane or mean, see samp3dPl.src); the mean alone is vl53l8cx.sN. */
    for (int i = 0; i < NB; i++) {
      if (physIdx[i] >= 0) {
        rngCodeLog[physIdx[i]] = beamPresent[i] ? rangeCode(beamMm[i]) : RNG_INV_CODE;
      }
    }
    if (tiltSwap) {
      float tmp = beamMm[B_FU]; beamMm[B_FU] = beamMm[B_FD]; beamMm[B_FD] = tmp;
    }
    float flMm = beamMm[B_FL];
    float cMm  = beamMm[B_C];
    float frMm = beamMm[B_FR];
    float lMm  = beamMm[B_L];
    float rMm  = beamMm[B_R];
    float bMm  = beamMm[B_B];
    /* "up" for the hand trigger, override and exit detection = s8 (the
     * only up beam). s9/s10 face the floor -- using them here made the
     * "hand" trigger fire from the ground at boot. */
    float upMm = beamMm[B_U];
    upPrevM = (upMm > 0.0f) ? 0.001f * upMm : -1.0f;   /* for next tick's floor-step test */

    /* metres + validity for the navigator (R_INF where invalid) */
    float beamM[NB];
    bool beamValid[NB];
    for (int i = 0; i < NB; i++) {
      /* persistent no-detection on a horizontal beam = open (see oorOpenS) */
      bool horiz = (i == B_FL) || (i == B_C) || (i == B_FR) || (i == B_L) || (i == B_R) || (i == B_B);
      if (beamMm[i] == 0.0f) { if (oorTicks[i] < 60000) oorTicks[i]++; } else { oorTicks[i] = 0; }
      bool oorOpen = horiz && beamPresent[i] && (oorOpenS > 0.0f) && ((float)oorTicks[i] * loopDt_s >= oorOpenS);
      beamM[i] = oorOpen ? oorOpenM : mmToMOrInf(beamMm[i], R_INF);
      beamValid[i] = (beamMm[i] > 0.0f) || oorOpen;
    }
    /* (V2-2) horizontal tunnel only: no ASC/DESC, anticipation or z-centering.
     * ADVANCE flies the 2D path (absolute cruiseHeight). */
    const bool use3d = false;

    /* -------- sensor mask (samp3d.sensorSet) --------
     * Latched for the whole navigation leg: the value of sensorSet when
     * ENTER hands over to ADVANCE_INIT is used until landing, so changing
     * the param mid-flight can't switch conditions half-way. Masked beams
     * are blanked here (invalid, R_INF) before the navigator sees them;
     * the range-status log above still records all 11. */
    uint8_t effSet = ((appState == APP_ADVANCE_INIT) || (appState == APP_ADVANCE)) ? sensorSetActive : sensorSet;
    bool useBeam[NB];
    for (int i = 0; i < NB; i++) {
      bool inSet = (effSet == 1) ? ((i == B_C) || (i == B_B) || (i == B_L) || (i == B_R) || (i == B_U)) : true;
      useBeam[i] = beamPresent[i] && inSet;
      if (!inSet) { beamValid[i] = false; beamM[i] = R_INF; }
    }
    sensorSetLog = effSet;

    /* s9/s10 not delivering -> fall back to the flow deck (see downStaleS) */
    {
      uint32_t nowD = xTaskGetTickCount();
      bool downStale = false;
      for (int k = 0; k < 2; k++) {
        int i = (k == 0) ? B_DF : B_DR;
        if (useBeam[i] && beamValid[i]) downValidTick[k] = nowD;
        if ((downValidTick[k] == 0) ||
            ((nowD - downValidTick[k]) > M2T((uint32_t)(downStaleS * 1000.0f)))) downStale = true;
      }
      downFbLog = 0;
      if ((downStaleS > 0.0f) && downStale && (useBeam[B_DF] || useBeam[B_DR])) {
        useBeam[B_DF] = false; useBeam[B_DR] = false;
        beamValid[B_DF] = false; beamValid[B_DR] = false;
        beamM[B_DF] = R_INF; beamM[B_DR] = R_INF;
        downFbLog = 1;
      }
    }

    estXLog = estX;
    estYLog = estY;
    estZLog = estZ;
    estYawDegLog = yawDeg;
    isTumbledLog = isTumbled;
    flowOkLog = positioningInit;
    armedLog = armed ? 1 : 0;
    fsmStateLog = (uint8_t)appState;
    usdLoggingActiveLog = usdLoggingActive ? 1 : 0;

    /* Trigger the "pose" uSD stream every tick; usddeck itself no-ops
     * this when usd.logging is off, so it's cheap to call unconditionally. */
    eventTrigger(&eventTrigger_pose);
    eventTrigger(&eventTrigger_flow);

    /* -------- uSD log rotation (see logRotS) -------- */
    if (usdLoggingActive && (logRotS > 0.0f)) {
      uint32_t nowRot = xTaskGetTickCount();
      if (logRotOffTick != 0) {
        if ((nowRot - logRotOffTick) >= M2T(logRotGapMs)) {
          paramSetInt(idUsdLogging, 1);      /* next file */
          logRotOffTick = 0;
          logRotStartTick = nowRot;
        }
      } else if ((nowRot - logRotStartTick) >= M2T((uint32_t)(logRotS * 1000.0f))) {
        paramSetInt(idUsdLogging, 0);        /* finalise this file */
        logRotOffTick = nowRot;
      }
    }

    bool inFlightState =
        (appState == APP_ARMING) ||
        (appState == APP_ARM_SOFTSTART) ||
        (appState == APP_TAKEOFF_RISE) ||
        (appState == APP_DESCEND) ||
        (appState == APP_HOVER) ||
        (appState == APP_ADJUST) ||
        (appState == APP_ENTER) ||
        (appState == APP_ADVANCE_INIT) ||
        (appState == APP_ADVANCE) ||
        (appState == APP_LAND);

    /* -------- deck-presence debounce --------
     * A single tick reading the flow deck as "not initialized" is
     * treated as a possible I2C glitch or momentary power sag
     * (vibration/thrust transients during flight are a common
     * real-world trigger for this), not a genuine deck failure -- it
     * has to persist for deckLostMs before an in-flight state aborts to
     * LAND. PREARM/ARMING (pre-liftoff) still react to a single bad
     * tick immediately, since bailing back to WAIT_FOR_DECK there is
     * harmless. */
    if (positioningInit) {
      deckLostTick = 0;
    } else if (deckLostTick == 0) {
      deckLostTick = xTaskGetTickCount();
    }
    bool deckLostConfirmed = (deckLostTick != 0) &&
        ((xTaskGetTickCount() - deckLostTick) > M2T(deckLostMs));

    /* -------- shared beam debouncing + up-beam proceed trigger --------
     * All beams are debounced every tick regardless of state, at
     * handTriggerMm -- left/right/front/back feed APP_ADJUST's push/twist
     * gestures below; up feeds the proceed-to-ENTER trigger (APP_ADJUST).
     * Reset whenever not actively flying so a lingering touch from the
     * start trigger (or a previous flight) can't carry over into this
     * one. Front is "near" if ANY of the 3 front-fan beams sees a hand --
     * see file header. The override kill-switch below uses its OWN,
     * separately debounced signals at the much tighter overrideTriggerMm
     * -- see that param's declaration for why it can't reuse these. */
    bool leftRaw  = debounceTick(&leftDb,  (lMm > 0.0f) && (lMm < (float)handTriggerMm), xTaskGetTickCount(), debounceMs);
    bool rightRaw = debounceTick(&rightDb, (rMm > 0.0f) && (rMm < (float)handTriggerMm), xTaskGetTickCount(), debounceMs);
    bool frontRawInstant = ((flMm > 0.0f) && (flMm < (float)handTriggerMm)) ||
                           ((cMm  > 0.0f) && (cMm  < (float)handTriggerMm)) ||
                           ((frMm > 0.0f) && (frMm < (float)handTriggerMm));
    bool frontRaw = debounceTick(&frontDb, frontRawInstant, xTaskGetTickCount(), debounceMs);
    bool backRaw  = debounceTick(&backDb,  (bMm > 0.0f) && (bMm < (float)handTriggerMm), xTaskGetTickCount(), debounceMs);
    bool upRaw = (upMm > 0.0f) && (upMm < (float)handTriggerMm);
    bool overrideUpRaw    = (upMm   > 0.0f) && (upMm   < (float)overrideTriggerMm);
    bool overrideBackRaw  = (bMm    > 0.0f) && (bMm    < (float)overrideTriggerMm);
    bool overrideRightRaw = (rMm    > 0.0f) && (rMm    < (float)overrideTriggerMm);
    if (!inFlightState) {
      upDb.state = false;
      upDb.changeTick = 0;
      leftDb.state = false; leftDb.changeTick = 0;
      rightDb.state = false; rightDb.changeTick = 0;
      frontDb.state = false; frontDb.changeTick = 0;
      backDb.state = false; backDb.changeTick = 0;
      overrideUpDb.state = false; overrideUpDb.changeTick = 0;
      overrideBackDb.state = false; overrideBackDb.changeTick = 0;
      overrideRightDb.state = false; overrideRightDb.changeTick = 0;
    }
    upRaw = debounceTick(&upDb, upRaw, xTaskGetTickCount(), debounceMs);
    overrideUpRaw    = debounceTick(&overrideUpDb,    overrideUpRaw,    xTaskGetTickCount(), debounceMs);
    overrideBackRaw  = debounceTick(&overrideBackDb,  overrideBackRaw,  xTaskGetTickCount(), debounceMs);
    overrideRightRaw = debounceTick(&overrideRightDb, overrideRightRaw, xTaskGetTickCount(), debounceMs);
    bool upProceedCross = false;

    if (!inFlightState) {
      upGestureNearTick = 0;
    } else if (upRaw) {
      if (upGestureNearTick == 0) {
        upGestureNearTick = xTaskGetTickCount();
      }
    } else {
      /* upRaw is already debounced, so any confirmed touch that
       * releases is a genuine proceed trigger -- consumed only in
       * APP_ADJUST below, harmless (and ignored) elsewhere. */
      if (upGestureNearTick != 0) {
        upProceedCross = true;
      }
      upGestureNearTick = 0;
    }

    /* -------- override: instant hard motor cutoff --------
     * up+back or up+right, confirmed simultaneously (at overrideTriggerMm,
     * NOT handTriggerMm -- see that param's declaration), any time in
     * flight -- a deliberate two-hand kill switch, not a landing. Mirrors
     * the crash-detection path exactly (motors to zero immediately,
     * disarmed, straight back to IDLE) rather than a controlled LAND
     * descent, since the whole point is to cut thrust NOW. */
    bool overrideCombo = inFlightState && overrideUpRaw && (overrideBackRaw || overrideRightRaw);
    if (overrideCombo) {
      DEBUG_PRINT("Override: up+back or up+right -> MOTOR CUTOFF\n");
      landGestureLog = 1;

      if (usdLoggingActive) {
        DEBUG_PRINT("Stop uSD logging\n");
        paramSetInt(idUsdLogging, 0);
        usdLoggingActive = false;
      }

      startMission = 0;
      stopSetpoint(&setpoint);
      commanderSetSetpoint(&setpoint, 3);
      supervisorRequestArming(false);

      appState = APP_IDLE;
      stateStartTick = xTaskGetTickCount();
      continue;
    }

    /* own tumble detection (see tiltCutDeg) */
    bool tiltNow = (fabsf(logGetFloat(idRoll)) > tiltCutDeg) || (fabsf(logGetFloat(idPitch)) > tiltCutDeg);
    if (!tiltNow) tiltSinceTick = 0;
    else if (tiltSinceTick == 0) tiltSinceTick = xTaskGetTickCount();
    bool tiltTumble = (tiltSinceTick != 0) && ((xTaskGetTickCount() - tiltSinceTick) > M2T(tiltCutMs));

    if (inFlightState && (isTumbled || tiltTumble)) {
      DEBUG_PRINT("CRASH detected (sys.isTumbled)\n");

      if (usdLoggingActive) {
        DEBUG_PRINT("Stop uSD logging\n");
        paramSetInt(idUsdLogging, 0);
        usdLoggingActive = false;
      }

      startMission = 0;
      stopSetpoint(&setpoint);
      commanderSetSetpoint(&setpoint, 3);
      supervisorRequestArming(false);

      appState = APP_IDLE;
      stateStartTick = xTaskGetTickCount();
      continue;
    }

    /* -------- (V2-4) height ceiling from the down ToF -> LAND --------
     * Independent of s8 (the transparent ceiling). Only a valid zrange
     * counts: an invalid reading neither starts nor resets the timer. */
    {
      /* (V2-5) the UAV takes off inside the tunnel, so the takeoff states count too */
      bool inTunnel = (appState == APP_ARM_SOFTSTART) || (appState == APP_TAKEOFF_RISE) ||
                      (appState == APP_DESCEND) || (appState == APP_HOVER) ||
                      (appState == APP_ENTER) || (appState == APP_ADVANCE_INIT) || (appState == APP_ADVANCE);
      if (!inTunnel || (zMaxM <= 0.0f)) {
        zMaxTick = 0;
      } else if (zrOk) {
        if (zrM > zMaxM) {
          if (zMaxTick == 0) zMaxTick = xTaskGetTickCount();
          if ((xTaskGetTickCount() - zMaxTick) > M2T((uint32_t)(zMaxS * 1000.0f))) {
            DEBUG_PRINT("Too high (zrange %.2f m > %.2f m) -> LAND\n", (double)zrM, (double)zMaxM);
            zMaxTick = 0;
            zMaxHitLog = 1;
            landX = estX; landY = estY; landYawDeg = yawDeg;
            appState = APP_LAND;
            stateStartTick = xTaskGetTickCount();
          }
        } else {
          zMaxTick = 0;
        }
      }
    }

    switch (appState) {
      case APP_IDLE: {
        stopSetpoint(&setpoint);
        commanderSetSetpoint(&setpoint, 3);

        deckSeenStarted = false;
        advanceDistLog = 0.0f;
        exitDetectedLog = 0;
        zMaxHitLog = 0;
        exitArmedLog = 0;
        landGestureLog = 0;
        navModeLog = 0;
        alignOnLog = 0;
        vbLatchLog = 0;
        nVerticalLog = 0;
        vzCmdLog = 0.0f;

        if (usdLoggingActive) {
          paramSetInt(idUsdLogging, 0);
          usdLoggingActive = false;
        }

        bool handNear = (upMm > 0.0f) && (upMm < (float)handTriggerMm);
        handNear = debounceTick(&startDb, handNear, xTaskGetTickCount(), debounceMs);
        handNearLog = handNear ? 1 : 0;
        if (handNear && !startTriggerFired) {
          DEBUG_PRINT("Hand-wave trigger -> starting mission\n");
          startMission = 1;
          startTriggerFired = true;
        } else if (!handNear) {
          startTriggerFired = false;
        }

        if (startMission) {
          DEBUG_PRINT("Trigger received\n");
          appState = APP_WAIT_FOR_DECK;
          stateStartTick = xTaskGetTickCount();
        }
        break;
      }

      case APP_WAIT_FOR_DECK: {
        stopSetpoint(&setpoint);
        commanderSetSetpoint(&setpoint, 3);

        if (!startMission) {
          appState = APP_IDLE;
          break;
        }

        if (positioningInit) {
          if (!deckSeenStarted) {
            deckSeenStarted = true;
            deckSeenTick = xTaskGetTickCount();
          }
          if ((xTaskGetTickCount() - deckSeenTick) > M2T(deckStableMs)) {
            DEBUG_PRINT("Deck stable -> PREARM\n");
            appState = APP_PREARM;
            stateStartTick = xTaskGetTickCount();
          }
        } else {
          deckSeenStarted = false;
        }
        break;
      }

      /* Deliberately a bare prearmMs timer, nothing else -- byte-for-byte
       * the same as app_cf_brushless_slam_tunnel.c's own APP_PREARM. An
       * earlier version added a ground-pose consistency check here (and,
       * briefly, moved this state to after APP_ARMING) to fix inconsistent
       * takeoff altitude; both changes were reverted after real-hardware
       * testing showed arming itself becoming unreliable on this airframe,
       * and matching the known-working SLAM app's init sequence exactly
       * was the priority. app_cf21_samp_tunnel.c (no APP_ARMING state)
       * still keeps its own ground-pose check -- see that file if the
       * inconsistent-altitude symptom needs revisiting here later. */
      case APP_PREARM: {
        stopSetpoint(&setpoint);
        commanderSetSetpoint(&setpoint, 3);

        if (!startMission) {
          appState = APP_IDLE;
          break;
        }
        if (!positioningInit) {
          DEBUG_PRINT("Deck lost in PREARM\n");
          appState = APP_WAIT_FOR_DECK;
          break;
        }

        if ((xTaskGetTickCount() - stateStartTick) > M2T(prearmMs)) {
          DEBUG_PRINT("PREARM done -> ARMING\n");
          if (PARAM_VARID_IS_VALID(idKalmanReset)) {
            paramSetInt(idKalmanReset, 1);   /* fresh x/y/velocity for the takeoff (see estResetWaitMs) */
            DEBUG_PRINT("Kalman estimator reset before takeoff\n");
          }
          estResetTick = xTaskGetTickCount();
          appState = APP_ARMING;
          stateStartTick = xTaskGetTickCount();
        }
        break;
      }

      case APP_ARMING: {
        stopSetpoint(&setpoint);
        commanderSetSetpoint(&setpoint, 3);

        if (!startMission) {
          appState = APP_IDLE;
          break;
        }
        if (!positioningInit) {
          DEBUG_PRINT("Deck lost during ARMING\n");
          appState = APP_WAIT_FOR_DECK;
          break;
        }

        bool estSettled = (xTaskGetTickCount() - estResetTick) >= M2T(estResetWaitMs);
        if (armed && estSettled) {
          takeoffX = estX;
          takeoffY = estY;
          if (softStartMs > 0.0f) {
            DEBUG_PRINT("Armed -> SOFTSTART\n");
            appState = APP_ARM_SOFTSTART;
          } else {
            DEBUG_PRINT("Armed -> TAKEOFF\n");
            takeoffZ = estZ;
            appState = APP_TAKEOFF_RISE;
          }
          stateStartTick = xTaskGetTickCount();
          break;
        }

        if ((xTaskGetTickCount() - stateStartTick) > M2T(armingTimeoutMs)) {
          DEBUG_PRINT("Arming timed out -> IDLE\n");
          startMission = 0;
          appState = APP_IDLE;
          stateStartTick = xTaskGetTickCount();
          break;
        }

        supervisorRequestArming(true);
        break;
      }

      case APP_ARM_SOFTSTART: {
        /* Opt-in thrust ease-up (softStartMs=0 skips this state
         * entirely -- see the static var comment). Motors go from
         * ARMING's near-idle stopSetpoint() straight to whatever thrust
         * TAKEOFF_RISE's z-position ramp implies -- which, since even
         * its first tick has a nonzero position error the instant the
         * vehicle is armed and grounded, can be close to full
         * hover-equivalent thrust immediately. If there's a fixed
         * asymmetry (e.g. off-center battery placement) that abrupt
         * step is exactly where an immediate, fast, hard-to-correct tip
         * would come from -- before the attitude controller has had
         * any time to react. Ramping a small commanded z VELOCITY up
         * from 0 (not a position target) forces thrust itself to ease
         * up gradually instead, buying the attitude controller time to
         * catch a small, fixed asymmetry while it's still building.
         *
         * softStartVz is deliberately small (default 0.15 m/s) -- this
         * is not meant to gain meaningful altitude, just to ease thrust
         * up to roughly hover-equivalent before TAKEOFF_RISE's own
         * (already-gentle) climb ramp takes over. */
        if (!startMission) {
          landX = estX; landY = estY; landYawDeg = yawDeg;
          appState = APP_LAND;
          stateStartTick = xTaskGetTickCount();
          break;
        }
        if (deckLostConfirmed) {
          DEBUG_PRINT("Deck lost during soft-start -> LAND\n");
          landX = estX; landY = estY; landYawDeg = yawDeg;
          appState = APP_LAND;
          stateStartTick = xTaskGetTickCount();
          break;
        }

        float tt = (float)(xTaskGetTickCount() - stateStartTick) / (float)configTICK_RATE_HZ;
        float softStartS = softStartMs / 1000.0f;
        float a = smoothstep(tt / softStartS);
        float vzRef = a * softStartVz;

        setXYHoldZVelSetpoint(&setpoint, takeoffX, takeoffY, vzRef, 0.0f);
        commanderSetSetpoint(&setpoint, 3);

        if (tt >= softStartS) {
          DEBUG_PRINT("Soft-start complete -> TAKEOFF\n");
          takeoffZ = estZ;   /* re-captured HERE, not at ARMING -- see comment above TAKEOFF_RISE's
                               * zRef calc: it ramps from takeoffZ, so this must be the height
                               * actually reached after soft-start, not the pre-softstart ground
                               * height, or TAKEOFF_RISE's first tick would command a step back down. */
          appState = APP_TAKEOFF_RISE;
          stateStartTick = xTaskGetTickCount();
        }
        break;
      }

      case APP_TAKEOFF_RISE: {
        if (!startMission) {
          landX = estX; landY = estY; landYawDeg = yawDeg;
          appState = APP_LAND;
          stateStartTick = xTaskGetTickCount();
          break;
        }
        if (deckLostConfirmed) {
          DEBUG_PRINT("Deck lost during takeoff -> LAND\n");
          landX = estX; landY = estY; landYawDeg = yawDeg;
          appState = APP_LAND;
          stateStartTick = xTaskGetTickCount();
          break;
        }

        if (!usdLoggingActive) {
          DEBUG_PRINT("Start uSD logging\n");
          paramSetInt(idUsdLogging, 1);
          usdLoggingActive = true;
          logRotStartTick = xTaskGetTickCount();
          logRotOffTick = 0;
        }

        /* Same ramped-absolute-position mechanic as app_cf21_slam_tunnel.c's
         * (proven reliable) takeoff -- just targeting riseHeight instead of
         * going straight to cruiseHeight, then going straight into DESCEND
         * once reached (no separate settle hold -- kept compact per the
         * simplified gesture/timing design). A velocity-mode "commanded
         * climb rate" was tried here across several on-hardware tests
         * (meant to fix a suspected thrust-authority problem with the
         * gentle ramp) and, empirically, made takeoff LESS reliable --
         * reboots, wobbling, and outright failures to climb that this
         * simple ramp does not exhibit. Reverted to this on that evidence:
         * the ramp itself was never actually the problem. The rise takes a
         * fixed takeoffTime_s (1 s) and goes straight into descending once
         * riseH is reached -- no separate settle hold, kept deliberately
         * compact. The ramp's progress fraction is smoothstepped (see
         * smoothstep()), not linear, so the commanded climb rate tapers to
         * zero instead of cutting off abruptly at riseH -- a linear ramp's
         * constant rate followed by an instant stop was overshooting past
         * riseH before settling back. */
        float tt = (float)(xTaskGetTickCount() - stateStartTick) / (float)configTICK_RATE_HZ;
        float a = smoothstep(tt / takeoffTime_s);
        /* Ramp FROM the actual grounded z (takeoffZ), not an assumed 0 --
         * see that variable's declaration / app_cf21_samp_tunnel.c's
         * identical fix for why. */
        float zRef = takeoffZ + a * (riseHeight - takeoffZ);

        setAbsSetpoint(&setpoint, takeoffX, takeoffY, zRef, 0.0f);
        commanderSetSetpoint(&setpoint, 3);

        if (tt >= takeoffTime_s) {
          DEBUG_PRINT("Rise complete -> DESCEND\n");
          appState = APP_DESCEND;
          stateStartTick = xTaskGetTickCount();
        }
        break;
      }

      case APP_DESCEND: {
        if (!startMission) {
          landX = estX; landY = estY; landYawDeg = yawDeg;
          appState = APP_LAND;
          stateStartTick = xTaskGetTickCount();
          break;
        }
        if (deckLostConfirmed) {
          DEBUG_PRINT("Deck lost during descend -> LAND\n");
          landX = estX; landY = estY; landYawDeg = yawDeg;
          appState = APP_LAND;
          stateStartTick = xTaskGetTickCount();
          break;
        }

        /* Controlled ramp from riseHeight down to cruiseHeight, holding
         * the takeoff x/y and yaw=0 steady -- see file header. Smoothstep
         * (not linear) shaped, same reason as APP_TAKEOFF_RISE's ramp. */
        float tt = (float)(xTaskGetTickCount() - stateStartTick) / (float)configTICK_RATE_HZ;
        float a = smoothstep(tt / descendS);
        float zRef = riseHeight + a * (cruiseHeight - riseHeight);

        setAbsSetpoint(&setpoint, takeoffX, takeoffY, zRef, 0.0f);
        commanderSetSetpoint(&setpoint, 3);

        if (a >= 1.0f) {
          DEBUG_PRINT("Descend complete -> HOVER (%.1f s, then ADVANCE)\n", (double)hoverS);
          adjustX = takeoffX;
          adjustY = takeoffY;
          adjustYawDeg = 0.0f;
          lrGesture = (GesturePair){0, 0, false};
          fbGesture = (GesturePair){0, 0, false};
          leftDb = (Debounce){false, 0};
          rightDb = (Debounce){false, 0};
          frontDb = (Debounce){false, 0};
          backDb = (Debounce){false, 0};
          upGestureNearTick = 0;
          /* (V2-5) no ADJUST / ENTER: the UAV is already in the tunnel */
          appState = APP_HOVER;
          stateStartTick = xTaskGetTickCount();
        }
        break;
      }

      case APP_HOVER: {
        /* (V2-5) The UAV took off inside the tunnel: hover at cruiseHeight
         * over the takeoff point, then start the tunnel flight. ADJUST's
         * gestures and ENTER's straight push are skipped. The last
         * advanceInitS of the hover is ADVANCE_INIT (navigator priming,
         * zero-velocity hover), so ADVANCE starts hoverS after reaching
         * cruiseHeight. */
        if (!startMission) {
          landX = estX; landY = estY; landYawDeg = yawDeg;
          appState = APP_LAND;
          stateStartTick = xTaskGetTickCount();
          break;
        }
        if (deckLostConfirmed) {
          DEBUG_PRINT("Deck lost during hover -> LAND\n");
          landX = estX; landY = estY; landYawDeg = yawDeg;
          appState = APP_LAND;
          stateStartTick = xTaskGetTickCount();
          break;
        }

        setAbsSetpoint(&setpoint, adjustX, adjustY, cruiseHeight, adjustYawDeg);
        commanderSetSetpoint(&setpoint, 3);

        float hovT = (float)(xTaskGetTickCount() - stateStartTick) / (float)configTICK_RATE_HZ;
        if (hovT >= fmaxf(hoverS - advanceInitS, 0.0f)) {
          DEBUG_PRINT("Hover done -> ADVANCE_INIT (already in the tunnel)\n");
          /* same hand-over as ENTER -> ADVANCE_INIT */
          sensorSetActive = sensorSet;   /* latch the sensor condition for this flight */
          DEBUG_PRINT("Navigation sensor set: %s\n", (sensorSetActive == 1) ? "MULTIRANGER-EQUIVALENT" : "FULL 11-SENSOR");
          welrStateReset(&welr, adjustYawDeg, beamM, estX, estY, estZ);
          advanceStartX = estX;
          advanceStartY = estY;
          rampStartTick = xTaskGetTickCount();
          appState = APP_ADVANCE_INIT;
          stateStartTick = xTaskGetTickCount();
        }
        break;
      }

      case APP_ADJUST: {
        if (!startMission) {
          landX = estX; landY = estY; landYawDeg = yawDeg;
          appState = APP_LAND;
          stateStartTick = xTaskGetTickCount();
          break;
        }
        if (deckLostConfirmed) {
          DEBUG_PRINT("Deck lost during adjust -> LAND\n");
          landX = estX; landY = estY; landYawDeg = yawDeg;
          appState = APP_LAND;
          stateStartTick = xTaskGetTickCount();
          break;
        }

        /* Hold position at the current trim while gestures are processed
         * -- see file header / app_cf21_samp_tunnel.c. */
        setAbsSetpoint(&setpoint, adjustX, adjustY, cruiseHeight, adjustYawDeg);
        commanderSetSetpoint(&setpoint, 3);

        /* leftRaw/rightRaw/frontRaw/backRaw are already debounced and
         * computed every tick in the shared block above (they're also
         * needed there for the override kill-switch) -- just reuse them. */
        uint32_t nowTick = xTaskGetTickCount();
        int lr = gesturePairTick(&lrGesture, leftRaw, rightRaw, nowTick, debounceMs);
        if (lr == GESTURE_BOTH) {
          DEBUG_PRINT("Adjust: left+right twist -> yaw CW\n");
          adjustYawDeg = wrapDeg180(adjustYawDeg - yawNudgeDeg);
        } else if (lr == GESTURE_A) {
          /* Left beam triggered -> push AWAY from the left, i.e. -y (right). */
          DEBUG_PRINT("Adjust: left push -> -y\n");
          nudgeWorldXY(0.0f, -posNudgeM, yawDeg, &adjustX, &adjustY);
        } else if (lr == GESTURE_B) {
          /* Right beam triggered -> push AWAY from the right, i.e. +y (left). */
          DEBUG_PRINT("Adjust: right push -> +y\n");
          nudgeWorldXY(0.0f, +posNudgeM, yawDeg, &adjustX, &adjustY);
        }

        int fb = gesturePairTick(&fbGesture, frontRaw, backRaw, nowTick, debounceMs);
        if (fb == GESTURE_BOTH) {
          DEBUG_PRINT("Adjust: front+back twist -> yaw CCW\n");
          adjustYawDeg = wrapDeg180(adjustYawDeg + yawNudgeDeg);
        } else if (fb == GESTURE_A) {
          /* Front fan triggered -> push AWAY from the front, i.e. -x (back). */
          DEBUG_PRINT("Adjust: front push -> -x\n");
          nudgeWorldXY(-posNudgeM, 0.0f, yawDeg, &adjustX, &adjustY);
        } else if (fb == GESTURE_B) {
          /* Back beam triggered -> push AWAY from the back, i.e. +x (front). */
          DEBUG_PRINT("Adjust: back push -> +x\n");
          nudgeWorldXY(+posNudgeM, 0.0f, yawDeg, &adjustX, &adjustY);
        }

        /* Cap cumulative drift from the takeoff point regardless of how
         * many push gestures fire -- see file header. */
        adjustX = clampf(adjustX, takeoffX - posAdjustMaxM, takeoffX + posAdjustMaxM);
        adjustY = clampf(adjustY, takeoffY - posAdjustMaxM, takeoffY + posAdjustMaxM);

        adjXLog = adjustX;
        adjYLog = adjustY;
        adjYawDegLog = adjustYawDeg;

        if (upProceedCross) {
          DEBUG_PRINT("Adjust: up-beam proceed -> ENTER\n");
          advanceStartX = estX;
          advanceStartY = estY;
          enterLastValidF = fminf(mmToMOrInf(flMm, R_INF),
                                   fminf(mmToMOrInf(cMm, R_INF), mmToMOrInf(frMm, R_INF)));
          rampStartTick = xTaskGetTickCount();
          appState = APP_ENTER;
          stateStartTick = xTaskGetTickCount();
        }
        break;
      }

      case APP_ENTER: {
        if (!startMission) {
          landX = estX; landY = estY; landYawDeg = yawDeg;
          appState = APP_LAND;
          stateStartTick = xTaskGetTickCount();
          break;
        }
        if (deckLostConfirmed) {
          DEBUG_PRINT("Deck lost during enter -> LAND\n");
          landX = estX; landY = estY; landYawDeg = yawDeg;
          appState = APP_LAND;
          stateStartTick = xTaskGetTickCount();
          break;
        }

        /* Intentional, straight +x push for enterDistM before handing off
         * to full SAMP navigation -- see app_cf21_samp_tunnel.c's
         * identical APP_ENTER comment for the full rationale. Front
         * distance is the conservative min of the 3-beam fan, matching
         * how it's aggregated everywhere else in this file; "held" only
         * if all three fan beams are invalid on the same tick. */
        bool frontFanAllInvalid = (flMm <= 0.0f) && (cMm <= 0.0f) && (frMm <= 0.0f);
        if (!frontFanAllInvalid) {
          enterLastValidF = fminf(mmToMOrInf(flMm, R_INF),
                                   fminf(mmToMOrInf(cMm, R_INF), mmToMOrInf(frMm, R_INF)));
        }
        float rF = enterLastValidF;
        float vx = clampf(kSafe * (rF - dMin), 0.0f, enterSpeed);

        /* rampStartTick (not stateStartTick) -- see its declaration for
         * when this timer resets (ADJUST->ENTER, and again at
         * ADVANCE_INIT->ADVANCE) vs. when it doesn't. */
        float entT = (float)(xTaskGetTickCount() - rampStartTick) / (float)configTICK_RATE_HZ;
        vx *= smoothstep(entT / advanceRampUpS);

        setAdvanceSetpoint(&setpoint, vx, 0.0f, cruiseHeight, adjustYawDeg);
        commanderSetSetpoint(&setpoint, 3);

        float distSinceStart = sqrtf((estX - advanceStartX) * (estX - advanceStartX) +
                                      (estY - advanceStartY) * (estY - advanceStartY));
        if (distSinceStart >= enterDistM) {
          DEBUG_PRINT("Enter complete -> ADVANCE_INIT\n");
          /* Reset WELR HERE, at the start of the priming hover -- see
           * app_cf21_samp_tunnel.c's identical APP_ADVANCE_INIT comment
           * for why this must happen before priming begins, not after. */
          sensorSetActive = sensorSet;   /* latch the sensor condition for this flight */
          DEBUG_PRINT("Navigation sensor set: %s\n", (sensorSetActive == 1) ? "MULTIRANGER-EQUIVALENT" : "FULL 11-SENSOR");
          welrStateReset(&welr, adjustYawDeg, beamM, estX, estY, estZ);
          appState = APP_ADVANCE_INIT;
          stateStartTick = xTaskGetTickCount();
        }
        break;
      }

      case APP_ADVANCE_INIT: {
        if (!startMission) {
          landX = estX; landY = estY; landYawDeg = yawDeg;
          appState = APP_LAND;
          stateStartTick = xTaskGetTickCount();
          break;
        }
        if (deckLostConfirmed) {
          DEBUG_PRINT("Deck lost during advance-init -> LAND\n");
          landX = estX; landY = estY; landYawDeg = yawDeg;
          appState = APP_LAND;
          stateStartTick = xTaskGetTickCount();
          break;
        }

        /* Brief hover between ENTER's straight push and ADVANCE's full
         * SAMP navigation -- see app_cf21_samp_tunnel.c's identical
         * APP_ADVANCE_INIT comment for the full rationale, including why
         * this commands zero VELOCITY (setAdvanceSetpoint), not an
         * absolute XY position (setAbsSetpoint): ENTER is still
         * commanding real forward velocity right up to the tick before
         * this one, and switching straight to a position target would
         * force an instant, abrupt stop to hit it. */
        setAdvanceSetpoint(&setpoint, 0.0f, 0.0f, cruiseHeight, adjustYawDeg);
        commanderSetSetpoint(&setpoint, 3);

        {
          bool enableReflexSafety = (ablationCfg == 2) || (ablationCfg == 3);
          bool enableMemoryTtc    = (ablationCfg == 1) || (ablationCfg == 3);

          /* use3d=false while priming: fills the hold/history buffers but
           * can't switch to a vertical mode while this state is still
           * holding an absolute cruiseHeight. */
          WelrOut wo;
          welrTick(&welr, loopDt_s, estX, estY, estZ, yawDeg, beamM, beamValid, useBeam, false, zrM, zrOk,
                   enableReflexSafety, enableMemoryTtc, &wo);
          /* commands intentionally unused -- priming only, see comment above. */
          wallModeLog = welr.wallMode ? 1 : 0;
          cornerModeLog = welr.cornerMode ? 1 : 0;
          hdirLog = welr.hdir;
        }

        float initT = (float)(xTaskGetTickCount() - stateStartTick) / (float)configTICK_RATE_HZ;
        if (initT >= advanceInitS) {
          DEBUG_PRINT("Advance-init complete -> ADVANCE\n");
          exitSeenStarted = false;
          stuckSeenStarted = false;
          /* Re-anchor the exit-detect arming reference HERE, at ADVANCE's
           * actual start -- see app_cf21_samp_tunnel.c's identical fix. */
          advanceStartX = estX;
          advanceStartY = estY;
          /* Reset the ramp timer HERE too -- see its declaration: this is
           * a second genuine stop (the hover above), so a fresh ease-in
           * is correct. */
          rampStartTick = xTaskGetTickCount();
          welr.landRequest = false;   /* a priming-tick request doesn't count */
          welr.blockT0 = -1.0f;
          groundTick = 0;
          /* start feeding the ToF walls (+ yaw) into the EKF from here on */
          tofEkfStart(idFlowDisable);
          DEBUG_PRINT("ToF EKF input on (walls %d, yaw %d, flowOff %d)\n",
                      (int)tofEkfEn, (int)tofYawEkf, (int)tofFlowOff);
          appState = APP_ADVANCE;
          stateStartTick = xTaskGetTickCount();
        }
        break;
      }

      case APP_ADVANCE: {
        if (!startMission) {
          landX = estX; landY = estY; landYawDeg = yawDeg;
          appState = APP_LAND;
          stateStartTick = xTaskGetTickCount();
          break;
        }
        if (deckLostConfirmed) {
          DEBUG_PRINT("Deck lost during advance -> LAND\n");
          landX = estX; landY = estY; landYawDeg = yawDeg;
          appState = APP_LAND;
          stateStartTick = xTaskGetTickCount();
          break;
        }

        bool enableReflexSafety = (ablationCfg == 2) || (ablationCfg == 3);
        bool enableMemoryTtc    = (ablationCfg == 1) || (ablationCfg == 3);

        WelrOut wo;
        welrTick(&welr, loopDt_s, estX, estY, estZ, yawDeg, beamM, beamValid, useBeam, use3d, zrM, zrOk,
                 enableReflexSafety, enableMemoryTtc, &wo);
        float vxBody = wo.vxBody, vyBody = wo.vyBody, vzCmd = wo.vz;
        if (stepGuardOn) vzCmd = 0.0f;   /* floor-step guard: no vertical command while the estimate settles */

        /* environment check failed at a mode switch: no longer a tunnel -> LAND */
        if (welr.landRequest) {
          DEBUG_PRINT("Not a tunnel at a mode switch -> LAND\n");
          envCheckLog = 3;
          landX = estX; landY = estY; landYawDeg = yawDeg;
          appState = APP_LAND;
          stateStartTick = xTaskGetTickCount();
          break;
        }

        /* Soft-start: ease WELR's commanded vx/vy in from zero rather than
         * applying it at full step the instant ADVANCE begins -- see
         * advanceRampUpS's comment. Purely a launch transient smoother;
         * WELR's own safety clamps (dmin_eff, box_speed_limit, TTC) were
         * already applied above and are never loosened by this. Uses
         * rampStartTick (shared with APP_ENTER, NOT reset at this state's
         * own entry) -- see that variable's declaration for why. */
        float advRampT = (float)(xTaskGetTickCount() - rampStartTick) / (float)configTICK_RATE_HZ;
        float advRamp = smoothstep(advRampT / advanceRampUpS);
        vxBody *= advRamp;
        vyBody *= advRamp;
        vzCmd *= advRamp;

        /* advT (ADVANCE's OWN elapsed time, reset at this state's entry --
         * unlike advRampT above) still drives the max-time safety cap below. */
        float advT = (float)(xTaskGetTickCount() - stateStartTick) / (float)configTICK_RATE_HZ;

        if (use3d) {
          /* z as velocity -- see setAdvance3DSetpoint() */
          setAdvance3DSetpoint(&setpoint, vxBody, vyBody, vzCmd, wo.yawDeg);
          applyStepThrust(&setpoint, stepGuardOn && thrustKnown, thrHold, upMm, zrOk, zrM, accKnown ? vzI : 0.0f,
                          vzEstKnown, vzEstKnown ? logGetFloat(idVzEst) : 0.0f);
        } else {
          /* 2D fallback: fixed tunnel height, exactly the 9-beam app */
          setAdvanceSetpoint(&setpoint, vxBody, vyBody, cruiseHeight, wo.yawDeg);
        }
        commanderSetSetpoint(&setpoint, 3);

        advanceDistLog = estX - takeoffX;
        closingRateLog = wo.closingRate;
        ttcLog = wo.ttc;
        frontHeldLog = wo.held;
        wallModeLog = welr.wallMode ? 1 : 0;
        cornerModeLog = welr.cornerMode ? 1 : 0;
        hdirLog = welr.hdir;
        vxCmdLog = vxBody;
        vyCmdLog = vyBody;
        frontBiasLog = wo.frontBias;
        wallPsiLog = wo.wallPsiDeg;
        vzCmdLog = vzCmd;
        navModeLog = welr.navMode;
        alignOnLog = welr.alignOn ? 1 : 0;
        vbLatchLog = welr.vb;
        nVerticalLog = welr.nVertical;
        rUpLog = wo.rU;
        rDownLog = wo.rD;
        zcErrLog = wo.zcErr;
        sideEvLog = welr.lastSideEv;
        vSeenLog = wo.vSeen;
        shaftPhaseLog = welr.shaftPhase;
        zStepLog = stepGuardOn ? 1 : (welr.postVertGuard ? 2 : 0);
        envCheckLog = welr.envState;
        floorLog = zrOk ? zrM : -1.0f;
        yawCmdLog = wo.yawDeg;
        turnTargetLog = welr.turnTargetDeg;

        /* -------- exit detection (tunnel opened up) -- uses the RAW
         * (unheld) readings, same convention/thresholds as
         * app_cf_brushless_slam_tunnel.c, deliberately independent of
         * the ablation config.
         *
         * Only ARMED once enterDistM of straight-line progress has been
         * made from advanceStartX/Y, which is re-anchored to ADVANCE's own
         * start the instant ENTER hands off -- see app_cf21_samp_tunnel.c's
         * identical fix and comment. Obstacle avoidance (welrTick above) is
         * unaffected either way -- only this exit check is gated. -------- */
        float distSinceAdvanceStart = sqrtf((estX - advanceStartX) * (estX - advanceStartX) +
                                             (estY - advanceStartY) * (estY - advanceStartY));
        /* -------- pinned against the ceiling -> LAND --------
         * Last-resort guard: if s8 has read closer than ceilStuckM for
         * ceilStuckS, something is driving the UAV up (sensor map, tunnel
         * geometry, a bug) -- land, which also closes the uSD log cleanly
         * (a power cut leaves the log file at 0 bytes). */
        if ((upMm > 0.0f) && (upMm < ceilStuckM * 1000.0f)) {
          if (ceilStuckTick == 0) ceilStuckTick = xTaskGetTickCount();
          if ((xTaskGetTickCount() - ceilStuckTick) > M2T((uint32_t)(ceilStuckS * 1000.0f))) {
            DEBUG_PRINT("Pinned to ceiling (s8=%.0f mm) -> LAND\n", (double)upMm);
            ceilStuckTick = 0;
            landX = estX; landY = estY; landYawDeg = yawDeg;
            appState = APP_LAND;
            stateStartTick = xTaskGetTickCount();
            break;
          }
        } else {
          ceilStuckTick = 0;
        }

        /* -------- on the ground while navigating -> motors off --------
         * A fall the controller didn't catch (log04) leaves the UAV on the
         * floor still in ADVANCE: stop like the crash path. */
        if ((zrMmRaw > 0.0f) && (zrMmRaw < groundCutM * 1000.0f)) {
          if (groundTick == 0) groundTick = xTaskGetTickCount();
          if ((xTaskGetTickCount() - groundTick) > M2T((uint32_t)(groundCutS * 1000.0f))) {
            DEBUG_PRINT("On the ground in ADVANCE (zrange %.0f mm) -> motors off\n", (double)zrMmRaw);
            groundTick = 0;
            if (usdLoggingActive) {
              paramSetInt(idUsdLogging, 0);
              usdLoggingActive = false;
            }
            startMission = 0;
            stopSetpoint(&setpoint);
            commanderSetSetpoint(&setpoint, 3);
            supervisorRequestArming(false);
            appState = APP_IDLE;
            stateStartTick = xTaskGetTickCount();
            break;
          }
        } else {
          groundTick = 0;
        }

        /* 3D: only in horizontal flight -- never mid-shaft or while re-aligning */
        bool exitDetectArmed = (distSinceAdvanceStart >= enterDistM) &&
                               (welr.navMode == NAV_H) && !welr.alignOn;
        exitArmedLog = exitDetectArmed ? 1 : 0;

        bool frontOpen = (sensorSetActive == 1) ?
                         ((cMm <= 0.0f) || (cMm > exitFrontMm)) :   /* masked: centre beam only */
                         (flMm <= 0.0f || cMm <= 0.0f || frMm <= 0.0f) ||
                         (flMm > exitFrontMm && cMm > exitFrontMm && frMm > exitFrontMm);
        bool leftOpen  = (lMm  <= 0.0f) || (lMm  > exitSideMm);
        bool rightOpen = (rMm  <= 0.0f) || (rMm  > exitSideMm);
        /* (V2-3) the up beam is not used: through the transparent ceiling it
         * reads "open" everywhere, and 3 of 4 then fired at a T-junction
         * (left + right + up). All three horizontal directions must be open. */
        bool nonConfinedNow = exitDetectArmed && frontOpen && leftOpen && rightOpen;

        if (nonConfinedNow) {
          if (!exitSeenStarted) {
            exitSeenStarted = true;
            exitSeenTick = xTaskGetTickCount();
          }
          float held2 = (float)(xTaskGetTickCount() - exitSeenTick) / (float)configTICK_RATE_HZ;
          if (held2 >= exitHoldTimeS) {
            DEBUG_PRINT("Tunnel exit detected -> LAND\n");
            exitDetectedLog = 1;
            landX = estX; landY = estY; landYawDeg = yawDeg;
            appState = APP_LAND;
            stateStartTick = xTaskGetTickCount();
            break;
          }
        } else {
          exitSeenStarted = false;
        }

        /* -------- stuck detection (mission-level land trigger, driven
         * by the WELR-lite navigator's own stuckCount) -------- */
        if (welr.stuckCount >= (uint8_t)stuckCountEnter) {
          if (!stuckSeenStarted) {
            stuckSeenStarted = true;
            stuckSeenTick = xTaskGetTickCount();
          }
          float stuckHeld = (float)(xTaskGetTickCount() - stuckSeenTick) / (float)configTICK_RATE_HZ;
          if (stuckHeld >= stuckTimeoutS) {
            DEBUG_PRINT("Stuck -> LAND\n");
            landX = estX; landY = estY; landYawDeg = yawDeg;
            appState = APP_LAND;
            stateStartTick = xTaskGetTickCount();
            break;
          }
        } else {
          stuckSeenStarted = false;
        }

        /* -------- max-time safety cap -------- */
        if (advT >= maxAdvanceTimeS) {
          DEBUG_PRINT("Max advance time reached -> LAND\n");
          landX = estX; landY = estY; landYawDeg = yawDeg;
          appState = APP_LAND;
          stateStartTick = xTaskGetTickCount();
        }
        break;
      }

      case APP_LAND: {
        float tt = (float)(xTaskGetTickCount() - stateStartTick) / (float)configTICK_RATE_HZ;
        bool stillDescending = (estZ > landCutoffM) && (tt < landMaxTime_s);

        if (stillDescending) {
          setXYHoldZVelSetpoint(&setpoint, landX, landY, -landSpeed, landYawDeg);
          commanderSetSetpoint(&setpoint, 3);
        } else {
          stopSetpoint(&setpoint);
          commanderSetSetpoint(&setpoint, 3);
          supervisorRequestArming(false);

          DEBUG_PRINT("Landing complete -> IDLE\n");
          if (usdLoggingActive) {
            DEBUG_PRINT("Stop uSD logging\n");
            paramSetInt(idUsdLogging, 0);
            usdLoggingActive = false;
          }
          startMission = 0;
          appState = APP_IDLE;
          stateStartTick = xTaskGetTickCount();
        }
        break;
      }

      default:
        appState = APP_IDLE;
        break;
    }
  }
}

PARAM_GROUP_START(samp3d)
PARAM_ADD(PARAM_UINT16, estResetMs, &estResetWaitMs)
PARAM_ADD(PARAM_FLOAT, kStepVz, &kStepVz)
PARAM_ADD(PARAM_UINT8, stepPidReset, &stepPidReset)
PARAM_ADD(PARAM_FLOAT, logRotS, &logRotS)
PARAM_ADD(PARAM_UINT16, logRotGapMs, &logRotGapMs)
PARAM_ADD(PARAM_UINT8, start, &startMission)
PARAM_ADD(PARAM_FLOAT, softStartMs, &softStartMs)
PARAM_ADD(PARAM_FLOAT, softStartVz, &softStartVz)
PARAM_ADD(PARAM_FLOAT, riseH, &riseHeight)
PARAM_ADD(PARAM_FLOAT, cruiseH, &cruiseHeight)
PARAM_ADD(PARAM_FLOAT, descendS, &descendS)
PARAM_ADD(PARAM_FLOAT, posNudgeM, &posNudgeM)
PARAM_ADD(PARAM_FLOAT, posAdjMaxM, &posAdjustMaxM)
PARAM_ADD(PARAM_FLOAT, yawNudgeDeg, &yawNudgeDeg)
PARAM_ADD(PARAM_UINT8, ablationCfg, &ablationCfg)
PARAM_ADD(PARAM_FLOAT, dMin, &dMin)
PARAM_ADD(PARAM_FLOAT, kSafe, &kSafe)
PARAM_ADD(PARAM_FLOAT, aMaxSafety, &aMaxSafety)
PARAM_ADD(PARAM_FLOAT, staleCap, &staleCapS)
PARAM_ADD(PARAM_FLOAT, ttcStopS, &ttcStopS)
PARAM_ADD(PARAM_FLOAT, ttcSlowS, &ttcSlowS)
PARAM_ADD(PARAM_FLOAT, kTtcMargin, &kTtcMargin)
PARAM_ADD(PARAM_FLOAT, vCruise, &vCruise)
PARAM_ADD(PARAM_FLOAT, advRampUpS, &advanceRampUpS)
PARAM_ADD(PARAM_FLOAT, kCenter, &kCenter)
PARAM_ADD(PARAM_FLOAT, kCenterFront, &kCenterFront)
PARAM_ADD(PARAM_FLOAT, centerTauS, &centerTauS)
PARAM_ADD(PARAM_UINT8, enWallYaw, &enWallYaw)
PARAM_ADD(PARAM_FLOAT, wallFanMax, &wallFanMax)
PARAM_ADD(PARAM_FLOAT, fanAlphaDeg, &fanAlphaDeg)
PARAM_ADD(PARAM_FLOAT, wallYawAgree, &wallYawAgreeDeg)
PARAM_ADD(PARAM_FLOAT, wallYawMax, &wallYawMaxDeg)
PARAM_ADD(PARAM_FLOAT, wallYawTauS, &wallYawTauS)
PARAM_ADD(PARAM_FLOAT, tiltCalTauS, &tiltCalTauS)
PARAM_ADD(PARAM_UINT16, tiltCalMinN, &tiltCalMinN)
PARAM_ADD(PARAM_FLOAT, yCenterMax, &yCenterMax)
PARAM_ADD(PARAM_FLOAT, cornerEnter, &cornerEnter)
PARAM_ADD(PARAM_FLOAT, cornerExit, &cornerExit)
PARAM_ADD(PARAM_FLOAT, wzTurnSlowDegS, &wzTurnSlowDegS)
PARAM_ADD(PARAM_FLOAT, exitFrontMm, &exitFrontMm)
PARAM_ADD(PARAM_FLOAT, exitSideMm, &exitSideMm)
PARAM_ADD(PARAM_FLOAT, exitHoldS, &exitHoldTimeS)
PARAM_ADD(PARAM_FLOAT, enterDistM, &enterDistM)
PARAM_ADD(PARAM_FLOAT, enterSpeed, &enterSpeed)
PARAM_ADD(PARAM_FLOAT, advanceInitS, &advanceInitS)
PARAM_ADD(PARAM_UINT16, deckLostMs, &deckLostMs)
PARAM_ADD(PARAM_FLOAT, stuckTimeoutS, &stuckTimeoutS)
PARAM_ADD(PARAM_FLOAT, maxAdvanceS, &maxAdvanceTimeS)
PARAM_ADD(PARAM_UINT16, handMm, &handTriggerMm)
PARAM_ADD(PARAM_UINT16, overrideMm, &overrideTriggerMm)
PARAM_ADD(PARAM_UINT16, debounceMs, &debounceMs)
PARAM_ADD(PARAM_FLOAT, landSpeed, &landSpeed)
PARAM_ADD(PARAM_FLOAT, landCutoffM, &landCutoffM)
PARAM_ADD(PARAM_FLOAT, kOpenVy, &kOpenVy)
PARAM_ADD(PARAM_FLOAT, vyCreepMax, &vyCreepMax)
PARAM_ADD(PARAM_FLOAT, kOpenWzDegS, &kOpenWzDegS)
PARAM_ADD(PARAM_FLOAT, wzTurnMaxDegS, &wzTurnMaxDegS)
PARAM_ADD(PARAM_FLOAT, cornerYawTol, &cornerYawTolDeg)
PARAM_ADD(PARAM_FLOAT, cornerDwellS, &cornerDwellS)
/* 3D extensions */
PARAM_ADD(PARAM_UINT8, sensorSet, &sensorSet)
PARAM_ADD(PARAM_UINT8, frontAgg, &frontAgg)
PARAM_ADD(PARAM_UINT8, enAnticip, &enAnticip)
PARAM_ADD(PARAM_UINT8, enRealign, &enRealign)
PARAM_ADD(PARAM_UINT8, enFanGuard, &enFanGuard)
PARAM_ADD(PARAM_UINT8, enSideMem, &enSideMemory)
PARAM_ADD(PARAM_FLOAT, vertEnterF, &vertEnterFront)
PARAM_ADD(PARAM_FLOAT, vertOpen, &vertEnterOpen)
PARAM_ADD(PARAM_FLOAT, vertSideDiff, &vertSideDiff)
PARAM_ADD(PARAM_FLOAT, vertExitF, &vertExitFront)
PARAM_ADD(PARAM_FLOAT, horizOpen, &horizOpenThresh)
PARAM_ADD(PARAM_FLOAT, vertChoiceEps, &vertChoiceEps)
PARAM_ADD(PARAM_FLOAT, vertMinTimeS, &vertMinTimeS)
PARAM_ADD(PARAM_FLOAT, vertMinDz, &vertMinDz)
PARAM_ADD(PARAM_FLOAT, vertConfirmS, &vertConfirmS)
PARAM_ADD(PARAM_FLOAT, vCruiseZ, &vCruiseZ)
PARAM_ADD(PARAM_FLOAT, sinTiltEdge, &sinTiltEdge)
PARAM_ADD(PARAM_FLOAT, vbMargin, &vbMargin)
PARAM_ADD(PARAM_FLOAT, vbFrontMax, &vbFrontMax)
PARAM_ADD(PARAM_FLOAT, vbHoldS, &vbHoldS)
PARAM_ADD(PARAM_FLOAT, graceDist, &graceDist)
PARAM_ADD(PARAM_FLOAT, zcSeenMax, &zcSeenMax)
PARAM_ADD(PARAM_FLOAT, kZc, &kZc)
PARAM_ADD(PARAM_FLOAT, kCenterX, &kCenterX)
PARAM_ADD(PARAM_FLOAT, shaftHalfW, &shaftHalfW)
PARAM_ADD(PARAM_FLOAT, shaftSettleTol, &shaftSettleTol)
PARAM_ADD(PARAM_FLOAT, shaftSettleS, &shaftSettleMaxS)
PARAM_ADD(PARAM_FLOAT, vertStallS, &vertStallS)
PARAM_ADD(PARAM_FLOAT, vertStallDz, &vertStallDz)
PARAM_ADD(PARAM_FLOAT, vertEscapeS, &vertEscapeS)
PARAM_ADD(PARAM_FLOAT, vertEscapeV, &vertEscapeV)
PARAM_ADD(PARAM_FLOAT, dCeiling, &dCeiling)
PARAM_ADD(PARAM_FLOAT, wzAlignDegS, &wzAlignDegS)
PARAM_ADD(PARAM_FLOAT, alignTolDeg, &alignTolDeg)
PARAM_ADD(PARAM_FLOAT, dMinFan, &dMinFan)
PARAM_ADD(PARAM_FLOAT, sideEvEps, &sideEvEps)
PARAM_ADD(PARAM_FLOAT, kSideYaw, &kSideYaw)
PARAM_ADD(PARAM_UINT8, tiltSwap, &tiltSwap)
PARAM_ADD(PARAM_FLOAT, vertFreshS, &vertFreshS)
PARAM_ADD(PARAM_FLOAT, kZHold, &kZHold)
PARAM_ADD(PARAM_FLOAT, ceilCtxS, &ceilCtxS)
PARAM_ADD(PARAM_FLOAT, vertMaxDz, &vertMaxDz)
PARAM_ADD(PARAM_FLOAT, ceilStuckM, &ceilStuckM)
PARAM_ADD(PARAM_FLOAT, hoverS, &hoverS)
PARAM_ADD(PARAM_FLOAT, zMaxM, &zMaxM)
PARAM_ADD(PARAM_FLOAT, zMaxS, &zMaxS)
PARAM_ADD(PARAM_FLOAT, ceilStuckS, &ceilStuckS)
PARAM_ADD(PARAM_FLOAT, floorStepM, &floorStepM)
PARAM_ADD(PARAM_FLOAT, stepGuardS, &stepGuardS)
PARAM_ADD(PARAM_FLOAT, stepVzGain, &stepVzGainScale)
PARAM_ADD(PARAM_FLOAT, stepCeilFrac, &stepCeilFrac)
PARAM_ADD(PARAM_FLOAT, floorStepPre, &floorStepPreM)
PARAM_ADD(PARAM_FLOAT, stepCeilM, &stepCeilM)
PARAM_ADD(PARAM_FLOAT, stepFloorM, &stepFloorM)
PARAM_ADD(PARAM_FLOAT, stepThrTrim, &stepThrTrim)
PARAM_ADD(PARAM_FLOAT, oorOpenS, &oorOpenS)
PARAM_ADD(PARAM_FLOAT, oorOpenM, &oorOpenM)
PARAM_ADD(PARAM_FLOAT, downStaleS, &downStaleS)
PARAM_ADD(PARAM_FLOAT, groundCutM, &groundCutM)
PARAM_ADD(PARAM_FLOAT, groundCutS, &groundCutS)
PARAM_ADD(PARAM_FLOAT, postVertSetS, &postVertSettleS)
PARAM_ADD(PARAM_FLOAT, postVertMaxS, &postVertMaxS)
PARAM_ADD(PARAM_FLOAT, tiltCutDeg, &tiltCutDeg)
PARAM_ADD(PARAM_UINT16, tiltCutMs, &tiltCutMs)
PARAM_ADD(PARAM_FLOAT, kCenterShaft, &kCenterShaft)
PARAM_ADD(PARAM_FLOAT, shaftVMax, &shaftVMax)
PARAM_ADD(PARAM_UINT8, envCheckEn, &envCheckEn)
PARAM_ADD(PARAM_FLOAT, confineM, &confineM)
PARAM_ADD(PARAM_UINT8, confineMin, &confineMin)
PARAM_ADD(PARAM_FLOAT, envCheckS, &envCheckS)
PARAM_ADD(PARAM_UINT8, tofEkfEn, &tofEkfEn)
PARAM_ADD(PARAM_UINT8, tofYawEkf, &tofYawEkf)
PARAM_ADD(PARAM_UINT8, tofFlowOff, &tofFlowOff)
PARAM_GROUP_STOP(samp3d)

LOG_GROUP_START(samp3d)
LOG_ADD(LOG_UINT8, state, &fsmStateLog)
LOG_ADD(LOG_UINT8, isTumbled, &isTumbledLog)
LOG_ADD(LOG_UINT8, usdOn, &usdLoggingActiveLog)
LOG_ADD(LOG_UINT8, flowOk, &flowOkLog)
LOG_ADD(LOG_UINT8, armed, &armedLog)
LOG_ADD(LOG_UINT8, handNear, &handNearLog)
LOG_ADD(LOG_UINT8, exitDet, &exitDetectedLog)
LOG_ADD(LOG_UINT8, exitArmed, &exitArmedLog)
LOG_ADD(LOG_FLOAT, estX, &estXLog)
LOG_ADD(LOG_FLOAT, estY, &estYLog)
LOG_ADD(LOG_FLOAT, estZ, &estZLog)
LOG_ADD(LOG_FLOAT, yawDeg, &estYawDegLog)
LOG_ADD(LOG_FLOAT, advanceDist, &advanceDistLog)
LOG_ADD(LOG_FLOAT, closingRate, &closingRateLog)
LOG_ADD(LOG_FLOAT, ttc, &ttcLog)
LOG_ADD(LOG_UINT8, frontHeld, &frontHeldLog)
LOG_ADD(LOG_UINT8, wallMode, &wallModeLog)
LOG_ADD(LOG_UINT8, cornerMode, &cornerModeLog)
LOG_ADD(LOG_UINT8, hdir, &hdirLog)
LOG_ADD(LOG_FLOAT, vxCmd, &vxCmdLog)
LOG_ADD(LOG_FLOAT, vyCmd, &vyCmdLog)
LOG_ADD(LOG_FLOAT, frontBias, &frontBiasLog)
LOG_ADD(LOG_FLOAT, wallPsi, &wallPsiLog)
LOG_ADD(LOG_FLOAT, adjX, &adjXLog)
LOG_ADD(LOG_FLOAT, adjY, &adjYLog)
LOG_ADD(LOG_FLOAT, adjYawDeg, &adjYawDegLog)
LOG_ADD(LOG_UINT8, landGesture, &landGestureLog)
LOG_ADD(LOG_UINT8, deck3d, &deck3dLog)
LOG_ADD(LOG_UINT8, sensorSet, &sensorSetLog)
LOG_ADD(LOG_UINT8, downFb, &downFbLog)
LOG_ADD(LOG_UINT8, navMode, &navModeLog)
LOG_ADD(LOG_UINT8, alignOn, &alignOnLog)
LOG_ADD(LOG_UINT8, vbLatch, &vbLatchLog)
LOG_ADD(LOG_UINT8, nVert, &nVerticalLog)
LOG_ADD(LOG_FLOAT, vzCmd, &vzCmdLog)
LOG_ADD(LOG_FLOAT, rUp, &rUpLog)
LOG_ADD(LOG_FLOAT, rDown, &rDownLog)
LOG_ADD(LOG_FLOAT, zcErr, &zcErrLog)
LOG_ADD(LOG_FLOAT, sideEv, &sideEvLog)
LOG_ADD(LOG_UINT8, vSeen, &vSeenLog)
LOG_ADD(LOG_UINT8, shaftPhase, &shaftPhaseLog)
LOG_ADD(LOG_UINT8, zStep, &zStepLog)
LOG_ADD(LOG_UINT8, envCheck, &envCheckLog)
LOG_ADD(LOG_UINT8, zMaxHit, &zMaxHitLog)
LOG_ADD(LOG_FLOAT, floorM, &floorLog)
LOG_ADD(LOG_FLOAT, yawCmd, &yawCmdLog)
LOG_ADD(LOG_FLOAT, turnTarget, &turnTargetLog)
LOG_ADD(LOG_UINT8, tofEkfOn, &tofEkfOnLog)
LOG_GROUP_STOP(samp3d)

/* Range-status log (logging only, never used by the navigator): per
 * physical sensor, mm if valid, 14000 (max range + 10000) if out of range
 * / no detection, -1 if invalid -- see rangeCode(). */
LOG_GROUP_START(samp3dRng)
LOG_ADD(LOG_INT16, s0,  &rngCodeLog[0])
LOG_ADD(LOG_INT16, s1,  &rngCodeLog[1])
LOG_ADD(LOG_INT16, s2,  &rngCodeLog[2])
LOG_ADD(LOG_INT16, s3,  &rngCodeLog[3])
LOG_ADD(LOG_INT16, s4,  &rngCodeLog[4])
LOG_ADD(LOG_INT16, s5,  &rngCodeLog[5])
LOG_ADD(LOG_INT16, s6,  &rngCodeLog[6])
LOG_ADD(LOG_INT16, s7,  &rngCodeLog[7])
LOG_ADD(LOG_INT16, s8,  &rngCodeLog[8])
LOG_ADD(LOG_INT16, s9,  &rngCodeLog[9])
LOG_ADD(LOG_INT16, s10, &rngCodeLog[10])
LOG_GROUP_STOP(samp3dRng)

/* (V2-1) plane distance / mean distance selection */
PARAM_GROUP_START(samp3dPl)
/* 1 = plane distance where planar (pairs s5/s6, s0/s2 both-or-neither), 0 = zone mean everywhere (ver1) */
PARAM_ADD(PARAM_UINT8, enable, &plEnable)
/* max planarity lambda_min / sum(lambda) */
PARAM_ADD(PARAM_FLOAT, plEps, &plEps)
/* min RANSAC inliers of the 16 zones */
PARAM_ADD(PARAM_UINT8, minInl, &plMinInl)
/* min inliers / valid zones */
PARAM_ADD(PARAM_FLOAT, inlRatio, &plInlRatio)
/* RANSAC inlier distance, mm */
PARAM_ADD(PARAM_FLOAT, ransacMm, &plRansacMm)
/* min cos(incidence) of the plane seen by the sensor */
PARAM_ADD(PARAM_FLOAT, minCos, &plMinCos)
/* fan angle for the wall-angle estimate while s0/s2 use planes, deg */
PARAM_ADD(PARAM_FLOAT, fanAlphaPl, &fanAlphaPlDeg)
PARAM_GROUP_STOP(samp3dPl)

LOG_GROUP_START(samp3dPl)
/* bit s = sensor s gave the navigator its plane distance */
LOG_ADD(LOG_UINT16, src, &plSrcLog)
/* bit s = sensor s planar (before the pair rule) */
LOG_ADD(LOG_UINT16, ok, &plOkLog)
LOG_ADD(LOG_UINT8, nFit, &plNFitLog)
LOG_ADD(LOG_UINT32, calcUs, &plCalcUsLog)
/* planarity of each sensor's last fit, -1 = no plane (fewer than minInl valid zones / inliers) */
LOG_ADD(LOG_FLOAT, pl0, &plScoreLog[0])
LOG_ADD(LOG_FLOAT, pl1, &plScoreLog[1])
LOG_ADD(LOG_FLOAT, pl2, &plScoreLog[2])
LOG_ADD(LOG_FLOAT, pl3, &plScoreLog[3])
LOG_ADD(LOG_FLOAT, pl4, &plScoreLog[4])
LOG_ADD(LOG_FLOAT, pl5, &plScoreLog[5])
LOG_ADD(LOG_FLOAT, pl6, &plScoreLog[6])
LOG_ADD(LOG_FLOAT, pl7, &plScoreLog[7])
LOG_ADD(LOG_FLOAT, pl8, &plScoreLog[8])
LOG_ADD(LOG_FLOAT, pl9, &plScoreLog[9])
LOG_ADD(LOG_FLOAT, pl10, &plScoreLog[10])
LOG_GROUP_STOP(samp3dPl)
