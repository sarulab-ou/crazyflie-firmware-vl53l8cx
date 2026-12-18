/*
 * app_cf_brushless_samp3d_tunnel_ver3.c
 *
 * Purpose: fly a HORIZONTAL tunnel (transparent ceiling, same setup as
 * app_cf_brushless_samp3d_tunnel_ver2) on the FLOW DECK ALONE, and record the
 * vl53l8cx 8x8 point clouds (64 zones per sensor) on the microSD card.
 *
 * Derived from app_cf_brushless_samp3d_tunnel_lighthouse. Same navigator,
 * same state machine, same takeoff / height / landing. What changed:
 *
 * (V3-1) No Lighthouse system. The Lighthouse deck may stay mounted, but the
 *   firmware is built WITHOUT its driver (app-config: CONFIG_DECK_LIGHTHOUSE
 *   not set), so nothing from it reaches the EKF. Removed with it: the
 *   Lighthouse wait before takeoff, the LH / flow flight choice
 *   (lighthouse.method), the Lighthouse-lost and geofence landings, the
 *   lhOk / lhFlight / nBs logs and the lhBs uSD event.
 *
 * (V3-2) EKF input = flow deck only (optical flow + its down zrange), as in
 *   the stock firmware. The app sets motion.disable = 0 at start so the flow
 *   measurements are fused. The vl53l8cx ToF is NOT fed to the EKF: it is used
 *   only by this app (setpoints from the navigator) and for the uSD logs.
 *
 * Kept from the Lighthouse version:
 *
 * (L-1) Horizontal only (ver2's 2D navigator: reflex layer, TTC memory,
 *   wall_mode carrot, corner yaw turns, fan guards, side-openness memory,
 *   wall angle, environment check, exit / stuck detection). The up beam s8
 *   (disabled by default: app-config VL53L8CX mask 0x0E7) is used only for
 *   the hand trigger, the override kill switch and the pinned-to-ceiling guard.
 *
 * (L-2) Ranges = the 64-zone mean vl53l8cx.sN computed by the deck driver
 *   (system.c: mean of the 8x8 zones with distance > 0).
 *
 * (L-3) Height = flow deck zrange held at cruiseH (0.25 m):
 *       h = range.zrange * cos(roll) * cos(pitch)
 *       z_setpoint = zOff + h_ref,   zOff = lowpass(stateEstimate.z - h)
 *   With the flow deck alone the Kalman z already follows zrange, so zOff
 *   stays close to 0; the scheme is kept so that the behaviour matches the
 *   Lighthouse version. Landing cuts the motors on h.
 *
 * (L-4) Yaw: after the Kalman reset before takeoff the yaw is ~0. The
 *   heading at takeoff (startYaw) is held during takeoff / hover / landing,
 *   and the navigator's "cardinal" headings are startYaw + k*90 deg. Place the
 *   UAV facing along the tunnel.
 *
 * (L-5) ADVANCE lasts advanceS (30 s), then LAND (timeUp = 1). The other
 *   ver2 landing reasons (exit, stuck, environment, height ceiling, ...) stay.
 *
 * (V3-3) uSD save on landing / crash. Every end of a flight closes the log
 *   file through the uSD driver (usd.logging = 0: the driver writes what is
 *   left in its buffer, appends the CRC and closes the file):
 *     - landing complete           -> after usdLandTailMs  (300 ms)
 *     - crash (tumble / tilt, override kill, supervisor locked / disarmed in
 *       the air, dropped to the floor in ADVANCE)
 *                                  -> after usdCrashTailMs (500 ms), so the
 *                                     impact itself is in the log
 *     - any other way back to IDLE -> at once
 *   The app then waits for the driver to report the closed file
 *   (usddeckFileSize() > 0) and logs samp3d.usdSave = 4 (saved) with the
 *   file size; 5 = not closed within usdSaveToMs.
 *
 * (V3-4) Flights flown from cfclient (manual / its own commander), while the
 *   app is in IDLE, are logged too (samp3d.extLog = 1):
 *     - start: armed (or motors spinning) from outside the app
 *     - end:   tumble / tilt / supervisor locked -> crash tail;
 *              disarmed with h > extAirM         -> crash tail;
 *              disarmed on the floor, or motors idle for 2 s
 *              (supervisor isFlying)              -> landing tail
 *   samp3d.extFlight: 0 none, 1 armed, 2 flying. IDLE no longer holds a
 *   priority-3 stop setpoint: it sends one, then relaxes the commander
 *   priority so the cfclient setpoints get through. The app's own mission
 *   does not start while the UAV is armed or flying from outside.
 *
 * Point cloud logging: the deck driver fires one uSD event per sensor and
 * fresh frame (tof64s0/1/2/5/6/7, system.c); config.txt lists the 64 zone
 * distances of each. This app fires "pose" every samp3d.poseDiv ticks
 * (default 2 = 25 Hz).
 *
 * SENSOR MAP (vl53l8cx.sN): s0 front-left, s1 center, s2 front-right,
 * s5 left, s6 right, s7 back, s8 up.
 *
 * Trigger: auto start, param samp3d.start = 1, or a hand within samp3d.handMm
 * over s8. Override kill switch: up + back or up + right within
 * samp3d.overrideMm.
 *
 * UNTESTED ON HARDWARE as of this writing.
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
#include "usddeck.h"

#define DEBUG_MODULE "SAMP3D_V3"

/* (V3-1) The Lighthouse must not be in the build: its driver would feed the
 * sweeps to the EKF. The deck can stay mounted without a driver. */
#ifdef CONFIG_DECK_LIGHTHOUSE
#error "app_cf_brushless_samp3d_tunnel_ver3 flies on the flow deck alone: build without CONFIG_DECK_LIGHTHOUSE (see app-config)"
#endif

/* vl53l8cx log variable names per beam -- see SENSOR MAP above. */
#define SENSOR_FL "s0"
#define SENSOR_C  "s1"
#define SENSOR_FR "s2"
#define SENSOR_L  "s5"
#define SENSOR_R  "s6"
#define SENSOR_B  "s7"
#define SENSOR_U  "s8"

/* Mount geometry (m), vl53l8cx-position.md -- used by the wall angle (H). */
static const float OFF_S  = 0.0175f;   /* s5/s6, +-y */
static const float FAN_COS = 0.70710678f, FAN_SIN = 0.70710678f;   /* s0/s2 at +-45 deg yaw */
static const float FAN_PX = 0.0493f, FAN_PY = 0.011f;              /* s0/s2 mount */

/* Zero-payload event: the "pose" stream's variables are listed in config.txt. */
EVENTTRIGGER(pose)

/* ========================= Mission parameters ========================= */
static uint8_t startMission = 0;

/* --- auto start ---
 * autoStart = 1: autoStartS after systemWaitStart() (= appMain() entry) the
 * mission is started once, as if samp3d.start had been set to 1. The normal
 * gating still applies (flow deck ready, Kalman reset), then the
 * app arms and takes off. Only once per boot; set autoStart = 0 to disable. */
static uint8_t autoStart    = 1;
static float autoStartS     = 3.0f;

/* --- takeoff (inside the tunnel) --- */
static float softStartMs   = 300.0f;  /* ms, vz ease-up before the rise; 0 = off */
static float softStartVz   = 0.15f;   /* m/s */
static float riseHeight    = 0.30f;   /* m (zrange), reached first */
static float cruiseHeight  = 0.25f;   /* m (zrange), held for the whole flight */
static float descendS      = 2.0f;    /* s, riseHeight -> cruiseHeight */
static float hoverS        = 3.0f;    /* s, hover at cruiseHeight before ADVANCE (incl. ADVANCE_INIT) */
static float advanceInitS  = 0.4f;    /* s, navigator priming at zero velocity */
static float advanceS      = 30.0f;   /* s, (L-5) ADVANCE duration, then LAND */

/* --- (L-3) height from the flow deck zrange --- */
static uint8_t zrTiltComp  = 1;       /* 1 = h = zrange * cos(roll) * cos(pitch) */
static float zOffTauS      = 0.5f;    /* s, low-pass of zOff = estZ - h */
static float zrLostS       = 1.0f;    /* s, zrange invalid this long in flight -> LAND */

/* Ablation config, as in ver2: 0 baseline 1 memory 2 reflex 3 both. */
static uint8_t ablationCfg = 3;

/* --- reflex safety layer --- */
static float dMin        = 0.12f;
static float kSafe       = 1.2f;
static float aMaxSafety  = 1.0f;
static float staleCapS   = 0.3f;

/* --- memory: TTC braking --- */
static float ttcStopS    = 0.9f;
static float ttcSlowS    = 2.2f;
static float ttcRateEps  = 0.001f;
static float kTtcMargin  = 1.0f;

/* --- wall following (carrot) --- */
static float vCruise        = 0.16f;
static float advanceRampUpS = 1.0f;
static float kForward       = 1.0f;
static float dSafeFront     = 0.18f;
static float sMax           = 0.35f;
static float kCarrot        = 1.5f;
static float vSlow          = 0.06f;
static float slowdownFront  = 0.30f;
static float kCenter        = 0.5f;
static float kCenterFront   = 0.1f;
static float centerTauS     = 0.30f;
static float yCenterMax     = 0.10f;

/* --- wall confidence -> wall_mode --- */
#define WALL_HIST_LEN 8
static float wallStdTh            = 0.03f;
static float wallActiveMax        = 0.80f;
static float frontActiveMinMargin = 0.02f;
static int8_t wallConfMax         = 20;
static int8_t wallConfEnter       = 5;
static int8_t wallConfExit        = 0;

/* --- corner negotiation --- */
static float cornerEnter          = 0.24f;
static float cornerExit           = 0.34f;
static float tieEps               = 0.02f;
static float vyCreep              = 0.04f;
static float vProbe               = 0.05f;
static float forwardProbeMargin   = 0.04f;
static float wzTurnSlowDegS       = 34.4f;
static float kOpenVy              = 0.15f;
static float vyCreepMax           = 0.10f;
static float kOpenWzDegS          = 45.8f;
static float wzTurnMaxDegS        = 57.3f;
static float cornerYawTolDeg      = 10.0f;
static float cornerDwellS         = 0.8f;

static uint8_t frontAgg       = 0;    /* 0 = rC, 1 = min(rFL, rC, rFR) */
static uint8_t enFanGuard     = 1;    /* (F) */
static uint8_t enSideMemory   = 1;    /* (G) */
static float dMinFan          = 0.10f;
static float sideEvEps        = 0.02f;
static float kSideYaw         = 0.5f;

/* (H) wall angle from the fan + side beams */
static uint8_t enWallYaw      = 1;
static float wallFanMax       = 1.2f;
static float fanAlphaDeg      = 25.0f;  /* effective fan angle of the zone MEAN (ver1 calibration, 4x4) --
                                         * recheck for the 8x8 mean */
static float wallYawAgreeDeg  = 8.0f;
static float wallYawMaxDeg    = 20.0f;
static float wallYawTauS      = 1.0f;

/* --- cardinal yaw lock --- */
static float wallSeenMax           = 0.60f;
static float horizStraightFrontMin = 0.32f;

/* --- stuck detection --- */
static float stuckWindowS      = 1.0f;
static float stuckProgressMin  = 0.03f;
static int8_t stuckCountEnter  = 3;
static float stuckTimeoutS     = 10.0f;

/* --- exit detection (all three horizontal directions open) --- */
static float exitFrontMm   = 1200.0f;
static float exitSideMm    = 1000.0f;
static float exitHoldTimeS = 0.6f;
static float exitArmDistM  = 1.0f;   /* m of progress in ADVANCE before exit detection arms */

/* --- environment check before a corner turn --- */
static uint8_t envCheckEn     = 1;
static float confineM         = 0.60f;
static uint8_t confineMin     = 3;
static float envCheckS        = 0.50f;

/* --- guards --- */
static float ceilStuckM   = 0.06f;  /* s8 nearer than this ... */
static float ceilStuckS   = 1.0f;   /* ... this long -> LAND */
static float zMaxM        = 0.45f;  /* h above this ... (0 = off) */
static float zMaxS        = 0.30f;  /* ... this long -> LAND */
static float groundCutM   = 0.06f;  /* h below this in ADVANCE ... */
static float groundCutS   = 1.0f;   /* ... this long -> motors off */
static float oorOpenS     = 0.5f;   /* horizontal beam reads 0 this long -> open at oorOpenM */
static float oorOpenM     = 2.0f;
static float tiltCutDeg   = 60.0f;
static uint16_t tiltCutMs = 100;
static uint16_t deckLostMs = 300;

/* --- triggers --- */
static uint8_t handEn             = 1;    /* 1 = hand over s8 starts the mission */
static uint16_t handTriggerMm     = 300;
static uint16_t overrideTriggerMm = 100;
static uint16_t debounceMs        = 100;

/* --- landing --- */
static float landSpeed   = 0.15f;
static float landCutoffM = 0.04f;   /* h (zrange) below this -> motors off */

/* --- misc --- */
static uint16_t estResetWaitMs = 1000;  /* after the Kalman reset: let the flow deck settle the state */
static float logRotS = 0.0f;            /* s, uSD file rotation (0 = off: a rotation gap would cut the point cloud) */
static uint16_t logRotGapMs = 300;
/* (V3-3) uSD save on landing / crash */
static uint16_t usdLandTailMs  = 300;   /* keep logging this long after touchdown, then close the file */
static uint16_t usdCrashTailMs = 500;   /* keep logging this long after a crash (records the impact) */
static uint16_t usdSaveToMs    = 3000;  /* the driver should report the closed file within this time */
/* (V3-4) cfclient flights */
static uint8_t extLog  = 1;             /* 1 = log flights flown from cfclient too */
static float extAirM   = 0.10f;         /* disarmed above this h = stopped in the air (crash) */
static uint8_t poseDiv = 2;             /* "pose" uSD event every poseDiv ticks (2 = 25 Hz) -- the point
                                         * clouds already take ~12 kB/s on the shared deck SPI */

static const float takeoffTime_s   = 1.0f;
static const float landMaxTime_s   = 6.0f;
static const uint16_t loopDt_ms    = 20;   /* 50 Hz */
static const float loopDt_s        = 0.020f;
static const uint16_t deckStableMs = 500;
static const uint16_t prearmMs     = 1000;
static const uint16_t armingTimeoutMs = 3000;
static const float R_INF = 10.0f;
static const float RAD2DEG = 57.29577951308232f;
static const float DEG2RAD = 0.017453292519943295f;

#define TTC_HIST_LEN 15    /* 0.3 s */
#define SIDE_HIST_LEN 75   /* 1.5 s */

/* ========================= App state machine ========================= */
/* Same numbers as ver1/ver2 for samp3d.state (ADJUST / ENTER are unused). */
typedef enum {
  APP_IDLE = 0,
  APP_WAIT_FOR_DECK,
  APP_PREARM,
  APP_ARMING,
  APP_ARM_SOFTSTART,
  APP_TAKEOFF_RISE,
  APP_DESCEND,
  APP_ADJUST_UNUSED,
  APP_ENTER_UNUSED,
  APP_ADVANCE_INIT,
  APP_ADVANCE,
  APP_LAND,
  APP_HOVER
} appState_t;

static appState_t appState = APP_IDLE;

/* Land reasons (samp3dLh.landWhy). Same numbers as the Lighthouse version;
 * 7 (Lighthouse lost) and 8 (geofence) are no longer used. */
enum {
  LW_NONE = 0, LW_TIMEUP, LW_EXIT, LW_STUCK, LW_ENV, LW_ZMAX, LW_CEIL,
  LW_UNUSED_LHLOST, LW_UNUSED_FENCE, LW_ZRLOST, LW_DECKLOST, LW_STOP
};

/* ========================= Logging vars ========================= */
static uint8_t fsmStateLog = 0;
static uint8_t isTumbledLog = 0;
static uint8_t usdLoggingActiveLog = 0;

/* (V3-3) uSD save state (samp3d.usdSave) and why it was closed (samp3d.usdWhy) */
enum { USD_OFF = 0, USD_LOGGING, USD_TAIL, USD_CLOSING, USD_SAVED, USD_SAVE_TIMEOUT };
enum { USDW_NONE = 0, USDW_LAND, USDW_CRASH, USDW_ABORT };
/* crash cause (samp3d.crashWhy) */
enum { CW_NONE = 0, CW_OVERRIDE, CW_TUMBLE, CW_SUPERVISOR, CW_GROUND };
static uint8_t usdSaveLog = USD_OFF;
static uint8_t usdWhyLog = USDW_NONE;
static uint32_t usdBytesLog = 0;      /* size of the last saved file [B] */
static uint8_t crashWhyLog = CW_NONE;
/* (V3-4) flight from cfclient (samp3d.extFlight) */
enum { EXT_NONE = 0, EXT_ARMED, EXT_FLYING };
static uint8_t extFlightLog = EXT_NONE;
static uint8_t flowOkLog = 0;
static uint8_t armedLog = 0;
static uint8_t handNearLog = 0;
static uint8_t exitDetectedLog = 0;
static uint8_t exitArmedLog = 0;
static float advanceDistLog = 0.0f;
static float closingRateLog = 0.0f;
static float ttcLog = 99.0f;
static uint8_t frontHeldLog = 0;
static uint8_t wallModeLog = 0;
static uint8_t cornerModeLog = 0;
static float vxCmdLog = 0.0f;
static float vyCmdLog = 0.0f;
static float frontBiasLog = 0.0f;
static float wallPsiLog = 0.0f;
static uint8_t landGestureLog = 0;
static float sideEvLog = 0.0f;
static uint8_t envCheckLog = 0;
static uint8_t zMaxHitLog = 0;
static float yawCmdLog = 0.0f;
static float turnTargetLog = 0.0f;
static float upLog = 0.0f;            /* m, s8 (what it sees through the transparent ceiling), -1 = none */

/* (L-3) / (L-4) / (L-5) */
static float hLog = -1.0f;            /* m, tilt-compensated zrange, -1 = invalid */
static float hRefLog = 0.0f;          /* m, commanded height above the floor */
static float zOffLog = 0.0f;          /* m, estZ - h (low-passed) */
static float advTLog = 0.0f;          /* s in ADVANCE */
static float startYawLog = 0.0f;      /* deg, heading held at takeoff / base of the cardinals */
static uint8_t landWhyLog = LW_NONE;

/* Flight phase for the logs (samp3d.phase): what the drone is doing now. */
enum {
  PH_GROUND = 0,    /* IDLE / WAIT_FOR_DECK / PREARM / ARMING */
  PH_TAKEOFF,       /* SOFTSTART / RISE / DESCEND / HOVER / ADVANCE_INIT */
  PH_STRAIGHT,      /* ADVANCE, straight section (no corner turn, no wall mode) */
  PH_WALL,          /* ADVANCE, straight section, wall-follow mode (close to a wall) */
  PH_CORNER,        /* ADVANCE, 90-deg corner turn in progress */
  PH_LAND           /* LAND */
};
static uint8_t phaseLog = PH_GROUND;
static uint8_t inStraightLog = 0;     /* straight-tunnel detector (yaw lock to the wall angle) */
static int8_t turnDirLog = 0;         /* +1 left, -1 right, 0 = no turn */
static uint16_t cornerCntLog = 0;     /* corner turns started since takeoff */
static uint8_t autoStartedLog = 0;

/* Range-status log: navigator input per physical sensor (mm valid, 14000 =
 * out of range / no detection, -1 = invalid / not published). */
#define RNG_MAX_MM   4000.0f
#define RNG_OOR_CODE ((int16_t)(4000 + 10000))
#define RNG_INV_CODE ((int16_t)(-1))
static int16_t rngCodeLog[9];

static inline int16_t rangeCode(float mm)
{
  if (mm < 0.0f) return RNG_INV_CODE;
  if (mm <= 0.0f || mm > RNG_MAX_MM) return RNG_OOR_CODE;
  return (int16_t)(mm + 0.5f);
}

/* ========================= Helpers ========================= */
static inline float clampf(float x, float lo, float hi)
{
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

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

/* (L-4) Cardinal headings are relative to the takeoff heading (startYaw). */
static float cardinalBaseDeg = 0.0f;

static inline float nearestCardinalDeg(float deg)
{
  float rel = wrapDeg180(deg - cardinalBaseDeg);
  float cards[4] = {0.0f, 90.0f, 180.0f, -90.0f};
  float best = cards[0];
  float bestErr = fabsf(wrapDeg180(rel - cards[0]));
  for (int i = 1; i < 4; i++) {
    float err = fabsf(wrapDeg180(rel - cards[i]));
    if (err < bestErr) { bestErr = err; best = cards[i]; }
  }
  return wrapDeg180(cardinalBaseDeg + best);
}

#ifndef LOG_VARID_IS_VALID
#define LOG_VARID_IS_VALID(varId) ((varId) != 0xffffu)
#endif
#ifndef PARAM_VARID_IS_VALID
#define PARAM_VARID_IS_VALID(varId) ((varId).id != 0xffffu)
#endif

static inline float readMm(logVarId_t id, bool present)
{
  return present ? logGetFloat(id) : 0.0f;
}

/* Absolute position + yaw setpoint. */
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

/* Body-frame forward/lateral velocity + absolute z / yaw. */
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

static void stopSetpoint(setpoint_t *setpoint)
{
  memset(setpoint, 0, sizeof(setpoint_t));
}

/* Fixed x/y, constant z velocity: soft-start and landing. */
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

typedef struct {
  bool state;
  uint32_t changeTick;
} Debounce;

static bool debounceTick(Debounce *db, bool raw, uint32_t nowTick, uint16_t dbMs)
{
  if (raw == db->state) {
    db->changeTick = 0;
  } else {
    if (db->changeTick == 0) {
      db->changeTick = nowTick;
    } else if ((nowTick - db->changeTick) > M2T(dbMs)) {
      db->state = raw;
      db->changeTick = 0;
    }
  }
  return db->state;
}

/* ===================== (V3-3) uSD save ===================== */
static paramVarId_t idUsdLogging;
static bool usdStopPending = false;
static uint32_t usdStopAtTick = 0;
static uint32_t usdCloseTick = 0;

static inline bool usdIsLogging(void)
{
  return (usdSaveLog == USD_LOGGING) || (usdSaveLog == USD_TAIL);
}

static void usdStart(uint32_t now)
{
  (void)now;
  if (usdIsLogging()) return;
  DEBUG_PRINT("Start uSD logging\n");
  paramSetInt(idUsdLogging, 1);
  usdStopPending = false;
  usdSaveLog = USD_LOGGING;
  usdWhyLog = USDW_NONE;
}

/* Close the log file tailMs from now. The first request sets the time (a
 * later "IDLE" request must not cut a crash tail short); a crash always
 * wins as the reason. */
static void usdRequestSave(uint32_t now, uint16_t tailMs, uint8_t why)
{
  if (!usdIsLogging()) return;
  if (!usdStopPending) {
    usdStopPending = true;
    usdStopAtTick = now + M2T(tailMs);
    usdWhyLog = why;
    usdSaveLog = USD_TAIL;
    DEBUG_PRINT("uSD: closing the log in %d ms (%s)\n", (int)tailMs,
                (why == USDW_LAND) ? "landed" : ((why == USDW_CRASH) ? "CRASH" : "stopped"));
  } else if (why == USDW_CRASH) {
    usdWhyLog = USDW_CRASH;
  }
}

/* Once per tick: stop the driver when the tail is over, then wait for the
 * closed file. */
static void usdSaveTick(uint32_t now)
{
  if (usdStopPending && ((int32_t)(now - usdStopAtTick) >= 0)) {
    usdStopPending = false;
    paramSetInt(idUsdLogging, 0);
    usdSaveLog = USD_CLOSING;
    usdCloseTick = now;
  }
  if (usdSaveLog == USD_CLOSING) {
    uint32_t size = usddeckFileSize();   /* 0 until the driver has closed the file */
    if (!usddeckLoggingEnabled() && (size > 0)) {
      usdBytesLog = size;
      usdSaveLog = USD_SAVED;
      DEBUG_PRINT("uSD: log saved (%lu B)\n", (unsigned long)size);
    } else if ((now - usdCloseTick) > M2T(usdSaveToMs)) {
      usdSaveLog = USD_SAVE_TIMEOUT;
      DEBUG_PRINT("WARNING: uSD log not closed after %d ms (SD card / deck?)\n", (int)usdSaveToMs);
    }
  }
}

/* ===================== Horizontal navigator (ver2's 2D path) ===================== */
enum { B_FL = 0, B_C, B_FR, B_L, B_R, B_B, B_U, NB };

typedef struct {
  float lastValid[NB];
  float freshT[NB];

  float rfHist[WALL_HIST_LEN];
  uint8_t rfHistIdx;
  int8_t wallConf;
  bool wallMode;

  bool cornerMode;
  int8_t turnDir;        /* +1 left, -1 right */
  float turnTargetDeg;
  float turnDoneT;
  uint8_t turnSteps;

  float posRefX, posRefY;
  float tRefS;
  uint8_t stuckCount;

  float lastVx, lastVy;

  bool yawLocked;
  float yawLockRefDeg;
  bool inStraightH;
  float desiredYawDeg;
  float yawAnchorDeg;

  float ttcHist[TTC_HIST_LEN];
  uint16_t ttcHistIdx;
  bool ttcHistFilled;

  float missionTimeS;

  bool switchBlocked;
  float blockT0;
  bool landRequest;
  uint8_t envState;   /* 0 tunnel, 1 not a tunnel, 2 switch held, 3 land requested */

  float lpLat, lpFront;

  float sideHist[2][SIDE_HIST_LEN];
  uint16_t sideHistIdx, sideHistCount;
  float lastSideEv;
} WelrState;

static void welrStateReset(WelrState *s, float startYawDeg, const float r0[NB], float nowX, float nowY)
{
  memset(s, 0, sizeof(*s));
  for (int i = 0; i < NB; i++) s->lastValid[i] = r0[i];
  s->blockT0 = -1.0f;
  s->desiredYawDeg = startYawDeg;
  s->yawLockRefDeg = startYawDeg;
  s->yawAnchorDeg = startYawDeg;
  s->posRefX = nowX; s->posRefY = nowY;
}

static float holdIfInvalid(float rawVal, bool valid, bool enableReflexSafety,
                           float *lastValid, float *freshT, float nowS)
{
  if (valid) {
    *lastValid = rawVal;
    *freshT = nowS;
    return rawVal;
  }
  if (enableReflexSafety) return *lastValid;
  return R_INF;
}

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

/* (F) bound the velocity component along a beam by that beam's clearance. */
static void dirGuard(float *a, float *b, float nA, float nB, float r, float dLim, float kSafeGain)
{
  float comp = (*a) * nA + (*b) * nB;
  float cap = kSafeGain * fmaxf(r - dLim, 0.0f);
  if (comp > cap) {
    *a -= (comp - cap) * nA;
    *b -= (comp - cap) * nB;
  }
}

static float yawToward(float curDeg, float goalDeg, float maxStepDeg)
{
  float e = wrapDeg180(goalDeg - curDeg);
  return wrapDeg180(curDeg + clampf(e, -maxStepDeg, maxStepDeg));
}

static bool envGate(WelrState *s, bool confinedNow)
{
  if (!envCheckEn || confinedNow) return true;
  s->switchBlocked = true;
  return false;
}

typedef struct {
  float vxBody, vyBody, yawDeg;
  float closingRate, ttc, frontBias;
  float wallPsiDeg;
  uint8_t held;
} WelrOut;

/* One 50 Hz tick. Inputs: ranges in m (R_INF if invalid) + validity per
 * beam, the floor height h from the flow deck, and the estimator pose (stuck
 * detection only). */
static void welrTick(WelrState *s, float dt, float estX, float estY, float estYawDeg,
                     const float rIn[NB], const bool vIn[NB], const bool present[NB],
                     float hM, bool hValid,
                     bool enableReflexSafety, bool enableMemoryTtc, WelrOut *o)
{
  s->missionTimeS += dt;
  float t = s->missionTimeS;
  float dmin = dMin;

  bool fanOK = present[B_FL] && present[B_FR];

  /* -------- hold-last-valid (reflex layer) -------- */
  float r[NB];
  for (int i = 0; i < NB; i++) {
    r[i] = holdIfInvalid(rIn[i], vIn[i], enableReflexSafety, &s->lastValid[i], &s->freshT[i], t);
  }
  o->held = fanOK ? ((vIn[B_FL] && vIn[B_C] && vIn[B_FR]) ? 0 : 1) : (vIn[B_C] ? 0 : 1);

  float rFL = r[B_FL], rC = r[B_C], rFR = r[B_FR];
  float rL = r[B_L], rR = r[B_R], rB = r[B_B];

  float rF = (frontAgg == 1 && fanOK) ? fminf(rFL, fminf(rC, rFR)) : rC;
  float frontBias = fanOK ? (rFL - rFR) : 0.0f;   /* > 0: more open to the left */
  float frontOpen = fanOK ? fmaxf(rFL, fmaxf(rC, rFR)) : rC;
  o->frontBias = frontBias;

  /* -------- environment check (before a corner turn) --------
   * The ceiling is transparent and not counted; the floor (flow deck) is. */
  bool envF = rC < confineM, envB = rB < confineM;
  bool envL = rL < confineM, envR = rR < confineM;
  bool envD = hValid && (hM < confineM);
  int envN = (envF?1:0) + (envB?1:0) + (envL?1:0) + (envR?1:0) + (envD?1:0);
  bool confinedNow = (envN >= (int)confineMin) && (envD || (envL && envR) || (envF && envB));
  s->switchBlocked = false;

  /* -------- (H) wall angle from the fan + side beams -------- */
  bool psiValid = false;
  float psiRad = 0.0f;
  if (fanOK && enWallYaw && !s->cornerMode &&
      vIn[B_L] && vIn[B_R] && vIn[B_FL] && vIn[B_FR] &&
      (rL < wallSeenMax) && (rR < wallSeenMax) && (rFL < wallFanMax) && (rFR < wallFanMax)) {
    float sa = sinf(fanAlphaDeg * DEG2RAD), ca = cosf(fanAlphaDeg * DEG2RAD);
    float pL = atanf((rL + OFF_S - FAN_PY - rFL * sa) / (rFL * ca + FAN_PX));
    float pR = -atanf((rR + OFF_S - FAN_PY - rFR * sa) / (rFR * ca + FAN_PX));
    float pM = 0.5f * (pL + pR);
    if ((fabsf(pL - pR) < wallYawAgreeDeg * DEG2RAD) && (fabsf(pM) < wallYawMaxDeg * DEG2RAD)) {
      psiValid = true;
      psiRad = pM;
    }
  }
  o->wallPsiDeg = psiValid ? psiRad * RAD2DEG : -99.0f;

  float vxUb = kSafe * fmaxf(rF - dmin, 0.0f);
  float vxLb = -kSafe * fmaxf(rB - dmin, 0.0f);
  float vyUb = kSafe * fmaxf(rL - dmin, 0.0f);
  float vyLb = -kSafe * fmaxf(rR - dmin, 0.0f);

  /* -------- wall confidence -> wall_mode -------- */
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

  /* -------- closing rate / TTC -------- */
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

  /* -------- stuck detection (x/y progress) -------- */
  if ((t - s->tRefS) >= stuckWindowS) {
    float dx = estX - s->posRefX, dy = estY - s->posRefY;
    float dp = sqrtf(dx * dx + dy * dy);
    s->posRefX = estX; s->posRefY = estY;
    s->tRefS = t;
    if (dp < stuckProgressMin) {
      if (s->stuckCount < 50) s->stuckCount++;
    } else {
      if (s->stuckCount > 0) s->stuckCount--;
    }
  }

  /* -------- (G) side-openness memory -------- */
  if (!s->cornerMode) {
    s->sideHist[0][s->sideHistIdx] = fanOK ? fmaxf(rFL, rL) : rL;
    s->sideHist[1][s->sideHistIdx] = fanOK ? fmaxf(rFR, rR) : rR;
    s->sideHistIdx = (uint16_t)((s->sideHistIdx + 1) % SIDE_HIST_LEN);
    if (s->sideHistCount < SIDE_HIST_LEN) s->sideHistCount++;
  }
  float evL = 0.0f, evR = 0.0f;
  for (uint16_t i = 0; i < s->sideHistCount; i++) {
    evL = fmaxf(evL, s->sideHist[0][i]);
    evR = fmaxf(evR, s->sideHist[1][i]);
  }

  /* -------- corner mode: a 90-deg yaw turn to the next cardinal -------- */
  if (!s->cornerMode) {
    if (((rF < cornerEnter) || (s->stuckCount >= (uint8_t)stuckCountEnter)) && envGate(s, confinedNow)) {
      s->cornerMode = true;
      float cornerBaseDeg = s->yawLocked ? s->yawLockRefDeg : nearestCardinalDeg(estYawDeg);
      float yawDevRad = wrapDeg180(estYawDeg - cornerBaseDeg) * DEG2RAD;
      float ev = (evL - evR) + kSideYaw * yawDevRad;
      s->lastSideEv = ev;
      if (enSideMemory && (fabsf(ev) > sideEvEps)) {
        s->turnDir = (ev > 0.0f) ? 1 : -1;
      } else if (fabsf(rL - rR) < tieEps) {
        if (fabsf(frontBias) > tieEps) s->turnDir = (frontBias > 0.0f) ? 1 : -1;
        else s->turnDir = (rL >= rR) ? 1 : -1;
      } else {
        s->turnDir = (rL >= rR) ? 1 : -1;
      }
      s->turnTargetDeg = wrapDeg180(cornerBaseDeg + 90.0f * (float)s->turnDir);
      s->turnDoneT = -1.0f;
      s->turnSteps = 1;
      s->desiredYawDeg = estYawDeg;
      s->yawLocked = false;
      s->inStraightH = false;
      DEBUG_PRINT("Corner: turn %s to %.0f deg\n", (s->turnDir > 0) ? "LEFT" : "RIGHT", (double)s->turnTargetDeg);
    }
  } else {
    bool turnDone = fabsf(wrapDeg180(s->turnTargetDeg - estYawDeg)) < cornerYawTolDeg;
    if (turnDone && (rF > cornerExit)) {
      s->cornerMode = false;
      s->yawLockRefDeg = s->turnTargetDeg;
      s->yawLocked = true;
      s->desiredYawDeg = s->turnTargetDeg;
      s->sideHistCount = 0;
      s->sideHistIdx = 0;
      s->stuckCount = 0;
    } else if (turnDone) {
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

  /* -------- straight-tunnel detection + yaw lock -------- */
  bool straightHNow = !s->cornerMode && (rF > horizStraightFrontMin) && (rL < wallSeenMax) && (rR < wallSeenMax);
  if (straightHNow && !s->inStraightH) {
    s->inStraightH = true;
    s->yawAnchorDeg = (fabsf(wrapDeg180(estYawDeg - s->yawLockRefDeg)) < 30.0f) ? s->yawLockRefDeg
                                                                                : nearestCardinalDeg(estYawDeg);
    s->yawLockRefDeg = s->yawAnchorDeg;
    if (psiValid) s->yawLockRefDeg = wrapDeg180(estYawDeg - psiRad * RAD2DEG);
    s->yawLocked = true;
    s->desiredYawDeg = s->yawLockRefDeg;
  } else if (!straightHNow && s->inStraightH) {
    s->inStraightH = false;
    s->yawLocked = false;
  }
  /* (H) in straight flight, pull the yaw reference onto the corridor axis */
  if (s->inStraightH && s->yawLocked && psiValid) {
    float aw = dt / (wallYawTauS + dt);
    float hw = wrapDeg180(estYawDeg - psiRad * RAD2DEG);
    s->yawLockRefDeg = wrapDeg180(s->yawLockRefDeg + aw * wrapDeg180(hw - s->yawLockRefDeg));
    float dA = clampf(wrapDeg180(s->yawLockRefDeg - s->yawAnchorDeg), -wallYawMaxDeg, wallYawMaxDeg);
    s->yawLockRefDeg = wrapDeg180(s->yawAnchorDeg + dA);
  }

  /* -------- lateral centering (low-passed) -------- */
  {
    float a = dt / (centerTauS + dt);
    if (s->cornerMode) {
      s->lpLat = rL - rR;
      s->lpFront = frontBias;
    } else {
      float latIn = psiValid ? ((rL - rR) * cosf(psiRad)) : (rL - rR);
      s->lpLat += a * (latIn - s->lpLat);
      s->lpFront += a * (frontBias - s->lpFront);
    }
  }
  float yCenter = clampf(kCenter * s->lpLat + kCenterFront * s->lpFront, -yCenterMax, yCenterMax);

  /* -------- reference -------- */
  float vx = 0.0f, vy = 0.0f;
  if (s->cornerMode) {
    float wzDegS;
    if (fanOK) {
      float openMag = fabsf(frontBias);
      vy = (float)s->turnDir * fminf(vyCreep + kOpenVy * openMag, vyCreepMax);
      wzDegS = (float)s->turnDir * fminf(wzTurnSlowDegS + kOpenWzDegS * openMag, wzTurnMaxDegS);
      if (rF > (dmin + forwardProbeMargin)) vx = fminf(vProbe, kForward * fmaxf(frontOpen - dmin, 0.0f));
    } else {
      vy = (float)s->turnDir * vyCreep;
      wzDegS = (float)s->turnDir * wzTurnSlowDegS;
      if (rF > (dmin + forwardProbeMargin)) vx = fminf(vProbe, kForward * fmaxf(rF - dmin, 0.0f));
    }
    s->desiredYawDeg = yawToward(s->desiredYawDeg, s->turnTargetDeg, fabsf(wzDegS) * dt);
  } else if (s->wallMode) {
    float sC = clampf(rF - dSafeFront, 0.0f, sMax);
    float psi = atan2f(yCenter, fmaxf(sC, 1e-6f));
    float vmag = clampf(kCarrot * sC, 0.0f, vCruise);
    vx = vmag * cosf(psi);
    vy = vmag * sinf(psi);
    if (rF < slowdownFront) vx = fminf(vx, vSlow);
    s->desiredYawDeg = wrapDeg180(s->yawLockRefDeg + clampf(psi * RAD2DEG, -20.0f, 20.0f));
  } else {
    vx = fminf(vCruise, kForward * fmaxf(rF - dmin, 0.0f));
    vy = yCenter;
    if (s->yawLocked) s->desiredYawDeg = s->yawLockRefDeg;
  }
  vx *= gateTtc;
  vx = clampf(vx, vxLb, vxUb);
  vy = clampf(vy, vyLb, vyUb);
  if (sqrtf(vx * vx + vy * vy) < 0.01f) {
    if (s->stuckCount < 50) s->stuckCount++;
  }

  /* -------- environment check outcome -------- */
  if (s->switchBlocked) {
    if (s->blockT0 < 0.0f) s->blockT0 = t;
    if ((t - s->blockT0) >= envCheckS) s->landRequest = true;
    vx = 0.0f; vy = 0.0f;
  } else {
    s->blockT0 = -1.0f;
  }
  s->envState = s->landRequest ? 3 : (s->switchBlocked ? 2 : (confinedNow ? 0 : 1));

  /* -------- hard reflex clamp -------- */
  float dminEff;
  if (enableReflexSafety) {
    float vNow = sqrtf(s->lastVx * s->lastVx + s->lastVy * s->lastVy);
    float stale = 0.0f;
    const int xyCh[6] = {B_FL, B_C, B_FR, B_B, B_L, B_R};
    for (int i = 0; i < 6; i++) {
      if (present[xyCh[i]]) stale = fmaxf(stale, t - s->freshT[xyCh[i]]);
    }
    float ttcMargin = enableMemoryTtc ? (kTtcMargin * (1.0f - gateTtc) * vNow * ttcStopS) : 0.0f;
    dminEff = dmin + (vNow * vNow) / (2.0f * aMaxSafety) + vNow * fminf(stale, staleCapS) + ttcMargin;
  } else {
    dminEff = dmin;
  }

  float vxBody = clampf(vx, -kSafe * fmaxf(rB - dminEff, 0.0f), kSafe * fmaxf(rF - dminEff, 0.0f));
  float vyBody = clampf(vy, -kSafe * fmaxf(rR - dminEff, 0.0f), kSafe * fmaxf(rL - dminEff, 0.0f));
  if (enableReflexSafety) boxSpeedLimit(&vxBody, &vyBody, rF, rB, rL, rR, dminEff, kSafe);
  if (enFanGuard && fanOK) {
    float dFan = dminEff - dmin + dMinFan;
    dirGuard(&vxBody, &vyBody, FAN_COS, +FAN_SIN, rFL, dFan, kSafe);
    dirGuard(&vxBody, &vyBody, FAN_COS, -FAN_SIN, rFR, dFan, kSafe);
  }

  s->lastVx = vxBody;
  s->lastVy = vyBody;
  o->vxBody = vxBody;
  o->vyBody = vyBody;
  o->yawDeg = s->desiredYawDeg;
}

/* ========================= Main ========================= */
void appMain(void)
{
  static setpoint_t setpoint;
  static WelrState welr;

  /* appMain() is entered right after systemWaitStart() (app_handler.c). */
  const uint32_t sysStartTick = xTaskGetTickCount();
  bool autoStartDone = false;
  vTaskDelay(M2T(100));

  logVarId_t idX = logGetVarId("stateEstimate", "x");
  logVarId_t idY = logGetVarId("stateEstimate", "y");
  logVarId_t idZ = logGetVarId("stateEstimate", "z");
  logVarId_t idYaw = logGetVarId("stabilizer", "yaw");
  logVarId_t idRoll = logGetVarId("stabilizer", "roll");
  logVarId_t idPitch = logGetVarId("stabilizer", "pitch");
  logVarId_t idIsTumbled = logGetVarId("sys", "isTumbled");
  logVarId_t idZrange = logGetVarId("range", "zrange");
  bool zrPresent = LOG_VARID_IS_VALID(idZrange);

  static const char *beamName[NB] = { SENSOR_FL, SENSOR_C, SENSOR_FR, SENSOR_L, SENSOR_R, SENSOR_B, SENSOR_U };
  logVarId_t idBeam[NB];
  bool beamPresent[NB];
  int physIdx[NB];
  for (int i = 0; i < NB; i++) {
    idBeam[i] = logGetVarId("vl53l8cx", beamName[i]);
    beamPresent[i] = LOG_VARID_IS_VALID(idBeam[i]);
    if (!beamPresent[i]) DEBUG_PRINT("WARNING: vl53l8cx.%s not found\n", beamName[i]);
    int v = 0;
    const char *c = beamName[i] + 1;
    while (*c >= '0' && *c <= '9') { v = v * 10 + (*c - '0'); c++; }
    physIdx[i] = (v < 9) ? v : -1;
  }
  for (int i = 0; i < 9; i++) rngCodeLog[i] = RNG_INV_CODE;

  paramVarId_t idPositioningDeck = paramGetVarId("deck", "bcFlow2");
  idUsdLogging = paramGetVarId("usd", "logging");
  paramVarId_t idEstimator = paramGetVarId("stabilizer", "estimator");
  paramVarId_t idKalmanReset = paramGetVarId("kalman", "resetEstimation");
  paramVarId_t idFlowDisable = paramGetVarId("motion", "disable");
  uint32_t estResetTick = 0;

  uint32_t stateStartTick = xTaskGetTickCount();
  uint32_t deckSeenTick = 0;
  bool deckSeenStarted = false;
  uint32_t waitPrintTick = 0;
  uint32_t logRotStartTick = 0;
  uint32_t logRotOffTick = 0;
  uint32_t deckLostTick = 0;
  uint32_t zrBadTick = 0;
  uint32_t tiltSinceTick = 0;

  Debounce startDb = {false, 0};
  bool startTriggerFired = false;
  Debounce overrideUpDb = {false, 0};
  Debounce overrideBackDb = {false, 0};
  Debounce overrideRightDb = {false, 0};

  uint32_t exitSeenTick = 0;
  bool exitSeenStarted = false;
  uint32_t stuckSeenTick = 0;
  bool stuckSeenStarted = false;
  uint32_t ceilStuckTick = 0;
  uint32_t zMaxTick = 0;
  uint32_t groundTick = 0;
  uint16_t oorTicks[NB] = {0};

  float takeoffX = 0.0f, takeoffY = 0.0f;
  float startYawDeg = 0.0f;
  float h0 = 0.0f;            /* h at the start of the rise */
  float zOff = 0.0f;          /* (L-3) estZ - h, low-passed */
  float lastH = 0.0f;         /* last valid h */
  float landX = 0.0f, landY = 0.0f, landYawDeg = 0.0f;
  float advanceStartX = 0.0f, advanceStartY = 0.0f;
  uint32_t rampStartTick = 0;

  DEBUG_PRINT("Set estimator to Kalman\n");
  paramSetInt(idEstimator, 2);
  /* (V3-2) the flow deck is the only EKF input: make sure it is fused */
  if (PARAM_VARID_IS_VALID(idFlowDisable)) {
    paramSetInt(idFlowDisable, 0);
  } else {
    DEBUG_PRINT("WARNING: motion.disable not found (no flow deck driver?)\n");
  }
  DEBUG_PRINT("SAMP-3D tunnel ver3 started: flow deck EKF only, horizontal only, 64-zone mean, zrange %.2f m, ADVANCE %.0f s\n",
              (double)cruiseHeight, (double)advanceS);

  bool extPrevArmed = false;
  bool extPrevFlying = false;
  bool idleReleased = false;

#define GO_LAND(why) do { landX = estX; landY = estY; landYawDeg = yawDeg; landWhyLog = (why); \
                          appState = APP_LAND; stateStartTick = xTaskGetTickCount(); } while (0)

  while (1) {
    vTaskDelay(M2T(loopDt_ms));
    uint32_t now = xTaskGetTickCount();

    uint8_t positioningInit = paramGetUint(idPositioningDeck);
    bool armed = supervisorIsArmed();
    float estX = logGetFloat(idX);
    float estY = logGetFloat(idY);
    float estZ = logGetFloat(idZ);
    float yawDeg = logGetFloat(idYaw);
    float rollDeg = logGetFloat(idRoll);
    float pitchDeg = logGetFloat(idPitch);
    uint8_t isTumbled = logGetUint(idIsTumbled);

    /* -------- (L-3) height above the floor from the flow deck -------- */
    float zrMmRaw = zrPresent ? (float)logGetUint(idZrange) : 0.0f;
    bool hOk = (zrMmRaw > 10.0f) && (zrMmRaw < 4000.0f);
    float hM = 0.001f * zrMmRaw;
    if (zrTiltComp) hM *= cosf(rollDeg * DEG2RAD) * cosf(pitchDeg * DEG2RAD);
    if (hOk) {
      lastH = hM;
      float a = loopDt_s / (zOffTauS + loopDt_s);
      zOff += a * ((estZ - hM) - zOff);
    }
    hLog = hOk ? hM : -1.0f;
    zOffLog = zOff;

    /* -------- ranges: the 64-zone mean (L-2) -------- */
    float beamMm[NB];
    for (int i = 0; i < NB; i++) {
      beamMm[i] = readMm(idBeam[i], beamPresent[i]);
      if ((beamMm[i] > 0.0f) && (beamMm[i] < 1.0f)) beamMm[i] = -1.0f;   /* not a measurement */
      if (physIdx[i] >= 0) rngCodeLog[physIdx[i]] = beamPresent[i] ? rangeCode(beamMm[i]) : RNG_INV_CODE;
    }
    float flMm = beamMm[B_FL], cMm = beamMm[B_C], frMm = beamMm[B_FR];
    float lMm = beamMm[B_L], rMm = beamMm[B_R], bMm = beamMm[B_B], upMm = beamMm[B_U];
    upLog = (upMm > 0.0f) ? 0.001f * upMm : -1.0f;

    float beamM[NB];
    bool beamValid[NB];
    for (int i = 0; i < NB; i++) {
      bool horiz = (i != B_U);
      if (beamMm[i] == 0.0f) { if (oorTicks[i] < 60000) oorTicks[i]++; } else { oorTicks[i] = 0; }
      bool oorOpen = horiz && beamPresent[i] && (oorOpenS > 0.0f) && ((float)oorTicks[i] * loopDt_s >= oorOpenS);
      beamM[i] = oorOpen ? oorOpenM : mmToMOrInf(beamMm[i], R_INF);
      beamValid[i] = (beamMm[i] > 0.0f) || oorOpen;
    }

    isTumbledLog = isTumbled;
    flowOkLog = positioningInit;
    armedLog = armed ? 1 : 0;
    fsmStateLog = (uint8_t)appState;
    usdSaveTick(now);
    usdLoggingActiveLog = usdIsLogging() ? 1 : 0;
    startYawLog = startYawDeg;

    static uint8_t poseCnt = 0;
    if (++poseCnt >= ((poseDiv > 0) ? poseDiv : 1)) {
      poseCnt = 0;
      eventTrigger(&eventTrigger_pose);
    }

    /* -------- uSD log rotation (off by default, see logRotS) -------- */
    if ((usdSaveLog == USD_LOGGING) && (logRotS > 0.0f)) {
      if (logRotOffTick != 0) {
        if ((now - logRotOffTick) >= M2T(logRotGapMs)) {
          paramSetInt(idUsdLogging, 1);
          logRotOffTick = 0;
          logRotStartTick = now;
        }
      } else if ((now - logRotStartTick) >= M2T((uint32_t)(logRotS * 1000.0f))) {
        paramSetInt(idUsdLogging, 0);
        logRotOffTick = now;
      }
    }

    bool inFlightState =
        (appState == APP_ARMING) || (appState == APP_ARM_SOFTSTART) || (appState == APP_TAKEOFF_RISE) ||
        (appState == APP_DESCEND) || (appState == APP_HOVER) || (appState == APP_ADVANCE_INIT) ||
        (appState == APP_ADVANCE) || (appState == APP_LAND);
    /* states in the air (after the soft-start began) */
    bool airborne =
        (appState == APP_ARM_SOFTSTART) || (appState == APP_TAKEOFF_RISE) || (appState == APP_DESCEND) ||
        (appState == APP_HOVER) || (appState == APP_ADVANCE_INIT) || (appState == APP_ADVANCE);

    /* flow deck presence debounce */
    if (positioningInit) deckLostTick = 0;
    else if (deckLostTick == 0) deckLostTick = now;
    bool deckLostConfirmed = (deckLostTick != 0) && ((now - deckLostTick) > M2T(deckLostMs));

    /* -------- override: instant motor cutoff -------- */
    bool overrideUpRaw    = (upMm > 0.0f) && (upMm < (float)overrideTriggerMm);
    bool overrideBackRaw  = (bMm  > 0.0f) && (bMm  < (float)overrideTriggerMm);
    bool overrideRightRaw = (rMm  > 0.0f) && (rMm  < (float)overrideTriggerMm);
    if (!inFlightState) {
      overrideUpDb = (Debounce){false, 0};
      overrideBackDb = (Debounce){false, 0};
      overrideRightDb = (Debounce){false, 0};
    }
    overrideUpRaw    = debounceTick(&overrideUpDb,    overrideUpRaw,    now, debounceMs);
    overrideBackRaw  = debounceTick(&overrideBackDb,  overrideBackRaw,  now, debounceMs);
    overrideRightRaw = debounceTick(&overrideRightDb, overrideRightRaw, now, debounceMs);

    bool tiltNow = (fabsf(rollDeg) > tiltCutDeg) || (fabsf(pitchDeg) > tiltCutDeg);
    if (!tiltNow) tiltSinceTick = 0;
    else if (tiltSinceTick == 0) tiltSinceTick = now;
    bool tiltTumble = (tiltSinceTick != 0) && ((now - tiltSinceTick) > M2T(tiltCutMs));

    bool overrideCombo = inFlightState && overrideUpRaw && (overrideBackRaw || overrideRightRaw);
    /* (V3-3) the supervisor stopped the motors in the air (its own tumble
     * check, an emergency stop, ...): a crash for the log */
    bool supervisorStop = (airborne || (appState == APP_LAND)) &&
                          (!armed || supervisorIsLocked() || supervisorIsCrashed());
    if (overrideCombo || supervisorStop || (inFlightState && (isTumbled || tiltTumble))) {
      if (overrideCombo) {
        DEBUG_PRINT("Override: up+back or up+right -> MOTOR CUTOFF\n");
        landGestureLog = 1;
        crashWhyLog = CW_OVERRIDE;
      } else if (supervisorStop && !(isTumbled || tiltTumble)) {
        DEBUG_PRINT("Supervisor stopped the motors in flight -> CRASH\n");
        crashWhyLog = CW_SUPERVISOR;
      } else {
        DEBUG_PRINT("CRASH detected -> MOTOR CUTOFF\n");
        crashWhyLog = CW_TUMBLE;
      }
      usdRequestSave(now, usdCrashTailMs, USDW_CRASH);
      startMission = 0;
      stopSetpoint(&setpoint);
      commanderSetSetpoint(&setpoint, 3);
      supervisorRequestArming(false);
      appState = APP_IDLE;
      stateStartTick = now;
      continue;
    }

    /* -------- in-air guards -> LAND -------- */
    if (airborne) {
      if (!startMission) {
        DEBUG_PRINT("Stop requested -> LAND\n");
        GO_LAND(LW_STOP);
      } else if (deckLostConfirmed) {
        DEBUG_PRINT("Flow deck lost -> LAND\n");
        GO_LAND(LW_DECKLOST);
      }
    }
    if (airborne && (appState != APP_LAND)) {
      /* height ceiling from the down ToF (transparent ceiling, ver2 V2-4) */
      if ((zMaxM > 0.0f) && hOk && (hM > zMaxM)) {
        if (zMaxTick == 0) zMaxTick = now;
        if ((now - zMaxTick) > M2T((uint32_t)(zMaxS * 1000.0f))) {
          DEBUG_PRINT("Too high (h %.2f m > %.2f m) -> LAND\n", (double)hM, (double)zMaxM);
          zMaxTick = 0;
          zMaxHitLog = 1;
          GO_LAND(LW_ZMAX);
        }
      } else if (hOk) {
        zMaxTick = 0;
      }
    } else {
      zMaxTick = 0;
    }
    /* zrange lost: the height reference is gone (not on the ground: the
     * soft-start begins with the flow deck too close to measure) */
    if (airborne && (appState != APP_LAND) && (appState != APP_ARM_SOFTSTART) && (appState != APP_TAKEOFF_RISE)) {
      if (hOk) zrBadTick = 0;
      else if (zrBadTick == 0) zrBadTick = now;
      if ((zrBadTick != 0) && ((now - zrBadTick) > M2T((uint32_t)(zrLostS * 1000.0f)))) {
        DEBUG_PRINT("zrange lost -> LAND\n");
        zrBadTick = 0;
        GO_LAND(LW_ZRLOST);
      }
    } else {
      zrBadTick = 0;
    }
    /* -------- flight phase for the logs -------- */
    {
      static bool prevCorner = false;
      switch (appState) {
        case APP_IDLE: case APP_WAIT_FOR_DECK: case APP_PREARM: case APP_ARMING:
          phaseLog = PH_GROUND; break;
        case APP_ADVANCE:
          phaseLog = welr.cornerMode ? PH_CORNER : (welr.wallMode ? PH_WALL : PH_STRAIGHT); break;
        case APP_LAND:
          phaseLog = PH_LAND; break;
        default:
          phaseLog = PH_TAKEOFF; break;
      }
      bool inAdvance = (appState == APP_ADVANCE);
      if (appState == APP_ARMING) cornerCntLog = 0;
      if (inAdvance && welr.cornerMode && !prevCorner && cornerCntLog < 0xFFFF) cornerCntLog++;
      prevCorner = inAdvance && welr.cornerMode;
      inStraightLog = (inAdvance && welr.inStraightH) ? 1 : 0;
      turnDirLog = (inAdvance && welr.cornerMode) ? welr.turnDir : 0;
    }

    /* (V3-4) flights from cfclient: edges of armed / flying */
    bool extFlying = supervisorIsFlying();
    bool extArmEdge = armed && !extPrevArmed;
    bool extFlyEdge = extFlying && !extPrevFlying;
    extPrevArmed = armed;
    extPrevFlying = extFlying;
    if (appState != APP_IDLE) idleReleased = false;

    switch (appState) {
      case APP_IDLE: {
        if (!idleReleased) {
          /* (V3-4) stop once, then hand the commander back to cfclient
           * (a priority-3 setpoint never times out) */
          stopSetpoint(&setpoint);
          commanderSetSetpoint(&setpoint, 3);
          commanderRelaxPriority();
          idleReleased = true;
        }
        deckSeenStarted = false;
        advanceDistLog = 0.0f;
        exitDetectedLog = 0;
        zMaxHitLog = 0;
        exitArmedLog = 0;
        landGestureLog = 0;
        advTLog = 0.0f;
        if (extFlightLog == EXT_NONE) {
          usdRequestSave(now, 0, USDW_ABORT);   /* no-op if a landing / crash save is pending */
          bool saveBusy = usdStopPending || (usdSaveLog == USD_CLOSING);
          if (extLog && !saveBusy && (extArmEdge || extFlyEdge)) {
            DEBUG_PRINT("Flight from cfclient -> start uSD log\n");
            crashWhyLog = CW_NONE;
            landWhyLog = LW_NONE;
            usdStart(now);
            logRotStartTick = now;
            logRotOffTick = 0;
            extFlightLog = extFlying ? EXT_FLYING : EXT_ARMED;
          }
        } else {
          /* (V3-4) cfclient flight in progress: watch for its end */
          if (extFlying) extFlightLog = EXT_FLYING;
          bool extTumble = isTumbled || tiltTumble;
          bool extSupStop = supervisorIsLocked() || supervisorIsCrashed();
          bool inAir = hOk && (hM > extAirM);
          if (extTumble || extSupStop || (!armed && inAir)) {
            crashWhyLog = extTumble ? CW_TUMBLE : CW_SUPERVISOR;
            DEBUG_PRINT("cfclient flight: CRASH (%s)\n", extTumble ? "tumble" : "motors stopped in the air");
            usdRequestSave(now, usdCrashTailMs, USDW_CRASH);
            extFlightLog = EXT_NONE;
          } else if (!armed || ((extFlightLog == EXT_FLYING) && !extFlying)) {
            DEBUG_PRINT("cfclient flight: landed (%s)\n", armed ? "motors idle" : "disarmed");
            usdRequestSave(now, usdLandTailMs, USDW_LAND);
            extFlightLog = EXT_NONE;
          }
        }

        bool handNear = handEn && (upMm > 0.0f) && (upMm < (float)handTriggerMm);
        handNear = debounceTick(&startDb, handNear, now, debounceMs);
        handNearLog = handNear ? 1 : 0;
        if (handNear && !startTriggerFired) {
          DEBUG_PRINT("Hand trigger -> starting mission\n");
          startMission = 1;
          startTriggerFired = true;
        } else if (!handNear) {
          startTriggerFired = false;
        }
        if (autoStart && !autoStartDone && ((now - sysStartTick) >= M2T((uint32_t)(autoStartS * 1000.0f)))) {
          DEBUG_PRINT("Auto start (%.1f s after system start)\n", (double)autoStartS);
          autoStartDone = true;
          autoStartedLog = 1;
          startMission = 1;
        }
        if (startMission && (armed || extFlying || (extFlightLog != EXT_NONE))) {
          /* (V3-4) never take over a flight from cfclient */
          DEBUG_PRINT("Start ignored: armed / flying from cfclient\n");
          startMission = 0;
        }
        if (startMission) {
          DEBUG_PRINT("Trigger received\n");
          landWhyLog = LW_NONE;
          appState = APP_WAIT_FOR_DECK;
          stateStartTick = now;
          waitPrintTick = now;
        }
        break;
      }

      case APP_WAIT_FOR_DECK: {
        stopSetpoint(&setpoint);
        commanderSetSetpoint(&setpoint, 3);
        if (!startMission) { appState = APP_IDLE; break; }

        /* flow deck stable for deckStableMs */
        if (positioningInit) {
          if (!deckSeenStarted) { deckSeenStarted = true; deckSeenTick = now; }
          if ((now - deckSeenTick) > M2T(deckStableMs)) {
            DEBUG_PRINT("Flow deck ready -> PREARM\n");
            appState = APP_PREARM;
            stateStartTick = now;
          }
        } else {
          deckSeenStarted = false;
          if ((now - waitPrintTick) > M2T(2000)) {
            waitPrintTick = now;
            DEBUG_PRINT("Waiting for the flow deck (deck.bcFlow2 = %d)\n", (int)positioningInit);
          }
        }
        break;
      }

      case APP_PREARM: {
        stopSetpoint(&setpoint);
        commanderSetSetpoint(&setpoint, 3);
        if (!startMission) { appState = APP_IDLE; break; }
        if (!positioningInit) {
          DEBUG_PRINT("Flow deck lost in PREARM\n");
          stateStartTick = now;
          appState = APP_WAIT_FOR_DECK;
          break;
        }
        if ((now - stateStartTick) > M2T(prearmMs)) {
          DEBUG_PRINT("PREARM done -> ARMING (Kalman reset)\n");
          if (PARAM_VARID_IS_VALID(idKalmanReset)) paramSetInt(idKalmanReset, 1);
          estResetTick = now;
          appState = APP_ARMING;
          stateStartTick = now;
        }
        break;
      }

      case APP_ARMING: {
        stopSetpoint(&setpoint);
        commanderSetSetpoint(&setpoint, 3);
        if (!startMission) { appState = APP_IDLE; break; }
        if (!positioningInit) {
          DEBUG_PRINT("Deck lost during ARMING\n");
          appState = APP_WAIT_FOR_DECK;
          break;
        }

        /* let the estimator settle for estResetWaitMs after the reset */
        bool estSettled = (now - estResetTick) >= M2T(estResetWaitMs);
        if (armed && estSettled) {
          takeoffX = estX;
          takeoffY = estY;
          startYawDeg = yawDeg;          /* (L-4) yaw at takeoff (~0 after the Kalman reset) */
          cardinalBaseDeg = startYawDeg;
          zOff = estZ - (hOk ? hM : 0.0f);
          if (!usdIsLogging()) {
            usdStart(now);
            logRotStartTick = now;
            logRotOffTick = 0;
          }
          crashWhyLog = CW_NONE;
          DEBUG_PRINT("Armed at (%.2f, %.2f), yaw %.1f deg -> SOFTSTART\n",
                      (double)takeoffX, (double)takeoffY, (double)startYawDeg);
          appState = APP_ARM_SOFTSTART;
          stateStartTick = now;
          break;
        }
        if ((now - stateStartTick) > M2T(armingTimeoutMs + estResetWaitMs)) {
          DEBUG_PRINT("Arming timed out -> IDLE\n");
          supervisorRequestArming(false);
          startMission = 0;
          appState = APP_IDLE;
          stateStartTick = now;
          break;
        }
        supervisorRequestArming(true);
        break;
      }

      case APP_ARM_SOFTSTART: {
        float tt = (float)(now - stateStartTick) / (float)configTICK_RATE_HZ;
        float softStartS = softStartMs / 1000.0f;
        if (softStartS > 0.0f) {
          float vzRef = smoothstep(tt / softStartS) * softStartVz;
          setXYHoldZVelSetpoint(&setpoint, takeoffX, takeoffY, vzRef, startYawDeg);
          commanderSetSetpoint(&setpoint, 3);
        }
        hRefLog = hOk ? hM : 0.0f;
        if (tt >= softStartS) {
          h0 = hOk ? hM : 0.0f;
          DEBUG_PRINT("Soft-start complete (h %.3f m) -> TAKEOFF\n", (double)h0);
          appState = APP_TAKEOFF_RISE;
          stateStartTick = now;
        }
        break;
      }

      case APP_TAKEOFF_RISE: {
        /* ramped absolute z (ver1/ver2 mechanic), referenced to h (L-3) */
        float tt = (float)(now - stateStartTick) / (float)configTICK_RATE_HZ;
        float hRef = h0 + smoothstep(tt / takeoffTime_s) * (riseHeight - h0);
        hRefLog = hRef;
        setAbsSetpoint(&setpoint, takeoffX, takeoffY, zOff + hRef, startYawDeg);
        commanderSetSetpoint(&setpoint, 3);
        if (tt >= takeoffTime_s) {
          DEBUG_PRINT("Rise complete -> DESCEND\n");
          appState = APP_DESCEND;
          stateStartTick = now;
        }
        break;
      }

      case APP_DESCEND: {
        float tt = (float)(now - stateStartTick) / (float)configTICK_RATE_HZ;
        float a = smoothstep(tt / descendS);
        float hRef = riseHeight + a * (cruiseHeight - riseHeight);
        hRefLog = hRef;
        setAbsSetpoint(&setpoint, takeoffX, takeoffY, zOff + hRef, startYawDeg);
        commanderSetSetpoint(&setpoint, 3);
        if (a >= 1.0f) {
          DEBUG_PRINT("Descend complete -> HOVER (%.1f s)\n", (double)hoverS);
          appState = APP_HOVER;
          stateStartTick = now;
        }
        break;
      }

      case APP_HOVER: {
        hRefLog = cruiseHeight;
        setAbsSetpoint(&setpoint, takeoffX, takeoffY, zOff + cruiseHeight, startYawDeg);
        commanderSetSetpoint(&setpoint, 3);
        float hovT = (float)(now - stateStartTick) / (float)configTICK_RATE_HZ;
        if (hovT >= fmaxf(hoverS - advanceInitS, 0.0f)) {
          DEBUG_PRINT("Hover done -> ADVANCE_INIT\n");
          welrStateReset(&welr, startYawDeg, beamM, estX, estY);
          appState = APP_ADVANCE_INIT;
          stateStartTick = now;
        }
        break;
      }

      case APP_ADVANCE_INIT: {
        hRefLog = cruiseHeight;
        setAdvanceSetpoint(&setpoint, 0.0f, 0.0f, zOff + cruiseHeight, startYawDeg);
        commanderSetSetpoint(&setpoint, 3);
        {
          bool enableReflexSafety = (ablationCfg == 2) || (ablationCfg == 3);
          bool enableMemoryTtc    = (ablationCfg == 1) || (ablationCfg == 3);
          WelrOut wo;   /* priming only, commands unused */
          welrTick(&welr, loopDt_s, estX, estY, yawDeg, beamM, beamValid, beamPresent, hM, hOk,
                   enableReflexSafety, enableMemoryTtc, &wo);
          wallModeLog = welr.wallMode ? 1 : 0;
          cornerModeLog = welr.cornerMode ? 1 : 0;
        }
        float initT = (float)(now - stateStartTick) / (float)configTICK_RATE_HZ;
        if (initT >= advanceInitS) {
          DEBUG_PRINT("ADVANCE for %.0f s\n", (double)advanceS);
          exitSeenStarted = false;
          stuckSeenStarted = false;
          advanceStartX = estX;
          advanceStartY = estY;
          rampStartTick = now;
          welr.landRequest = false;
          welr.blockT0 = -1.0f;
          groundTick = 0;
          ceilStuckTick = 0;
          appState = APP_ADVANCE;
          stateStartTick = now;
        }
        break;
      }

      case APP_ADVANCE: {
        float advT = (float)(now - stateStartTick) / (float)configTICK_RATE_HZ;
        advTLog = advT;

        /* (L-5) fixed flight time */
        if (advT >= advanceS) {
          DEBUG_PRINT("ADVANCE %.0f s done -> LAND\n", (double)advanceS);
          GO_LAND(LW_TIMEUP);
          break;
        }

        bool enableReflexSafety = (ablationCfg == 2) || (ablationCfg == 3);
        bool enableMemoryTtc    = (ablationCfg == 1) || (ablationCfg == 3);
        WelrOut wo;
        welrTick(&welr, loopDt_s, estX, estY, yawDeg, beamM, beamValid, beamPresent, hM, hOk,
                 enableReflexSafety, enableMemoryTtc, &wo);

        if (welr.landRequest) {
          DEBUG_PRINT("Not a tunnel at a corner -> LAND\n");
          envCheckLog = 3;
          GO_LAND(LW_ENV);
          break;
        }

        float advRamp = smoothstep(((float)(now - rampStartTick) / (float)configTICK_RATE_HZ) / advanceRampUpS);
        float vxBody = wo.vxBody * advRamp;
        float vyBody = wo.vyBody * advRamp;

        hRefLog = cruiseHeight;
        setAdvanceSetpoint(&setpoint, vxBody, vyBody, zOff + cruiseHeight, wo.yawDeg);
        commanderSetSetpoint(&setpoint, 3);

        float distSinceAdvanceStart = sqrtf((estX - advanceStartX) * (estX - advanceStartX) +
                                            (estY - advanceStartY) * (estY - advanceStartY));
        advanceDistLog = distSinceAdvanceStart;
        closingRateLog = wo.closingRate;
        ttcLog = wo.ttc;
        frontHeldLog = wo.held;
        wallModeLog = welr.wallMode ? 1 : 0;
        cornerModeLog = welr.cornerMode ? 1 : 0;
        vxCmdLog = vxBody;
        vyCmdLog = vyBody;
        frontBiasLog = wo.frontBias;
        wallPsiLog = wo.wallPsiDeg;
        sideEvLog = welr.lastSideEv;
        envCheckLog = welr.envState;
        yawCmdLog = wo.yawDeg;
        turnTargetLog = welr.turnTargetDeg;

        /* pinned against the ceiling (s8) -> LAND */
        if ((upMm > 0.0f) && (upMm < ceilStuckM * 1000.0f)) {
          if (ceilStuckTick == 0) ceilStuckTick = now;
          if ((now - ceilStuckTick) > M2T((uint32_t)(ceilStuckS * 1000.0f))) {
            DEBUG_PRINT("Pinned to ceiling (s8=%.0f mm) -> LAND\n", (double)upMm);
            ceilStuckTick = 0;
            GO_LAND(LW_CEIL);
            break;
          }
        } else {
          ceilStuckTick = 0;
        }

        /* on the ground while navigating -> motors off */
        if (hOk && (hM < groundCutM)) {
          if (groundTick == 0) groundTick = now;
          if ((now - groundTick) > M2T((uint32_t)(groundCutS * 1000.0f))) {
            DEBUG_PRINT("On the ground in ADVANCE (h %.3f m) -> motors off\n", (double)hM);
            groundTick = 0;
            crashWhyLog = CW_GROUND;
            usdRequestSave(now, usdCrashTailMs, USDW_CRASH);
            startMission = 0;
            stopSetpoint(&setpoint);
            commanderSetSetpoint(&setpoint, 3);
            supervisorRequestArming(false);
            appState = APP_IDLE;
            stateStartTick = now;
            break;
          }
        } else {
          groundTick = 0;
        }

        /* exit detection: front AND left AND right open (raw readings) */
        bool exitDetectArmed = distSinceAdvanceStart >= exitArmDistM;
        exitArmedLog = exitDetectArmed ? 1 : 0;
        bool frontOpen = (flMm <= 0.0f || cMm <= 0.0f || frMm <= 0.0f) ||
                         (flMm > exitFrontMm && cMm > exitFrontMm && frMm > exitFrontMm);
        bool leftOpen  = (lMm <= 0.0f) || (lMm > exitSideMm);
        bool rightOpen = (rMm <= 0.0f) || (rMm > exitSideMm);
        if (exitDetectArmed && frontOpen && leftOpen && rightOpen) {
          if (!exitSeenStarted) { exitSeenStarted = true; exitSeenTick = now; }
          if ((float)(now - exitSeenTick) / (float)configTICK_RATE_HZ >= exitHoldTimeS) {
            DEBUG_PRINT("Tunnel exit detected -> LAND\n");
            exitDetectedLog = 1;
            GO_LAND(LW_EXIT);
            break;
          }
        } else {
          exitSeenStarted = false;
        }

        /* stuck -> LAND */
        if (welr.stuckCount >= (uint8_t)stuckCountEnter) {
          if (!stuckSeenStarted) { stuckSeenStarted = true; stuckSeenTick = now; }
          if ((float)(now - stuckSeenTick) / (float)configTICK_RATE_HZ >= stuckTimeoutS) {
            DEBUG_PRINT("Stuck -> LAND\n");
            GO_LAND(LW_STUCK);
            break;
          }
        } else {
          stuckSeenStarted = false;
        }
        break;
      }

      case APP_LAND: {
        float tt = (float)(now - stateStartTick) / (float)configTICK_RATE_HZ;
        /* (L-3) touchdown from h, not from estZ. zrange
         * may go invalid close to the floor: then the last valid h must have
         * been within landCutoffM + 4 cm. */
        bool touchdown = hOk ? (hM < landCutoffM) : (lastH < landCutoffM + 0.04f);
        bool stillDescending = !touchdown && (tt < landMaxTime_s);
        hRefLog = 0.0f;
        if (stillDescending) {
          setXYHoldZVelSetpoint(&setpoint, landX, landY, -landSpeed, landYawDeg);
          commanderSetSetpoint(&setpoint, 3);
        } else {
          stopSetpoint(&setpoint);
          commanderSetSetpoint(&setpoint, 3);
          supervisorRequestArming(false);
          DEBUG_PRINT("Landing complete -> IDLE\n");
          usdRequestSave(now, usdLandTailMs, USDW_LAND);
          startMission = 0;
          appState = APP_IDLE;
          stateStartTick = now;
        }
        break;
      }

      default:
        appState = APP_IDLE;
        break;
    }
  }
#undef GO_LAND
}

PARAM_GROUP_START(samp3d)
PARAM_ADD(PARAM_UINT8, start, &startMission)
PARAM_ADD(PARAM_UINT8, autoStart, &autoStart)
PARAM_ADD(PARAM_FLOAT, autoStartS, &autoStartS)
PARAM_ADD(PARAM_FLOAT, softStartMs, &softStartMs)
PARAM_ADD(PARAM_FLOAT, softStartVz, &softStartVz)
PARAM_ADD(PARAM_FLOAT, riseH, &riseHeight)
PARAM_ADD(PARAM_FLOAT, cruiseH, &cruiseHeight)
PARAM_ADD(PARAM_FLOAT, descendS, &descendS)
PARAM_ADD(PARAM_FLOAT, hoverS, &hoverS)
PARAM_ADD(PARAM_FLOAT, advanceInitS, &advanceInitS)
PARAM_ADD(PARAM_FLOAT, advanceS, &advanceS)
PARAM_ADD(PARAM_UINT16, estResetMs, &estResetWaitMs)
PARAM_ADD(PARAM_FLOAT, logRotS, &logRotS)
PARAM_ADD(PARAM_UINT16, logRotGapMs, &logRotGapMs)
PARAM_ADD(PARAM_UINT8, poseDiv, &poseDiv)
PARAM_ADD(PARAM_UINT16, usdLandTailMs, &usdLandTailMs)
PARAM_ADD(PARAM_UINT16, usdCrashTailMs, &usdCrashTailMs)
PARAM_ADD(PARAM_UINT16, usdSaveToMs, &usdSaveToMs)
PARAM_ADD(PARAM_UINT8, extLog, &extLog)
PARAM_ADD(PARAM_FLOAT, extAirM, &extAirM)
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
PARAM_ADD(PARAM_FLOAT, yCenterMax, &yCenterMax)
PARAM_ADD(PARAM_UINT8, enWallYaw, &enWallYaw)
PARAM_ADD(PARAM_FLOAT, wallFanMax, &wallFanMax)
PARAM_ADD(PARAM_FLOAT, fanAlphaDeg, &fanAlphaDeg)
PARAM_ADD(PARAM_FLOAT, wallYawAgree, &wallYawAgreeDeg)
PARAM_ADD(PARAM_FLOAT, wallYawMax, &wallYawMaxDeg)
PARAM_ADD(PARAM_FLOAT, wallYawTauS, &wallYawTauS)
PARAM_ADD(PARAM_FLOAT, cornerEnter, &cornerEnter)
PARAM_ADD(PARAM_FLOAT, cornerExit, &cornerExit)
PARAM_ADD(PARAM_FLOAT, wzTurnSlowDegS, &wzTurnSlowDegS)
PARAM_ADD(PARAM_FLOAT, kOpenVy, &kOpenVy)
PARAM_ADD(PARAM_FLOAT, vyCreepMax, &vyCreepMax)
PARAM_ADD(PARAM_FLOAT, kOpenWzDegS, &kOpenWzDegS)
PARAM_ADD(PARAM_FLOAT, wzTurnMaxDegS, &wzTurnMaxDegS)
PARAM_ADD(PARAM_FLOAT, cornerYawTol, &cornerYawTolDeg)
PARAM_ADD(PARAM_FLOAT, cornerDwellS, &cornerDwellS)
PARAM_ADD(PARAM_UINT8, frontAgg, &frontAgg)
PARAM_ADD(PARAM_UINT8, enFanGuard, &enFanGuard)
PARAM_ADD(PARAM_UINT8, enSideMem, &enSideMemory)
PARAM_ADD(PARAM_FLOAT, dMinFan, &dMinFan)
PARAM_ADD(PARAM_FLOAT, sideEvEps, &sideEvEps)
PARAM_ADD(PARAM_FLOAT, kSideYaw, &kSideYaw)
PARAM_ADD(PARAM_FLOAT, exitFrontMm, &exitFrontMm)
PARAM_ADD(PARAM_FLOAT, exitSideMm, &exitSideMm)
PARAM_ADD(PARAM_FLOAT, exitHoldS, &exitHoldTimeS)
PARAM_ADD(PARAM_FLOAT, exitArmDistM, &exitArmDistM)
PARAM_ADD(PARAM_FLOAT, stuckTimeoutS, &stuckTimeoutS)
PARAM_ADD(PARAM_UINT8, envCheckEn, &envCheckEn)
PARAM_ADD(PARAM_FLOAT, confineM, &confineM)
PARAM_ADD(PARAM_UINT8, confineMin, &confineMin)
PARAM_ADD(PARAM_FLOAT, envCheckS, &envCheckS)
PARAM_ADD(PARAM_FLOAT, ceilStuckM, &ceilStuckM)
PARAM_ADD(PARAM_FLOAT, ceilStuckS, &ceilStuckS)
PARAM_ADD(PARAM_FLOAT, zMaxM, &zMaxM)
PARAM_ADD(PARAM_FLOAT, zMaxS, &zMaxS)
PARAM_ADD(PARAM_FLOAT, groundCutM, &groundCutM)
PARAM_ADD(PARAM_FLOAT, groundCutS, &groundCutS)
PARAM_ADD(PARAM_FLOAT, oorOpenS, &oorOpenS)
PARAM_ADD(PARAM_FLOAT, oorOpenM, &oorOpenM)
PARAM_ADD(PARAM_FLOAT, tiltCutDeg, &tiltCutDeg)
PARAM_ADD(PARAM_UINT16, tiltCutMs, &tiltCutMs)
PARAM_ADD(PARAM_UINT16, deckLostMs, &deckLostMs)
PARAM_ADD(PARAM_UINT8, handEn, &handEn)
PARAM_ADD(PARAM_UINT16, handMm, &handTriggerMm)
PARAM_ADD(PARAM_UINT16, overrideMm, &overrideTriggerMm)
PARAM_ADD(PARAM_UINT16, debounceMs, &debounceMs)
PARAM_ADD(PARAM_FLOAT, landSpeed, &landSpeed)
PARAM_ADD(PARAM_FLOAT, landCutoffM, &landCutoffM)
PARAM_GROUP_STOP(samp3d)

/* (L-3) height (group name kept from the Lighthouse version for the log tools) */
PARAM_GROUP_START(samp3dLh)
PARAM_ADD(PARAM_UINT8, zrTiltComp, &zrTiltComp)
PARAM_ADD(PARAM_FLOAT, zOffTauS, &zOffTauS)
PARAM_ADD(PARAM_FLOAT, zrLostS, &zrLostS)
PARAM_GROUP_STOP(samp3dLh)

LOG_GROUP_START(samp3d)
LOG_ADD(LOG_UINT8, state, &fsmStateLog)
LOG_ADD(LOG_UINT8, phase, &phaseLog)
LOG_ADD(LOG_UINT8, inStraight, &inStraightLog)
LOG_ADD(LOG_INT8, turnDir, &turnDirLog)
LOG_ADD(LOG_UINT16, cornerCnt, &cornerCntLog)
LOG_ADD(LOG_UINT8, autoStarted, &autoStartedLog)
LOG_ADD(LOG_UINT8, isTumbled, &isTumbledLog)
LOG_ADD(LOG_UINT8, usdOn, &usdLoggingActiveLog)
LOG_ADD(LOG_UINT8, usdSave, &usdSaveLog)
LOG_ADD(LOG_UINT8, usdWhy, &usdWhyLog)
LOG_ADD(LOG_UINT32, usdBytes, &usdBytesLog)
LOG_ADD(LOG_UINT8, crashWhy, &crashWhyLog)
LOG_ADD(LOG_UINT8, extFlight, &extFlightLog)
LOG_ADD(LOG_UINT8, flowOk, &flowOkLog)
LOG_ADD(LOG_UINT8, armed, &armedLog)
LOG_ADD(LOG_UINT8, handNear, &handNearLog)
LOG_ADD(LOG_UINT8, exitDet, &exitDetectedLog)
LOG_ADD(LOG_UINT8, exitArmed, &exitArmedLog)
LOG_ADD(LOG_FLOAT, advanceDist, &advanceDistLog)
LOG_ADD(LOG_FLOAT, closingRate, &closingRateLog)
LOG_ADD(LOG_FLOAT, ttc, &ttcLog)
LOG_ADD(LOG_UINT8, frontHeld, &frontHeldLog)
LOG_ADD(LOG_UINT8, wallMode, &wallModeLog)
LOG_ADD(LOG_UINT8, cornerMode, &cornerModeLog)
LOG_ADD(LOG_FLOAT, vxCmd, &vxCmdLog)
LOG_ADD(LOG_FLOAT, vyCmd, &vyCmdLog)
LOG_ADD(LOG_FLOAT, frontBias, &frontBiasLog)
LOG_ADD(LOG_FLOAT, wallPsi, &wallPsiLog)
LOG_ADD(LOG_UINT8, landGesture, &landGestureLog)
LOG_ADD(LOG_FLOAT, sideEv, &sideEvLog)
LOG_ADD(LOG_UINT8, envCheck, &envCheckLog)
LOG_ADD(LOG_UINT8, zMaxHit, &zMaxHitLog)
LOG_ADD(LOG_FLOAT, yawCmd, &yawCmdLog)
LOG_ADD(LOG_FLOAT, turnTarget, &turnTargetLog)
LOG_ADD(LOG_FLOAT, rUp, &upLog)
LOG_GROUP_STOP(samp3d)

LOG_GROUP_START(samp3dLh)
LOG_ADD(LOG_FLOAT, h, &hLog)
LOG_ADD(LOG_FLOAT, hRef, &hRefLog)
LOG_ADD(LOG_FLOAT, zOff, &zOffLog)
LOG_ADD(LOG_FLOAT, advT, &advTLog)
LOG_ADD(LOG_FLOAT, startYaw, &startYawLog)
LOG_ADD(LOG_UINT8, landWhy, &landWhyLog)
LOG_GROUP_STOP(samp3dLh)

/* navigator input per physical sensor: mm, 14000 = no detection, -1 = invalid */
LOG_GROUP_START(samp3dRng)
LOG_ADD(LOG_INT16, s0, &rngCodeLog[0])
LOG_ADD(LOG_INT16, s1, &rngCodeLog[1])
LOG_ADD(LOG_INT16, s2, &rngCodeLog[2])
LOG_ADD(LOG_INT16, s5, &rngCodeLog[5])
LOG_ADD(LOG_INT16, s6, &rngCodeLog[6])
LOG_ADD(LOG_INT16, s7, &rngCodeLog[7])
LOG_ADD(LOG_INT16, s8, &rngCodeLog[8])
LOG_GROUP_STOP(samp3dRng)
