/**
 * VL53L8CX の平面推定結果を EKF に入力する (tof_ekf.h 参照)。
 *
 * 座標系は Bitcraze の定義 (x 前, y 左, z 上)。yaw は左回りが正。
 */
#include "tof_ekf.h"

#include <math.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "estimator.h"
#include "log.h"
#include "param.h"
#include "vl53l8cx_api.h"   /* vl53l8cxSensorSeq[] */

#include "tof_odometry.h"
#include "tof_wall_angle.h"

#define DEG2RAD ((float)M_PI / 180.0f)
#define RAD2DEG (180.0f / (float)M_PI)

/* ---------------- パラメータ (tofekf.*) ---------------- */

/** 壁距離 / yaw の観測を入れるか。アプリから切り替える。 */
static uint8_t s_wallEnable = 0;
static uint8_t s_yawEnable = 0;

/** 壁距離に使う物理センサー (ビット)。既定: 前 1, 左 5, 右 6, 後 7。
 *  斜めの 0/2 は角に掛かって隣の壁に乗り換えやすいので既定では使わない。 */
static uint16_t s_sensorMask = (1u << 1) | (1u << 5) | (1u << 6) | (1u << 7);

/** 壁距離の観測ノイズ [m]。 */
static float s_wallStdM = 0.02f;
/** イノベーション (実測 - 予測) がこれを超えたら捨てる [m]。0 で無効。 */
static float s_innovGateM = 0.15f;
/** ラッチした壁の法線方位と、今回の法線方位 (ワールド) の許容差 [deg]。
 *  これを超えたら別の壁を見ているとみなして使わない。 */
static float s_assocDeg = 20.0f;
/** ラッチに使うサンプル数 (平均をとる)。 */
static uint8_t s_latchN = 3;

/** yaw 観測の標準偏差: max(base / sqrt(nPairs), min) [deg]
 *  (usd/tof_ekf_fusion.py の YAW_MEAS_STD_BASE_DEG / _MIN_DEG と同じ)。 */
static float s_yawStdBaseDeg = 3.0f;
static float s_yawStdMinDeg = 1.0f;

/* ---------------- 内部状態 ---------------- */

typedef struct
{
    bool latched;
    uint8_t count;      /* ラッチ用に溜めたサンプル数 */
    float sumCos, sumSin, sumOffset;
    float azDeg;        /* ラッチした壁法線のワールド方位 [deg] */
    float offsetM;      /* 壁平面のオフセット n . q [m] */
} WallLatch;

static WallLatch s_latch[TOFODO_NUM_SENSORS];
static uint32_t s_prevSeq[TOFODO_NUM_SENSORS];
static bool s_wallWasEnabled = false;
static uint32_t s_lastYawSeq = 0;

static logVarId_t s_idX, s_idY, s_idYaw;
static bool s_varsOk = false;
static bool s_initialized = false;

/* ---------------- log ---------------- */
static uint16_t s_logLatchedMask = 0;
static uint32_t s_logNWall = 0;      /* EKF に送った壁距離観測の数 */
static uint32_t s_logNAssocRej = 0;  /* 法線方位が合わず捨てた数 */
static uint32_t s_logNYaw = 0;       /* EKF に送った yaw 観測の数 */
static float s_logYawErrDeg = 0.0f;  /* 最後に送った yaw 誤差 (推定 - ToF) [deg] */
static uint32_t s_lastWallMs = 0;

static float wrap180(float deg)
{
    while (deg >= 180.0f) deg -= 360.0f;
    while (deg < -180.0f) deg += 360.0f;
    return deg;
}

static void resetLatches(void)
{
    memset(s_latch, 0, sizeof(s_latch));
    s_logLatchedMask = 0;
}

void tofEkfInit(void)
{
    resetLatches();
    for (int si = 0; si < TOFODO_NUM_SENSORS; si++)
    {
        s_prevSeq[si] = vl53l8cxSensorSeq[tofOdometryGetSensorId(si)];
    }
    s_idX = logGetVarId("stateEstimate", "x");
    s_idY = logGetVarId("stateEstimate", "y");
    s_idYaw = logGetVarId("stabilizer", "yaw");
    s_varsOk = logVarIdIsValid(s_idX) && logVarIdIsValid(s_idY) && logVarIdIsValid(s_idYaw);
    s_initialized = true;
}

void tofEkfSetWallEnable(bool enable) { s_wallEnable = enable ? 1 : 0; }
bool tofEkfIsWallEnabled(void) { return s_wallEnable != 0; }

void tofEkfSetYawEnable(bool enable)
{
    s_yawEnable = enable ? 1 : 0;
    if (enable)
    {
        tofOdometrySetEnable(true);  /* yaw 増分は tof_odometry が計算する */
    }
}
bool tofEkfIsYawEnabled(void) { return s_yawEnable != 0; }

uint16_t tofEkfGetLatchedMask(void) { return s_logLatchedMask; }
uint32_t tofEkfGetLastWallMs(void) { return s_lastWallMs; }

/* ---------------- 壁距離 ---------------- */
static void updateWalls(void)
{
    /* 有効になった瞬間にラッチをやり直す (前回の飛行の壁を持ち越さない)。 */
    if (!s_wallWasEnabled)
    {
        resetLatches();
    }
    s_wallWasEnabled = true;

    tofWallAngle_t res;
    tofWallAngleGet(&res);   /* 平滑化前でもセンサー別の平面は使える */

    const float X = logGetFloat(s_idX);
    const float Y = logGetFloat(s_idY);
    const float yawDeg = logGetFloat(s_idYaw);
    if (!isfinite(X) || !isfinite(Y) || !isfinite(yawDeg))
    {
        return;
    }

    for (int si = 0; si < TOFODO_NUM_SENSORS; si++)
    {
        const uint8_t sensor = tofOdometryGetSensorId(si);
        const uint32_t seq = vl53l8cxSensorSeq[sensor];
        const bool fresh = (seq != s_prevSeq[si]);
        s_prevSeq[si] = seq;

        /* 同じ測距データを二度入れない (EKF が独立な観測と誤解するため) */
        if (!fresh || !(s_sensorMask & (1u << sensor)))
        {
            continue;
        }
        /* 平面が取れていて、法線がほぼ水平 (壁) のものだけ */
        if (!res.sensorPlaneOk[si] || !isfinite(res.sensorAzimuthDeg[si]) ||
            !isfinite(res.sensorPlaneDistMm[si]))
        {
            continue;
        }

        const float dM = 0.001f * res.sensorPlaneDistMm[si];
        /* 法線のワールド方位。傾き (roll/pitch) は無視する: 数度なら方位への
         * 影響は小さく、距離 d はそもそも姿勢に依存しない。 */
        const float azW = wrap180(yawDeg + res.sensorAzimuthDeg[si]);
        WallLatch *L = &s_latch[si];

        if (!L->latched)
        {
            /* ラッチ: 現在の EKF 位置での「壁平面のオフセット」を平均する。
             * 途中で法線方位が大きく変わったら (別の壁) 溜め直す。 */
            if (L->count > 0)
            {
                const float azMean = atan2f(L->sumSin, L->sumCos) * RAD2DEG;
                if (fabsf(wrap180(azW - azMean)) > s_assocDeg)
                {
                    memset(L, 0, sizeof(*L));
                }
            }
            const float c = cosf(azW * DEG2RAD), s = sinf(azW * DEG2RAD);
            L->sumCos += c;
            L->sumSin += s;
            L->sumOffset += dM + c * X + s * Y;
            L->count++;
            if (L->count >= (s_latchN > 0 ? s_latchN : 1))
            {
                L->azDeg = atan2f(L->sumSin, L->sumCos) * RAD2DEG;
                L->offsetM = L->sumOffset / (float)L->count;
                L->latched = true;
                s_logLatchedMask |= (uint16_t)(1u << sensor);
            }
            continue;   /* ラッチ中のサンプルは観測には使わない */
        }

        if (fabsf(wrap180(azW - L->azDeg)) > s_assocDeg)
        {
            s_logNAssocRej++;
            continue;
        }

        tofWallMeasurement_t m = {
            .timestamp = xTaskGetTickCount(),
            .nx = cosf(L->azDeg * DEG2RAD),
            .ny = sinf(L->azDeg * DEG2RAD),
            .offset = L->offsetM,
            .distance = dM,
            .stdDev = s_wallStdM,
            .maxInnovation = s_innovGateM,
        };
        estimatorEnqueueTofWall(&m);
        s_logNWall++;
        s_lastWallMs = T2M(xTaskGetTickCount());
    }
}

/* ---------------- yaw 増分 ---------------- */
static void updateYaw(void)
{
    tofOdometryYawDelta_t yd;
    if (!tofOdometryGetYawDelta(&yd) || yd.seq == s_lastYawSeq)
    {
        return;
    }
    s_lastYawSeq = yd.seq;

    /* mm_yaw_error.c の yawError は「推定 - 実測」(正なら yaw を減らす向きに
     * 補正される)。同じ区間について 推定の増分 - ToF の増分 を渡す。 */
    const float yawErrDeg = wrap180(yd.refDeg - yd.tofDeg);
    float stdDeg = s_yawStdBaseDeg / sqrtf((float)(yd.nPairs > 0 ? yd.nPairs : 1));
    if (stdDeg < s_yawStdMinDeg)
    {
        stdDeg = s_yawStdMinDeg;
    }

    yawErrorMeasurement_t m = {
        .timestamp = xTaskGetTickCount(),
        .yawError = yawErrDeg * DEG2RAD,
        .stdDev = stdDeg * DEG2RAD,
    };
    estimatorEnqueueYawError(&m);
    s_logNYaw++;
    s_logYawErrDeg = yawErrDeg;
}

void tofEkfUpdate(void)
{
    if (!s_initialized)
    {
        tofEkfInit();
    }
    if (!s_varsOk)
    {
        return;
    }

    if (s_wallEnable)
    {
        updateWalls();
    }
    else
    {
        s_wallWasEnabled = false;
        /* 無効の間もセンサーの seq は追従させ、有効化直後に古いデータを
         * 「新しい」と誤認しないようにする。 */
        for (int si = 0; si < TOFODO_NUM_SENSORS; si++)
        {
            s_prevSeq[si] = vl53l8cxSensorSeq[tofOdometryGetSensorId(si)];
        }
    }

    if (s_yawEnable)
    {
        updateYaw();
    }
}

/**
 * VL53L8CX の平面推定を EKF に入力するモジュール。
 */
PARAM_GROUP_START(tofekf)
/** @brief 1 = 壁距離を EKF の位置観測として入れる */
PARAM_ADD(PARAM_UINT8, wallEn, &s_wallEnable)
/** @brief 1 = ToF オドメトリの yaw 増分を EKF の yaw 観測として入れる */
PARAM_ADD(PARAM_UINT8, yawEn, &s_yawEnable)
/** @brief 壁距離に使う物理センサー (ビットマスク, 既定 0xE2 = 1,5,6,7) */
PARAM_ADD(PARAM_UINT16, sensMask, &s_sensorMask)
/** @brief 壁距離の観測ノイズ [m] */
PARAM_ADD(PARAM_FLOAT, wallStd, &s_wallStdM)
/** @brief イノベーションゲート [m] (0 で無効) */
PARAM_ADD(PARAM_FLOAT, innovGate, &s_innovGateM)
/** @brief ラッチした壁と今回の法線方位の許容差 [deg] */
PARAM_ADD(PARAM_FLOAT, assocDeg, &s_assocDeg)
/** @brief 壁のラッチに使うサンプル数 */
PARAM_ADD(PARAM_UINT8, latchN, &s_latchN)
/** @brief yaw 観測の標準偏差 (ペア1つのとき) [deg] */
PARAM_ADD(PARAM_FLOAT, yawStdBase, &s_yawStdBaseDeg)
/** @brief yaw 観測の標準偏差の下限 [deg] */
PARAM_ADD(PARAM_FLOAT, yawStdMin, &s_yawStdMinDeg)
PARAM_GROUP_STOP(tofekf)

LOG_GROUP_START(tofekf)
/** @brief 壁がラッチ済みの物理センサー (ビットマスク) */
LOG_ADD(LOG_UINT16, latched, &s_logLatchedMask)
/** @brief EKF に送った壁距離観測の累計 */
LOG_ADD(LOG_UINT32, nWall, &s_logNWall)
/** @brief 法線方位が合わず捨てた壁距離観測の累計 */
LOG_ADD(LOG_UINT32, nAssocRej, &s_logNAssocRej)
/** @brief EKF に送った yaw 観測の累計 */
LOG_ADD(LOG_UINT32, nYaw, &s_logNYaw)
/** @brief 最後に送った yaw 誤差 (推定の増分 - ToF の増分) [deg] */
LOG_ADD(LOG_FLOAT, yawErr, &s_logYawErrDeg)
LOG_ADD(LOG_UINT8, wallEn, &s_wallEnable)
LOG_ADD(LOG_UINT8, yawEn, &s_yawEnable)
LOG_GROUP_STOP(tofekf)
