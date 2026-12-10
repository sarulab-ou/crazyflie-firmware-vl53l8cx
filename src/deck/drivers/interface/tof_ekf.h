/**
 * VL53L8CX の平面推定結果を拡張カルマンフィルタ (kalman_core) に入力する。
 *
 * 2 種類の観測を作って estimatorEnqueue*() で EKF に渡す:
 *
 *   1. 壁までの距離 (位置観測, mm_tof_wall.c)
 *      tof_wall_angle.c がフレームごとに求めているセンサー別の平面距離 d を、
 *      「ワールド座標に固定された壁平面までの距離」として X/Y に観測更新する。
 *      壁平面 (法線の向きとオフセット) は有効化した直後の数フレームで、その時点の
 *      EKF の位置・yaw を使ってセンサーごとに確定 (ラッチ) する。
 *
 *   2. yaw 増分 (姿勢観測, mm_yaw_error.c)
 *      usd/tof_ekf_fusion.py の採用案。tof_odometry.c の Kabsch が法線 2 方向以上
 *      (rank>=2) で解け、ジャイロ整合チェックも通ったフレームだけ、
 *      「ToF の yaw 増分」と「同じ区間の姿勢推定の yaw 増分」の差を yaw 誤差として
 *      入力する。
 *
 * どちらも既定では無効。アプリ (app_cf_brushless_chamber_ekf_ver2 など) が
 * tofEkfSetWallEnable() / tofEkfSetYawEnable() か、param tofekf.wallEn / yawEn で
 * 切り替える。Flow deck の入力を止めるのは別 (param motion.disable)。
 *
 * tofEkfUpdate() を tofWallAngleUpdate() の直後、測距フレームごとに 1 回呼ぶ。
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

void tofEkfInit(void);

/** 1 測距フレーム分の観測を作って EKF に入れる (有効なときだけ)。 */
void tofEkfUpdate(void);

/** 壁距離の観測を有効/無効にする。有効にするたびに壁のラッチをやり直す。 */
void tofEkfSetWallEnable(bool enable);
bool tofEkfIsWallEnabled(void);

/** yaw 増分の観測を有効/無効にする。有効にすると tof_odometry も有効にする。 */
void tofEkfSetYawEnable(bool enable);
bool tofEkfIsYawEnabled(void);

/** 壁がラッチ済みのセンサー (物理番号のビット)。 */
uint16_t tofEkfGetLatchedMask(void);

/** 最後に壁距離の観測を EKF に送った時刻 [ms]。まだ無ければ 0。 */
uint32_t tofEkfGetLastWallMs(void);
