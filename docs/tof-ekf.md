# VL53L8CX デッキの EKF 入力 (feat#8)

`feat#8-vl53l8cx-deck-based-EKF` で、拡張カルマンフィルタ (EKF, `kalman_core`) に VL53L8CX からの入力を 2 つ追加した。本書では、EKF への入力項目ごとに次の 3 点をまとめる。

- どのセンサーの値を何 Hz で取得しているか
- 何 Hz で EKF に入力しているか
- VL53L8CX の 16 点 (4x4 ゾーン) からどのような計算で EKF への入力値を作っているか

座標系は Bitcraze の定義 (機体座標 x 前・y 左・z 上、yaw は左回りが正)。取り付け位置は [vl53l8cx-position.md](vl53l8cx-position.md) を参照。

---

## 1. 全体の構成

```
            取得                          EKF への入力
BMI088 ジャイロ・加速度 ── 1000 Hz ──→ 1000 Hz で積算 → 100 Hz で予測ステップ
PMW3901 (Flow deck)    ──   10 Hz ──→   10 Hz  フロー観測   (motion.disable=0 のときだけ)
VL53L1 (Flow deck 下向き) ─ 40 Hz ──→   40 Hz  高度観測     (常時)
BMP388 気圧            ──   50 Hz ──→  (使わない。KALMAN_USE_BARO_UPDATE が無効)
VL53L8CX x11 (4x4)     ──   10 Hz ─┬→ ≦10 Hz/センサー  壁距離観測 [新規]  (tofekf.wallEn=1)
                                    └→ ≦10 Hz          yaw 増分観測 [新規] (tofekf.yawEn=1)
```

### EKF の動作周期 (`estimator_kalman.c`)

- EKF タスクは、スタビライザーのループ (1000 Hz) が回るたびに 1 回起こされる。
- 起きるたびに `updateQueuedMeasurements()` が、キューに溜まった観測をすべて取り出して処理する。各センサーが `estimatorEnqueue*()` で入れた観測は、遅くとも約 1 ms 以内に EKF に反映される。このため本書では「キューに入れる周期」を「EKF への入力周期」と呼ぶ。
- 予測ステップ (`kalmanCorePredict`) だけは 100 Hz (`PREDICT_RATE`) で回る。その間に届いたジャイロ・加速度は平均して使う。
- 状態の誤差ベクトルは次の 9 次元。

$$
\delta\mathbf{x} = [X, Y, Z, P_X, P_Y, P_Z, D_0, D_1, D_2]^\top
$$

  - $X, Y, Z$: ワールド座標での位置 [m]
  - $P_X, P_Y, P_Z$: 機体座標での速度 [m/s]
  - $D_0, D_1, D_2$: 姿勢誤差 (機体 x, y, z 軸まわりの微小回転) [rad]。$D_2$ が yaw 方向の誤差

### 今回追加したファイル

| ファイル | 役割 |
|---|---|
| `src/deck/drivers/src/tof_ekf.c` | 壁距離・yaw 増分の観測を作って EKF のキューに入れる |
| `src/modules/src/kalman_core/mm_tof_wall.c` | 壁距離の観測モデル (EKF 側の更新式) |
| `src/modules/interface/stabilizer_types.h` | 観測の型 `tofWallMeasurement_t` |
| `src/modules/interface/estimator/estimator.h` | `MeasurementTypeTofWall` と `estimatorEnqueueTofWall()` |
| `src/deck/drivers/src/tof_odometry.c` | yaw 増分を取り出す `tofOdometryGetYawDelta()` を追加 |
| `examples/demos/app_cf_brushless_chamber_ekf_ver2/` | Flow deck の水平入力から ToF 入力へ切り替えて飛ぶアプリ |

yaw 増分の EKF 側の更新式には、既存の `mm_yaw_error.c` をそのまま使う。

---

## 2. 入力項目ごとの取得周期と入力周期

| 入力項目 | センサー | 取得周期 | EKF への入力周期 | 観測モデル | 使う状態 |
|---|---|---|---|---|---|
| 角速度・加速度 | BMI088 (機体内蔵) | 1000 Hz | 1000 Hz で積算、100 Hz で予測 | `kalmanCorePredict` | 全状態 (予測) |
| 光学フロー | PMW3901 (Flow deck) | 10 Hz | 10 Hz (下の条件を満たすときだけ) | `mm_flow.c` | $P_X, P_Y, Z$ |
| 下向き距離 | VL53L1 (Flow deck) | 40 Hz | 40 Hz (5 m 未満のとき) | `mm_tof.c` | $Z$ |
| 気圧 | BMP388 (機体内蔵) | 50 Hz | 入力しない | — | — |
| **壁距離 [新規]** | VL53L8CX (センサー 1, 5, 6, 7) | 10 Hz | 1 センサーあたり最大 10 Hz (4 センサーで最大 40 回/s) | `mm_tof_wall.c` | $X, Y$ |
| **yaw 増分 [新規]** | VL53L8CX (センサー 0, 1, 2, 5, 6, 7) | 10 Hz | 最大 10 Hz (実際には条件を満たすフレームだけ) | `mm_yaw_error.c` | $D_2$ (yaw) |

### 2.1 角速度・加速度 (BMI088)

- `sensors_bmi088_bmp3xx.c` のセンサータスクが 1000 Hz (`SENSORS_READ_RATE_HZ`) で読み、毎回キューに入れる。センサー自体の出力レートはジャイロ 1000 Hz、加速度 1600 Hz。
- EKF は 1 ms ごとに受け取って積算し、100 Hz の予測ステップでその平均 (約 10 サンプル) を使う。
- 今回は変更していない。

### 2.2 光学フロー (PMW3901)

- `flowdeck_v1v2.c` のタスクが `vTaskDelay(100)` (= 100 ms) ごとに動きを読むので、10 Hz。
  - Bitcraze 本家は `vTaskDelay(10)` (100 Hz)。このリポジトリでは以前のコミット (#4) で 100 にしてある。
- 外れ値 (|Δpixel| ≥ 100) を除き、`motion == 0xB0` (動き検出あり) かつ `motion.disable == 0` のときだけキューに入れる。
- `app_cf_brushless_chamber_ekf_ver2` は、切り替え後に `motion.disable = 1` にしてこの入力だけを止める。

### 2.3 下向き距離 (VL53L1, Flow deck)

- `zranger2.c` のタスクが 25 ms 周期 (タイミングバジェット 25 ms) で読むので、40 Hz。
- 5 m 未満なら毎回キューに入れる。観測ノイズは距離 $z$ に応じて $\sigma = 0.0025\,(1 + e^{k(z - 2.5)})$ [m] ($k$ は 2.5 m で 0.0025 m、4 m で 0.2 m になるように決めた定数)。
- フローとは別のタスク・別のフラグで動くので、`motion.disable = 1` でも止まらない。ToF に切り替えたあとも高度はこれで推定し続ける。

### 2.4 気圧 (BMP388)

- 50 Hz で読んでキューに入れている。ただし `KALMAN_USE_BARO_UPDATE` が無効なので、EKF は受け取っても捨てる。

### 2.5 壁距離 [新規]

- **取得**:
  - 11 個の VL53L8CX は 4x4 モード、内部の測距周期 30 Hz (`vl53l8cx_set_ranging_frequency_hz(Dev, 30)`, `system.c`) で動いている。
  - `vl53l8cx_get_tof_task` が 100 ms 周期 (`vTaskDelayUntil`) で、データの準備ができたセンサーだけを読む (`Gget_Ranging()`)。つまり **10 Hz**。
    - `vl53l8cx_deck.c` などのコメントには「5 Hz」とあるが、コード上の周期は 100 ms。
  - 読むたびに、センサーごとのカウンタ `vl53l8cxSensorSeq[]` と、全体のカウンタ `vl53l8cxFrameSeq` を進める。
- **処理**:
  - `vl53l8cxTask` (`vl53l8cx_deck.c`) が 50 ms (20 Hz) ごとに `vl53l8cxFrameSeq` を見ている。新しいフレームが来ていれば、`tofOdometryUpdate()` → `tofWallAngleUpdate()` → `tofEkfUpdate()` の順に 1 回だけ実行する。新しいフレームを見落とさず、同じフレームを二度処理しないための作り。
- **EKF への入力**:
  - 新しい測距が来たセンサーごとに、平面が取れて壁と対応が付けば、観測を 1 つキューに入れる。
  - 1 センサーあたり最大 10 Hz。既定で使う 4 センサー (前 1、左 5、右 6、後 7) 合わせて最大 40 回/s。
  - 平面推定が失敗したフレームでは入力しない。過去のホバー中の実測 (log200) では、平面推定の成功率は壁によって 33〜92% だった。
  - 有効なのは `tofekf.wallEn = 1` の間だけ (ekf_ver2 では切り替えの後)。

### 2.6 yaw 増分 [新規]

- **取得・処理**: 壁距離と同じ 10 Hz のフレームから、`tofOdometryUpdate()` が計算する。
- **EKF への入力**:
  - 次の条件をすべて満たすフレームだけ、1 回入力する。周期は最大 10 Hz だが、実際の回数はずっと少ない。
    - 前フレームと今フレームで平面が取れたセンサーの組 (ペア) があり、その法線が 2 方向以上ある (rank ≥ 2)
    - ジャイロとの整合チェックをすべて通っている
  - Python での検証 (log50, 取り付けテーブルの修正前) では、使えたのは 296 フレーム中 6 回だった。
  - 有効なのは `tofekf.yawEn = 1` の間だけ。

---

## 3. 16 点から EKF への入力値を作る処理

1 センサー・1 フレームあたり 16 個の距離が得られる。ここから「平面 (壁)」を 1 枚推定し、その結果から壁距離と yaw 増分を作る。

```
16 ゾーンの距離 ρ_i
  │ 3.1 光線の向き + 取り付け位置
  ▼
機体座標の点群 p_i  (有効な点だけ)
  │ 3.2 RANSAC で外れ値除去
  │ 3.3 PCA で平面を推定 (2 回リファイン)
  ▼
平面 (法線 n, 距離 d, 平面性 κ)          ← tof_odometry.c
  │
  ├─ 3.4 法線の方位 β (壁かどうかの判定)  ← tof_wall_angle.c
  │     │
  │     └─ 3.5 壁のラッチ → 壁距離観測 → mm_tof_wall.c   ← tof_ekf.c
  │
  └─ 3.6 前フレームの法線との対応 → Kabsch → yaw 増分
                                   → mm_yaw_error.c      ← tof_odometry.c + tof_ekf.c
```

### 3.1 各ゾーンの光線の向き

VL53L8CX の視野は 1 辺 45° (`FOV_DEG`) の正方形で、これを 4x4 に分けている。1 ゾーンの角度幅は次のとおり。

$$
\alpha = \frac{45^\circ}{4} = 11.25^\circ
$$

ゾーン番号 $i \in \{0, \dots, 15\}$ について、行・列と方位角・仰角を決める。

$$
m_i = 3 - \left\lfloor i / 4 \right\rfloor, \qquad
k_i = i \bmod 4
$$

$$
\phi_i = (k_i - 1.5)\,\alpha, \qquad
\theta_i = (m_i - 1.5)\,\alpha
$$

$$
\mathbf{u}^{S}_i =
\begin{bmatrix}
\cos\theta_i \cos\phi_i \\
\cos\theta_i \sin\phi_i \\
\sin\theta_i
\end{bmatrix}
$$

- $i$: ゾーン番号 (センサーが返す順)
- $m_i$: 行の番号 (0〜3、大きいほど上)。センサーが返す行は上下が逆なので反転している
- $k_i$: 列の番号 (0〜3、大きいほど左)
- $\phi_i$: センサー座標で光軸から左に何度ずれているか (方位角)
- $\theta_i$: センサー座標で光軸から上に何度ずれているか (仰角)
- $\mathbf{u}^{S}_i$: センサー座標 (光軸が x) での、ゾーン中心方向の単位ベクトル

センサーの取り付け回転で機体座標に直す。

$$
\mathbf{u}^{B}_i = R_m\,\mathbf{u}^{S}_i, \qquad
R_m = R_z(\psi_m)\,R_y(-\theta_m)\,R_x(\varphi_m)
$$

- $\mathbf{u}^{B}_i$: 機体座標での光線方向
- $R_m$: センサー座標 → 機体座標の回転行列
- $\psi_m, \theta_m, \varphi_m$: 取り付けの yaw・pitch・roll (`SENSOR_MOUNT_YPR`)。例: 前 1 = (0°, 0°, 0°)、左 5 = (90°, 0°, 0°)、右 6 = (−90°, 0°, 0°)、後 7 = (180°, 0°, 0°)、前方左 0 = (22.5°, 0°, 0°)
- $R_z, R_y, R_x$: z, y, x 軸まわりの右手回転。Bitcraze の pitch は「上向きが正」で $y$ 軸まわりの右手回転と逆向きなので、$-\theta_m$ を渡す

$\mathbf{u}^{B}_i$ は取り付けだけで決まるので、起動時 (`tofOdometryInit()`) に 1 回だけ計算しておく。

### 3.2 点群への変換

$$
\mathbf{p}_i = \rho_i\,\mathbf{u}^{B}_i + \mathbf{t}_m,
\qquad \text{ただし } 30\ \text{mm} < \rho_i < 4000\ \text{mm} \text{ の点だけ使う}
$$

- $\rho_i$: ゾーン $i$ の測距値 [mm] (`vl53l8cxToFDist[sensor][i]`。各ゾーンの最初のターゲットの距離)
- $\mathbf{t}_m$: 機体原点から見たセンサーの取り付け位置 [mm] (`SENSOR_MOUNT_T`。例: 前 1 = (59.2, 0, 0))
- $\mathbf{p}_i$: 機体座標での測距点 [mm]。原点は機体中心

有効な点の数を $N$ ($\le 16$) とする。$N < 10$ (`MIN_INLIERS`) なら、このセンサーは今回の平面推定を諦める。

### 3.3 平面の推定 (RANSAC + PCA)

`tof_odometry.c` の `fitPlaneRansac()` / `pcaPlane()`。

**(a) RANSAC で外れ値を除く** (最大 60 回, `RANSAC_ITERS`)

1. 有効な点から異なる 3 点 $\mathbf{p}_a, \mathbf{p}_b, \mathbf{p}_c$ を乱数で選ぶ。
2. 3 点を通る平面の法線を求める。

$$
\mathbf{n}_{abc} = \frac{(\mathbf{p}_b - \mathbf{p}_a) \times (\mathbf{p}_c - \mathbf{p}_a)}{\left\| (\mathbf{p}_b - \mathbf{p}_a) \times (\mathbf{p}_c - \mathbf{p}_a) \right\|}
$$

3. 各点の平面からの距離が $\tau = 20$ mm (`RANSAC_THRESH_MM`) 未満の点をインライアとする。

$$
\mathcal{I}_{abc} = \left\{\, j \;\middle|\; \left| \mathbf{n}_{abc}^\top (\mathbf{p}_j - \mathbf{p}_a) \right| < \tau \,\right\}
$$

4. インライアが最も多い組を残す。全点がインライアになったらそこで打ち切る。最多でも 10 点未満なら失敗とする。

- $\mathbf{n}_{abc}$: 3 点が張る平面の単位法線
- $\tau$: インライア判定のしきい値 [mm]
- $\mathcal{I}_{abc}$: その平面のインライアの番号の集合

**(b) PCA で平面を求める**

インライア集合 $\mathcal{I}$ について、重心と共分散行列を計算する。

$$
\bar{\mathbf{p}} = \frac{1}{|\mathcal{I}|} \sum_{j \in \mathcal{I}} \mathbf{p}_j,
\qquad
C = \frac{1}{|\mathcal{I}|} \sum_{j \in \mathcal{I}} (\mathbf{p}_j - \bar{\mathbf{p}})(\mathbf{p}_j - \bar{\mathbf{p}})^\top
$$

$C$ の固有値を小さい順に $\lambda_1 \le \lambda_2 \le \lambda_3$、対応する単位固有ベクトルを $\mathbf{e}_1, \mathbf{e}_2, \mathbf{e}_3$ とする。点がばらつかない方向 (最小固有値の方向) が平面の法線になる。

$$
\mathbf{n} = \pm\,\mathbf{e}_1, \qquad
d = \mathbf{n}^\top \bar{\mathbf{p}} \;(> 0), \qquad
\kappa = \frac{\lambda_1}{\lambda_1 + \lambda_2 + \lambda_3}
$$

- $|\mathcal{I}|$: インライアの点数
- $\bar{\mathbf{p}}$: インライアの重心 [mm]
- $C$: 3x3 の共分散行列
- $\lambda_1, \lambda_2, \lambda_3$: $C$ の固有値 (点の各方向への広がりの分散)
- $\mathbf{n}$: 平面の単位法線 (機体座標)。符号は $d > 0$、つまり**機体原点から平面に向かう向き**にそろえる
- $d$: 機体原点から平面までの垂直距離 [mm]。平面は $\{\mathbf{q} \mid \mathbf{n}^\top \mathbf{q} = d\}$ と書ける
- $\kappa$: 平面性。0 に近いほど点がきれいに平面に乗っている

**(c) リファインと採否判定**

求めた平面に対して $|\mathbf{n}^\top \mathbf{p}_j - d| < \tau$ を満たす点でインライアを選び直し、PCA をやり直す。これを 2 回繰り返す (途中でインライアが 10 点未満になったらその前の集合を使う)。最後の PCA の結果で次を判定する。

- $|\mathcal{I}| \ge 10$ かつ $\kappa \le 0.01$ (`PLANARITY_EPS`) なら平面が取れたとする。
- それ以外は「このフレーム、このセンサーは平面なし」とする。

$d$ は機体原点から平面までの垂直距離なので、**機体が原点まわりにどう傾いても変わらない**。単純にゾーン距離を平均した値 (`vl53l8cxToFAvg`) は、斜めの光線の距離を含み、しかもセンサー位置から測った値なので、向かい合う 2 面の和が箱の幅にならない (0.50 m の箱で約 0.44 m)。$d$ ではこの問題が起きない。

### 3.4 法線の方位と「壁」の判定

`tof_wall_angle.c` の `tofWallAngleUpdate()` が、センサーごとに次を計算する。

$$
|n_z| \le 0.5 \quad \text{のときだけ壁とみなし,} \qquad
\beta = \operatorname{atan2}(n_y, n_x)
$$

- $n_x, n_y, n_z$: 法線 $\mathbf{n}$ の機体座標での成分
- $|n_z| \le 0.5$: 法線が水平から 30° 以内。それより鉛直に近い面は床・天井として、壁距離には使わない
- $\beta$: 機体座標で見た法線の方位 [deg]。0° = 前、+90° = 左。壁に正対していれば、前のセンサーで 0°、左のセンサーで 90° 付近になる

$d$ と $\beta$ はセンサーごとにキャッシュされ、`tof_ekf.c` は `tofWallAngleGet()` でこれを受け取る。`tofwall` が別途計算する「平滑化した壁角」は EKF には使わない。

### 3.5 壁距離の観測 (`tof_ekf.c` → `mm_tof_wall.c`)

#### 使うセンサーとフレーム

各フレームで、次をすべて満たすセンサーだけを使う。

- `tofekf.sensMask` に含まれる (既定 0xE2 = 前 1・左 5・右 6・後 7)。斜めの 0/2 は、狭いチャンバーでは角に掛かって隣の壁に乗り換えやすいので外している。
- `vl53l8cxSensorSeq[]` が前回から進んでいる (新しい測距)。同じ測距を二度入れると、EKF が独立な観測と誤解して過信するため。
- 3.3 で平面が取れていて、3.4 で壁と判定された。

#### 壁のモデル

チャンバーの壁はワールド座標に固定された鉛直な平面とし、次のように書く。

$$
\text{壁}: \quad \{\, \mathbf{q} \in \mathbb{R}^3 \mid n^W_x q_x + n^W_y q_y = o \,\}
$$

機体原点がワールド座標で $(X, Y, Z)$ にあるとき、機体から壁までの垂直距離は次のとおり。

$$
d = o - \left( n^W_x X + n^W_y Y \right)
$$

- $\mathbf{n}^W = (n^W_x, n^W_y, 0)$: 壁のワールド座標での単位法線 (水平。機体から壁へ向かう向き)
- $o$: 壁のオフセット [m]。ワールド原点から壁までの距離 (法線方向)
- $X, Y, Z$: 機体のワールド座標の位置 = EKF の位置状態 [m]
- $d$: 機体原点から壁までの垂直距離 [m]。3.3 で得た $d$ [mm] を m に直したものが、この実測値になる

壁は鉛直なので $Z$ は式に出てこない。また 3.3 の $d$ は機体の傾きに依存しないので、この式は姿勢によらず成り立つ。

#### 壁のラッチ (入力を有効にした直後)

$\mathbf{n}^W$ と $o$ は事前に与えず、`wallEn` を 0 → 1 にした直後の数フレームで、その時点の EKF の推定値から決めて固定する (ラッチ)。センサーごとに独立に行う。

まず、各フレームで法線のワールド方位を求める。

$$
\beta^W = \operatorname{wrap}_{180}(\psi + \beta)
$$

- $\psi$: その時点の EKF の yaw (`stabilizer.yaw`) [deg]
- $\beta$: 3.4 の機体座標での法線方位 [deg]
- $\beta^W$: 法線のワールド座標での方位 [deg]。roll・pitch は無視している (数度の傾きなら方位への影響は小さい)
- $\operatorname{wrap}_{180}$: 角度を $[-180^\circ, 180^\circ)$ に畳む関数

ラッチ中は、新しい測距が来るたびに次を積算する ($j = 1, \dots, N_L$)。

$$
S_c = \sum_j \cos\beta^W_j, \qquad
S_s = \sum_j \sin\beta^W_j, \qquad
S_o = \sum_j \left( d_j + X_j \cos\beta^W_j + Y_j \sin\beta^W_j \right)
$$

$N_L = 3$ サンプル (`tofekf.latchN`) たまったら、壁を確定する。

$$
\hat\beta^W = \operatorname{atan2}(S_s, S_c), \qquad
\hat{o} = \frac{S_o}{N_L}, \qquad
\hat{\mathbf{n}}^W = (\cos\hat\beta^W,\ \sin\hat\beta^W)
$$

- $j$: ラッチ中のサンプル番号
- $d_j, \beta^W_j$: $j$ 番目のサンプルの壁距離 [m] と法線のワールド方位
- $X_j, Y_j$: そのときの EKF の位置 [m]
- $N_L$: ラッチに使うサンプル数
- $\hat\beta^W$: 確定した法線方位 (円環平均)
- $\hat{o}$: 確定したオフセット。$d = o - (n_x X + n_y Y)$ を $o$ について解いた値の平均
- $\hat{\mathbf{n}}^W$: 確定した法線ベクトル

途中で $\beta^W$ が、それまでの平均から 20° (`tofekf.assocDeg`) を超えてずれたら、別の壁を見たとみなして積算をやり直す。ラッチに使ったサンプルは観測としては使わない。

この方法だと、切り替えた瞬間の EKF の推定位置がそのまま壁座標の基準になる。そのため**切り替え時に推定値が飛ばない**。代わりに、切り替え時点で EKF が持っていた位置の誤差は一定のオフセットとして残る。

#### 対応付けのチェック

ラッチ後の各フレームでは、今回の $\beta^W$ が $\hat\beta^W$ から 20° を超えてずれていたら、そのセンサーは別の壁を見ているとみなして使わない (`tofekf.nAssocRej` を数える)。

$$
\left| \operatorname{wrap}_{180}(\beta^W - \hat\beta^W) \right| \le 20^\circ
$$

#### EKF の観測更新 (`mm_tof_wall.c`)

キューに入れる値は $\hat n_x, \hat n_y, \hat o$、実測 $z$、ノイズ $\sigma_w$、ゲート幅 $\nu_{\max}$。EKF 側では、観測式・ヤコビアン・イノベーションを次のように計算する。

$$
h(\mathbf{x}) = \hat{o} - \left( \hat n_x X + \hat n_y Y \right)
$$

$$
H = \frac{\partial h}{\partial \delta\mathbf{x}} = [\,-\hat n_x,\ -\hat n_y,\ 0,\ 0,\ 0,\ 0,\ 0,\ 0,\ 0\,]
$$

$$
\nu = z - h(\mathbf{x})
$$

$|\nu| > \nu_{\max}$ なら捨てる (`mmTofWall.nRej`)。それ以外は、カルマンフィルタの標準的なスカラー更新 (`kalmanCoreScalarUpdate`, Joseph 形式) を行う。

$$
K = \frac{P H^\top}{H P H^\top + \sigma_w^2}, \qquad
\delta\mathbf{x} \leftarrow \delta\mathbf{x} + K \nu, \qquad
P \leftarrow (I - K H)\, P\, (I - K H)^\top + K \sigma_w^2 K^\top
$$

- $\hat n_x, \hat n_y$: ラッチした壁の法線の x, y 成分
- $z$: 今回の実測の壁距離 $d$ [m]
- $h(\mathbf{x})$: 現在の推定位置から予測される壁距離 [m]
- $H$: 観測ヤコビアン (1x9)。$X, Y$ にだけ値を持つ
- $\nu$: イノベーション (実測 − 予測) [m]
- $\nu_{\max}$: ゲート幅 = 0.15 m (`tofekf.innovGate`)
- $\sigma_w$: 観測ノイズの標準偏差 = 0.02 m (`tofekf.wallStd`)
- $P$: 誤差共分散行列 (9x9)
- $K$: カルマンゲイン (9x1)
- $I$: 9x9 の単位行列

1 枚の壁は、その法線方向の位置しか補正しない。たとえば前の壁 ($\hat{\mathbf{n}}^W \approx (1, 0)$) は $X$ だけを、左の壁 ($\approx (0, 1)$) は $Y$ だけを補正する。$X$ と $Y$ の両方を固定するには、直交する 2 方向以上の壁が要る。既定の 4 センサーなら、前後で $X$、左右で $Y$ が補正される。

### 3.6 yaw 増分の観測 (`tof_odometry.c` → `tof_ekf.c` → `mm_yaw_error.c`)

`usd/tof_ekf_fusion.py` の採用案。前フレームと今フレームの平面の法線の向きの変化から機体の回転を求め、同じ区間の EKF の yaw 変化との差を yaw の誤差として入れる。

#### (a) 前フレームとの対応付けとジャイロ整合チェック

6 センサー (0, 1, 2, 5, 6, 7) のうち、前回と今回の測距の両方で平面が取れたセンサー $s$ を候補とする。壁が動かないなら、機体座標での法線は機体の回転分だけ回るはず。EKF の姿勢から予測した法線と、実際の法線を比べる。

$$
\hat{\mathbf{n}}_s = R_{\text{now}}^\top R_{\text{prev},s}\, \mathbf{n}_{\text{prev},s},
\qquad
e_s = \arccos\!\left( \hat{\mathbf{n}}_s^\top \mathbf{n}_{\text{curr},s} \right)
$$

$e_s < g$ ($g = 1^\circ$, `tofodo.gateDeg`) のセンサーだけをペアとして残す。ペアの数を $M$ とする。

- $s$: センサー
- $\mathbf{n}_{\text{prev},s}, \mathbf{n}_{\text{curr},s}$: センサー $s$ の前回・今回の平面の法線 (機体座標)
- $R_{\text{now}}$: 今回の姿勢 (機体 → ワールドの回転行列)。EKF の roll $\varphi$・pitch $\theta$・yaw $\psi$ から $R = R_z(\psi) R_y(-\theta) R_x(\varphi)$ で作る
- $R_{\text{prev},s}$: センサー $s$ の前回の測距時の姿勢
- $\hat{\mathbf{n}}_s$: 姿勢推定から予測される今回の法線
- $e_s$: 予測と実測の法線の角度差。大きければ別の壁に乗り換えたとみなす
- $g$: ゲートのしきい値 [deg]

#### (b) Kabsch 法で回転を求める

平面性が良いペアほど重く扱う。

$$
w_s = \frac{1/\max(\kappa_s, 10^{-6})}{\sum_{s'} 1/\max(\kappa_{s'}, 10^{-6})}
$$

$$
H_K = \sum_{s=1}^{M} w_s\, \mathbf{n}_{\text{prev},s}\, \mathbf{n}_{\text{curr},s}^\top
= U \Sigma V^\top \quad (\text{特異値分解})
$$

$$
\Delta R_n = V U^\top
= \arg\min_{R \in SO(3)} \sum_s w_s \left\| \mathbf{n}_{\text{curr},s} - R\, \mathbf{n}_{\text{prev},s} \right\|^2
$$

$$
\Delta R_b = \Delta R_n^\top
$$

- $\kappa_s$: センサー $s$ の今回の平面性 (3.3)
- $w_s$: 正規化した重み (合計 1)
- $H_K$: 法線の相関行列 (3x3)
- $U, \Sigma, V$: $H_K$ の特異値分解。$U, V$ は行列式が +1 になるようにそろえる (鏡映を防ぐ)
- $\Delta R_n$: 法線を前回 → 今回に写す回転
- $\Delta R_b$: 機体自身の回転 (前回の機体座標から見た今回の機体の向き)。壁が固定なら、法線は機体と逆向きに回って見えるので転置する

$H_K$ の有意な特異値が 2 つ未満 (rank < 2、つまり法線が実質 1 方向だけ) のときは、回転が一意に決まらないので yaw 観測は出さない。

#### (c) 回転全体のジャイロ整合チェック

$$
\Delta R_g = R_{\text{last}}^\top R_{\text{now}}, \qquad
\epsilon = \arccos\!\left( \frac{\operatorname{tr}(\Delta R_b^\top \Delta R_g) - 1}{2} \right)
$$

$\epsilon \ge g$ なら Kabsch の結果を捨て、yaw 観測も出さない。

- $R_{\text{last}}$: 前回フレームを処理したときの姿勢
- $\Delta R_g$: 姿勢推定 (ジャイロ) から見た 1 フレーム間の機体の回転
- $\operatorname{tr}$: 行列のトレース (対角成分の和)
- $\epsilon$: ToF の回転とジャイロの回転の差の角度 [deg]

#### (d) yaw 誤差の計算 (`tof_ekf.c`)

比較の相手は、重みが最大のペア $s^* = \arg\max_s w_s$ の前回の測距時から今回までの、姿勢推定の回転とする。

$$
\Delta R_{\text{ref}} = R_{\text{prev},s^*}^\top R_{\text{now}}
$$

$$
\Delta\psi_{\text{tof}} = \operatorname{atan2}\!\left( [\Delta R_b]_{21}, [\Delta R_b]_{11} \right),
\qquad
\Delta\psi_{\text{ref}} = \operatorname{atan2}\!\left( [\Delta R_{\text{ref}}]_{21}, [\Delta R_{\text{ref}}]_{11} \right)
$$

$$
e_\psi = \operatorname{wrap}_{180}\!\left( \Delta\psi_{\text{ref}} - \Delta\psi_{\text{tof}} \right),
\qquad
\sigma_\psi = \max\!\left( \frac{3^\circ}{\sqrt{M}},\ 1^\circ \right)
$$

- $s^*$: 最も平面性の良いペアのセンサー
- $\Delta R_{\text{ref}}$: 同じ区間の姿勢推定の回転
- $[R]_{ij}$: 行列 $R$ の $i$ 行 $j$ 列の成分 (1 始まり)。$\operatorname{atan2}(R_{21}, R_{11})$ は Z-Y-X オイラー角の yaw
- $\Delta\psi_{\text{tof}}$: ToF から求めた yaw の増分 [deg]
- $\Delta\psi_{\text{ref}}$: 姿勢推定の yaw の増分 [deg]
- $e_\psi$: yaw 誤差 (推定 − 実測) [deg]
- $M$: ペアの数
- $\sigma_\psi$: 観測ノイズの標準偏差 [deg]。ペアが多いほど小さく、下限 1° (`tofekf.yawStdBase`, `tofekf.yawStdMin`)

$e_\psi$ と $\sigma_\psi$ を rad に直し、`estimatorEnqueueYawError()` でキューに入れる。

#### (e) EKF の観測更新 (`mm_yaw_error.c`, 既存)

$$
H = [\,0,\ 0,\ 0,\ 0,\ 0,\ 0,\ 0,\ 0,\ 1\,], \qquad
\nu = D_2 - e_\psi
$$

この $H$ と $\nu$、$\sigma_\psi^2$ で、3.5 と同じスカラー更新を行う。

- $D_2$: yaw 方向の姿勢誤差の状態。毎ステップの最後 (`kalmanCoreFinalize`) で姿勢に反映されて 0 に戻るので、更新時はほぼ 0
- $\nu$: イノベーション。$\nu \approx -e_\psi$ になる

$e_\psi > 0$ (推定の方が ToF より多く回った) なら、yaw の推定が減る向きに補正される。

- ファームのこの符号は、Python の EKF で数値的に確認した。
- `usd/tof_ekf_fusion.py` は $e_\psi$ を逆符号 (実測 − 推定) で渡しているので注意。

(a) のゲートにより $e_s$ と $\epsilon$ は 1° 未満に限られる。そのため、1 回の観測で入る yaw 誤差も、ほぼ 1° 未満になる。

---

## 4. アプリ (`app_cf_brushless_chamber_ekf_ver2`) での切り替え

| 区間 | 時間 | 光学フロー | 下向き距離 | 壁距離 | yaw 増分 |
|---|---|---|---|---|---|
| 離陸 | — | 入力 | 入力 | — | — |
| ホバー 1 | 0〜5 s (`chamber.hoverFlowS`) | 入力 | 入力 | — | — |
| ホバー 2 | 5〜20 s (`chamber.hoverTofS` = 15 s) | **停止** (`motion.disable=1`) | 入力 | **入力** (`tofekf.wallEn=1`) | **入力** (`tofekf.yawEn=1`、`chamber.tofYawEkf` で無効にできる) |
| 着陸・中断 | — | 入力に戻す | 入力 | 停止 | 停止 |

- ホバー 2 の開始時に壁のラッチをやり直す。最初の 3 サンプル (約 0.3 s) は、ラッチのために観測を入れない。
- ホバー 2 の間に壁距離の観測が `chamber.tofTimeoutMs` (既定 1000 ms) 途切れたら、光学フローの入力を自動で戻す (`chamber.ekfPhase = 2`)。
- 水平制御 (壁センタリング) と yaw の壁合わせは hybrid と同じ。変わるのは、その下で EKF に入る観測だけ。

---

## 5. 注意点

- **遅れの補償がない**
  - 壁距離・yaw 増分の観測は、測距された時刻ではなく処理した時刻の状態に対して更新される。
  - 遅れの内訳は、センサー内部の測距周期 (30 Hz) によるデータの古さが最大約 33 ms、読み出しから処理までの待ちが最大 50 ms。
  - ホバー中の低速 (数 cm/s) なら誤差は数 mm 程度。
- **roll・pitch の影響**
  - 壁距離 $d$ は姿勢の影響を受けない。
  - 法線のワールド方位 $\beta^W$ は yaw だけで計算している。ただし $\beta^W$ を使うのはラッチと対応付けのチェックだけで、観測値そのものには入らない。
- **ラッチ時の誤差がそのまま残る**
  - 切り替え時点の EKF の位置誤差が、壁座標の基準ずれとして残る。
  - 壁距離の観測は「切り替え時からの相対位置」を保つもので、チャンバーに対する絶対位置を直すものではない。チャンバー中心に寄せるのは、アプリの壁センタリング制御の役目。
- **yaw の効果は小さい**
  - 入力の回数が少ない (2.6) うえに、1 回あたりの誤差も 1° 未満 (3.6)。
  - 検証は取り付けテーブルの修正前のデータでしか行っていないので、取り直しが必要。
