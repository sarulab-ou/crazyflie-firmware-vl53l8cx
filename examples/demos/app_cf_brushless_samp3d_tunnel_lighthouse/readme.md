# app_cf_brushless_samp3d_tunnel_lighthouse

Lighthouse を推定器（Kalman）に入れて水平トンネルを安全に飛ばし、VL53L8CX の 8×8 点群（1 センサー 64 ゾーン）を
microSD に記録するための app layer。

- 飛行環境は [`app_cf_brushless_samp3d_tunnel_ver2`](../app_cf_brushless_samp3d_tunnel_ver2)（ブランチ `feat#8-vl53l8cx-deck-based-EKF`）と同じ。天井は透明パネル。
- ナビゲータは ver2 の**水平方向の処理だけ**を移植した。
  - ホスト上の単体シミュレーション（直線→L 字コーナー）で、ver2 の `welrTick()` と同じ軌跡になることを確認済み。
- **実機では未検証。**

## ver2 からの変更点

| | ver2 | 本アプリ |
|---|---|---|
| ToF 距離 | センサーごとに平面フィット（4×4）、平面でなければゾーン平均 | **64 ゾーンの平均**（`vl53l8cx.sN`、ドライバが距離 > 0 のゾーンで平均） |
| 処理範囲 | 3D コードあり（`use3d = false` で無効化） | **水平のみ**。ASC/DESC・シャフト・傾斜ビーム s3/s4・下向き s9/s10・floor-step guard を削除 |
| 高さ | Kalman z を `cruiseH` に保持 | **flow deck の zrange で 0.25 m に保持**（下記） |
| 位置・ヨー | flow deck（＋ToF→EKF） | **Lighthouse + flow deck → Kalman**。`tof_ekf` は削除（このブランチに存在しない） |
| ADVANCE の時間 | 最大 300 s | **30 s で自動着陸**（`samp3d.advanceS`） |
| 点群記録 | なし | `tof64s0/1/2/5/6/7` イベントで 64 ゾーンを SD に記録 |

### 高さの保持（zrange で 25 cm）

- 高さは h = `range.zrange` × cos(roll) × cos(pitch) とする（`samp3dLh.zrTiltComp` = 1）。
- z の指令は ver1/ver2 で実績のある**絶対 z 指令**のまま。ただし基準を zrange に置き換えている。

```
z_setpoint = zOff + h_ref        zOff = LPF(stateEstimate.z − h)   (τ = samp3dLh.zOffTauS = 0.5 s)
```

- コントローラは常に h を h_ref に合わせる。Lighthouse 座標系の z 原点がどこにあっても同じ。
- 離陸（0.30 m まで上昇 → 0.25 m まで降下）、ホバー、ADVANCE のすべてでこの方式を使う。
- zrange が無効なあいだは zOff を保持する。無効が `samp3dLh.zrLostS`（1 s）続いたら着陸する。
- 着陸時のモーター停止も h で判定する（`stateEstimate.z` では判定しない）。

### Lighthouse による安全機能

| タイミング | 内容 | パラメータ |
|---|---|---|
| 離陸前 | 離陸に必要なのは flow deck だけ。Lighthouse（`lighthouse.status` = 2 かつ `bsActive` が `minBs` 局以上 = `lhOk`）は最大 `waitMs`（2 s）だけ待つ | `samp3dLh.waitMs` / `minBs`（2） |
| 離陸直前 | その飛行で Lighthouse を使うかを 1 回だけ決める（下記）。Kalman をリセットし、`estResetMs`（1 s）待つ | `samp3d.estResetMs` |
| 飛行中（Lighthouse 飛行のみ） | Lighthouse を `lostMs`（1 s）以上失ったら着陸 | `samp3dLh.lostMs` |
| 飛行中（Lighthouse 飛行のみ） | ジオフェンス：x/y が箱の外に出たら着陸（既定は無効） | `samp3dLh.fenceEn`、`fenceXMin` … `fenceYMax` |

**Lighthouse 飛行と flow 飛行**

- 離陸直前に `lhOk` なら **Lighthouse 飛行**：`lighthouse.method` = 1（スイープ角を EKF に入れる）。
- `lhOk` でなければ **flow 飛行**：`lighthouse.method` = 2（EKF には何も入れない）。flow deck と IMU だけで飛ぶ。
  - 飛行中に Lighthouse が届き始めても EKF には入れない。入れると yaw と x/y が世界座標へ飛び、機体がそれに合わせて回ったり横に動いたりするため。
  - Lighthouse の角度と単体の位置（`lhSnap`）はどちらの飛行でも記録される。
  - 着地して IDLE に戻ると `lighthouse.method` = 1 に戻す。
- どちらの飛行だったかは `samp3dLh.lhFlight`（1 = Lighthouse、0 = flow）で分かる。
- 以前の動作（Lighthouse がそろうまで離陸しない）に戻すには `samp3dLh.require` = 1。

**ヨーの扱い（重要）**

- Lighthouse 飛行では `stabilizer.yaw` は**世界座標のヨー**になる（離陸時に 0 にはならない）。flow 飛行では離陸時に約 0。
- 本アプリは離陸時の機首方向（`samp3dLh.startYaw`）を次の 2 つに使う。
  - 離陸・ホバー・着陸中に保持するヨー。
  - コーナーで向かう方位（startYaw + k×90°）の基準。
- そのため、**機体は機首をトンネルの軸方向に向けて置くこと。**

## 状態遷移（`samp3d.state`）

ver2 と同じ番号を使う。7 と 8 は未使用。

| # | 状態 | 内容 |
|---|---|---|
| 0 | IDLE | 起動（`systemWaitStart()` 完了）から `samp3d.autoStartS` = 3 s 後に自動で開始（1 回だけ。`autoStart` = 0 で無効）。`samp3d.start` = 1 でも開始 |
| 1 | WAIT_FOR_DECK | flow deck を待つ。Lighthouse は最大 `waitMs` だけ待つ。待機中は 2 s ごとに状態をコンソールに表示 |
| 2 | PREARM | 1 s 待ったあと、Lighthouse 飛行か flow 飛行かを決め、Kalman をリセット |
| 3 | ARMING | `estResetMs` 経過かつ arm 済みになったら、離陸点 x/y と startYaw を記録し、SD ログを開始 |
| 4 | ARM_SOFTSTART | vz をなめらかに立ち上げる（0.3 s） |
| 5 | TAKEOFF_RISE | h を 0.30 m まで上げる（1 s） |
| 6 | DESCEND | h を 0.30 m から 0.25 m へ下げる（2 s） |
| 12 | HOVER | 離陸点で 0.25 m を保持する（`hoverS` − `advanceInitS` = 2.6 s） |
| 9 | ADVANCE_INIT | ナビゲータの準備（0.4 s） |
| 10 | ADVANCE | トンネル内を飛行し、**30 s で LAND** |
| 11 | LAND | 0.15 m/s で降下し、h < 4 cm でモーターを停止 |

**着陸理由**（`samp3dLh.landWhy`）

| 値 | 理由 |
|---|---|
| 1 | 時間切れ（timeUp） |
| 2 | トンネル出口 |
| 3 | スタック |
| 4 | 環境チェック |
| 5 | zMax（h > 0.45 m） |
| 6 | 天井張り付き（s8 < 6 cm。s8 が有効なビルドのみ） |
| 7 | Lighthouse 喪失 |
| 8 | ジオフェンス |
| 9 | zrange 喪失 |
| 10 | flow deck 喪失 |
| 11 | `start` = 0 |

**即時モーター停止（着陸せず、その場でモーターを止める）**

- オーバーライド：上 + 後ろ、または上 + 右に `overrideMm` = 100 mm 以内で手をかざす（s8 が有効なビルドのみ）。
- 転倒：`sys.isTumbled`、または傾きが 60° を 100 ms 超えた。
- ADVANCE 中に接地した（h < 6 cm が 1 s 続いた）。

## microSD

このフォルダの `config.txt` を SD カードのルートにコピーする。各レコードには usddeck が µs のタイムスタンプ（`usecTimestamp()`、イベント発火時刻）を付ける。下のすべての時刻は同じ時計。

| イベント | 内容 | レート |
|---|---|---|
| `on:pose` | EKF 出力 `stateEstimate.x/y/z/vx/vy/vz/ax/ay/az/roll/pitch/yaw/qx..qw`、`kalman.varPX/PY/PZ`、zrange、Lighthouse の状態、現在の状態（`samp3d.state`、`phase`、`inStraight`、`turnDir`、`cornerCnt`、`wallMode`、`cornerMode`）、指令値、`samp3dLh.*`、`samp3dRng.*` | 25 Hz（`samp3d.poseDiv` = 2） |
| `on:tof64s0` … `on:tof64s7`（s0/s1/s2/s5/s6/s7） | 取得時刻 `vl53l8cx_t.rdyN/prvN/rdN/seqN` と 64 ゾーン `vl53l8cx_sN.d0` … `d63`（int16、mm、index = row × 8 + col） | 新しいフレームごとに 1 レコード（約 15 Hz） |
| `on:lhBs` | Lighthouse の 1 回の更新（基地局 1 台分）：EKF に入る生の角度 `lhSnap.raw<s>x/y`、較正済み角度 `cor<s>x/y`、Lighthouse 単体の位置 `x/y/z`（`posOk` = 1 のとき有効） | 基地局ごとの更新ごと（4 台で合計 約 200 Hz） |

**`samp3d.phase`（現在の状態）**

| 値 | 意味 |
|---|---|
| 0 | 地上（IDLE / WAIT_FOR_DECK / PREARM / ARMING） |
| 1 | 離陸中（SOFTSTART / RISE / DESCEND / HOVER / ADVANCE_INIT） |
| 2 | 直線区間 |
| 3 | 直線区間・壁沿いモード（壁に近い） |
| 4 | コーナー区間（90° 旋回中。`turnDir` +1 = 左、−1 = 右。`cornerCnt` = 離陸後のコーナー数） |
| 5 | 着陸中 |

`samp3d.inStraight` = 1 は、直線トンネル検出（壁の角度でヨーを固定している区間）。

**ToF の取得時刻（`vl53l8cx_t`、µs、`usecTimestamp()` の下位 32 bit）**

- `rdyN`：センサー N の新しいフレームを検出したポーリングの時刻。
- `prvN`：その 1 つ前のポーリングの時刻。測距の完了は `prvN` < t ≤ `rdyN`（幅は最大 33 ms）。
- `rdN`：64 ゾーンを配列にコピーし終えた時刻（≒ レコードのタイムスタンプ）。
- `seqN`：センサー内部のフレーム番号。1 つ飛んだらフレームの取りこぼし。
- 点群を世界座標にするときは、`(prvN + rdyN) / 2` を測距時刻とし、pose を補間するのがよい。

**Lighthouse（`lhSnap`）**

- `bs`：基地局（0〜3 = チャンネル 1〜4）、`mask`：両スイープがそろったセンサー（bit = センサー番号）。
- `raw<s>x/y`：EKF（method 1）に入る角度そのもの。V2 では較正前の V2 角度（較正は EKF の観測モデル内で行う）。
- `cor<s>x/y`：較正済みの角度（V1 形式に変換済み）。オフラインで姿勢推定するならこちらを使う。
- `x/y/z`：この基地局と、もう 1 台（4 センサーそろっていて `lighthouse.pairMs` = 25 ms 以内のもの）の交差ビームで求めた位置。EKF には入れていない、Lighthouse だけの位置。`pair` = 相手の基地局、`delta` = ビームのずれ [m]。
- 角度データは EKF に送るときの間引き（throttle）の前に記録している。

**書き込み量とバッファ**

- およそ 14 kB/s（ToF）+ 19 kB/s（Lighthouse）+ 5 kB/s（pose）。バッファは 8192 B。
- 取りこぼしの確認：ログを止めたときにコンソールに出る「書き込んだイベント数 / 要求されたイベント数」を見る。ToF の `seqN` の飛びでも分かる。
- 取りこぼすときは次の順に対処する。
  1. 起動時の `Free heap: … bytes` に余裕があれば、バッファを増やす。
  2. `on:lhBs` から `cor*` を外す（オフラインでは `raw*` と yaml の較正値から復元できる）。
  3. 記録するセンサーを減らす。

## 準備

1. Lighthouse のキャリブレーションを行う。
   - `tools/lighthouse/lh_geometry_calib.py` を使う。
   - **原点・X 軸・XY 平面は、トンネルの床と同じ面で取る。**
   - 理由：Kalman には Lighthouse の z と zrange（床からの高さ）の両方が入る。床が z = 0 になっていないと、2 つの測定が食い違う。
2. ビルドして書き込む。`app-config` で `CONFIG_DECK_LIGHTHOUSE=y` と `CONFIG_DECK_LIGHTHOUSE_AS_GROUNDTRUTH` を無効にしてある。
   - ToF は `app-config` で 8×8・センサ内部 15 Hz・SPI 読み出し 30 Hz（`CONFIG_VL53L8CX_8X8_READ_HZ=30`）・センサ s0/s1/s2/s5/s6/s7（`CONFIG_VL53L8CX_8X8_SENSOR_MASK=0x0E7`）に設定してある。
   - s8 は動かないので、ハンドトリガー・オーバーライド・天井張り付き検出は働かない。`vl53l8cx.s8` と `samp3dRng.s8` は 0 / 無効のまま。
   - s8 も使う場合はマスクを `0x1E7` にする。

```
make cf21bl_defconfig   # 初回のみ（このフォルダで）
make -j$(nproc)
make cload
```

3. このフォルダの `config.txt` を SD にコピーする。
4. 機体をトンネル内に置く。機首はトンネルの軸方向に向ける。
5. 電源を入れる。起動完了の 3 s 後に自動で開始し、flow deck と Lighthouse がそろったら Kalman をリセットして arm・離陸する。
   - 自動で飛ばしたくないときは、cfclient で `samp3d.autoStart` = 0 にしてから再起動ではなく、**書き込み前に `autoStart` の既定値を 0 にする**（パラメータは再起動で既定値に戻るため）。

**注意**

- **ハンドトリガー**（s8 を有効にした場合のみ）：電源投入時に s8 が透明パネルなどを 300 mm 以内に検出すると、すぐに離陸する。
  - トンネル内で電源を入れる場合は、先に `samp3d.handEn` = 0 にしてから `start` で開始する。
- **GroundTruth ビルド**：`CONFIG_DECK_LIGHTHOUSE_AS_GROUNDTRUTH=y`（feat#7 の GroundTruth 専用ビルド）にすると、Lighthouse は EKF に入らない。
  - このアプリは flow deck だけで飛び、Lighthouse のチェックは無効になる（ビルド時に warning が出る）。
- **`fanAlphaDeg`**：既定の 25° は 4×4 平均で較正した値。8×8 平均では、直線飛行のログ（`samp3d.wallPsi`）を見て再確認すること。

## 主なパラメータ

| group.name | 既定値 | 意味 |
|---|---|---|
| `samp3d.autoStart` / `autoStartS` | 1 / 3.0 | 起動完了から autoStartS 秒後に自動で開始（1 回だけ） |
| `samp3d.advanceS` | 30 | ADVANCE の時間 [s] |
| `samp3d.cruiseH` / `riseH` | 0.25 / 0.30 | 高さ（zrange 基準）[m] |
| `samp3d.vCruise` | 0.16 | 前進の最大速度 [m/s] |
| `samp3d.zMaxM` | 0.45 | h がこれを `zMaxS` 超えたら着陸 [m] |
| `samp3d.poseDiv` | 2 | pose を記録する間隔（2 = 25 Hz） |
| `samp3d.logRotS` | 0 | SD ファイルのローテーション間隔 [s]。0 = しない（切り替えの隙間で点群が途切れるため） |
| `samp3dLh.require` | 0 | 1 = Lighthouse がそろうまで離陸しない。0 = flow deck だけで離陸してよい |
| `samp3dLh.waitMs` | 2000 | 離陸前に Lighthouse を待つ最大時間 [ms] |
| `samp3dLh.minBs` | 2 | 必要な基地局の数 |
| `samp3dLh.lostMs` | 1000 | Lighthouse 喪失を判定する時間 [ms] |
| `samp3dLh.fenceEn` | 0 | ジオフェンス（Lighthouse 座標）を使う |

## ログ（`samp3dLh`）

| 変数 | 内容 |
|---|---|
| `h` | 高さ。zrange をチルト補正した値 [m]（−1 = 無効） |
| `hRef` | 指令した高さ [m] |
| `zOff` | estZ − h を平滑化した値 [m] |
| `lhOk` / `nBs` | Lighthouse が使えるか、`bsActive` の基地局数 |
| `lhFlight` | この飛行で Lighthouse を EKF に入れているか（1 = Lighthouse 飛行、0 = flow 飛行） |
| `advT` | ADVANCE に入ってからの時間 [s] |
| `startYaw` | 離陸時のヨー [deg] |
| `landWhy` | 着陸理由（上の表） |
