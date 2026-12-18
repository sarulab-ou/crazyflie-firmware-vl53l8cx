# app_cf_brushless_samp3d_tunnel_ver3

水平トンネルを **flow deck だけを EKF に入れて** 飛ばし、VL53L8CX の 8×8 点群（1 センサー 64 ゾーン）を microSD に記録する app layer。

- [`app_cf_brushless_samp3d_tunnel_lighthouse`](../app_cf_brushless_samp3d_tunnel_lighthouse) をもとにしている。ナビゲータ・状態遷移・離陸・高さ保持・着陸は同じ。
- Lighthouse deck は**載せておくだけ**。Lighthouse システム（ベースステーション）は使わない。
- **実機では未検証。**

## Lighthouse 版からの変更点

| | Lighthouse 版 | 本アプリ（ver3） |
|---|---|---|
| Lighthouse | ドライバあり。そろえば EKF に入れる | **ドライバをビルドしない**（`CONFIG_DECK_LIGHTHOUSE` 無効）。デッキは載っていても何もしない |
| EKF の入力 | Lighthouse（使えるとき）＋ flow deck | **flow deck だけ**（オプティカルフロー＋下向き zrange）。起動時に `motion.disable` = 0 にする |
| VL53L8CX（ToF） | ナビゲータ＋SD 記録 | 同じ。**EKF には入れない**（setpoint の決定と SD 記録だけに使う） |
| 離陸前 | Lighthouse を最大 2 s 待つ | flow deck だけ待つ |
| 着陸理由 7・8 | Lighthouse 喪失・ジオフェンス | **使わない**（番号はそのまま残してある） |
| SD 記録 | `lighthouse.*`、`lhSnap.*`（`on:lhBs`） | どちらも削除 |

ToF は 8×8 のまま（`app-config`：8×8、センサー内部 15 Hz、SPI 読み出し 30 Hz、センサー s0/s1/s2/s5/s6/s7 = マスク `0x0E7`）。

### 高さの保持（zrange で 25 cm）

- 高さは h = `range.zrange` × cos(roll) × cos(pitch)（`samp3dLh.zrTiltComp` = 1）。
- z の指令は `z_setpoint = zOff + h_ref`、`zOff = LPF(stateEstimate.z − h)`（τ = `samp3dLh.zOffTauS` = 0.5 s）。
- flow deck だけの EKF では z がもともと zrange に追従するので、`zOff` はほぼ 0 になる。動きを Lighthouse 版とそろえるため、この方式は残してある。
- zrange が無効な状態が `samp3dLh.zrLostS`（1 s）続いたら着陸する。着陸時のモーター停止も h で判定する。

### ヨー

- 離陸前に Kalman をリセットするので、離陸時のヨーはほぼ 0。
- 離陸時の機首方向（`samp3dLh.startYaw`）を、離陸・ホバー・着陸中に保持する。コーナーで向かう方位（startYaw + k×90°）の基準にもなる。
- **機体は機首をトンネルの軸方向に向けて置くこと。**
- flow deck だけなので、x / y / yaw は飛行時間とともにドリフトする（壁との距離はナビゲータが ToF で直接見ているので、トンネル内の飛行には影響しにくい）。

## 状態遷移（`samp3d.state`）

| # | 状態 | 内容 |
|---|---|---|
| 0 | IDLE | 起動から `samp3d.autoStartS` = 3 s 後に自動で開始（1 回だけ。`autoStart` = 0 で無効）。`samp3d.start` = 1 でも開始 |
| 1 | WAIT_FOR_DECK | flow deck を待つ（0.5 s 安定したら次へ）。待機中は 2 s ごとにコンソールに表示 |
| 2 | PREARM | 1 s 待ったあと Kalman をリセット |
| 3 | ARMING | `estResetMs`（1 s）経過かつ arm 済みになったら、離陸点 x/y と startYaw を記録し、SD ログを開始 |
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
| 7, 8 | 未使用（Lighthouse 版の Lighthouse 喪失・ジオフェンス） |
| 9 | zrange 喪失 |
| 10 | flow deck 喪失 |
| 11 | `start` = 0 |

**即時モーター停止**：オーバーライド（上 + 後ろ、または上 + 右に 100 mm 以内。s8 が有効なビルドのみ）、転倒（`sys.isTumbled` または 60° 超が 100 ms）、ADVANCE 中の接地（h < 6 cm が 1 s）。

## microSD

`config.txt`（イベント記録）または `config_manual.txt`（50 Hz 固定周期）を SD カードのルートに `config.txt` としてコピーする。

| イベント | 内容 | レート |
|---|---|---|
| `on:pose` | `stateEstimate.*`、`kalman.varPX/PY/PZ`、`range.zrange`、`samp3d.*`（状態・指令値など）、`samp3dLh.h/hRef/zOff/advT/landWhy`、`samp3dRng.*` | 25 Hz（`samp3d.poseDiv` = 2） |
| `on:tof64s0` … `on:tof64s7`（s0/s1/s2/s5/s6/s7） | 取得時刻 `vl53l8cx_t.rdyN/prvN/rdN/seqN` と 64 ゾーン `vl53l8cx_sN.d0` … `d63`（int16、mm、index = row × 8 + col） | 新しいフレームごと（約 15 Hz） |

- 書き込み量は約 14 kB/s（ToF）+ 5 kB/s（pose）。Lighthouse 版より約 19 kB/s 少ない。

### 着陸時・墜落時の保存

飛行が終わると、アプリがログファイルを閉じて保存する。uSD ドライバに `usd.logging` = 0 を送ると、ドライバはバッファに残ったデータを書き出し、CRC を付けてファイルを閉じる。

| きっかけ | ファイルを閉じるタイミング |
|---|---|
| 着陸完了（h < 4 cm、または着陸のタイムアウト） | `samp3d.usdLandTailMs`（300 ms）後 |
| 墜落（下の表） | `samp3d.usdCrashTailMs`（500 ms）後。衝突の瞬間とその直後もログに残すため |
| そのほかの理由で IDLE に戻った（arm のタイムアウト、`start` = 0 など） | すぐ |

**墜落とみなす条件**（`samp3d.crashWhy`）

| 値 | 内容 |
|---|---|
| 1 | オーバーライド（上 + 後ろ / 上 + 右に手をかざす） |
| 2 | 転倒（`sys.isTumbled`、または傾き 60° 超が 100 ms） |
| 3 | 飛行中に supervisor がモーターを止めた（supervisor 自身の転倒検知、cfclient の緊急停止、disarm など） |
| 4 | ADVANCE 中に床に落ちた（h < 6 cm が 1 s） |

- 墜落時は、モーターはすぐに止め、ログだけ 500 ms 続けてから閉じる。
- 閉じたあと、ドライバがファイルを閉じ終えたことを `usddeckFileSize()` で確認する。結果はコンソールの `uSD: log saved (… B)` と、次のログで分かる。

| ログ | 内容 |
|---|---|
| `samp3d.usdSave` | 0 = 未開始、1 = 記録中、2 = 閉じる待ち（tail）、3 = 閉じている途中、4 = **保存完了**、5 = `usdSaveToMs`（3 s）以内に閉じなかった |
| `samp3d.usdWhy` | 1 = 着陸、2 = 墜落、3 = そのほか |
| `samp3d.usdBytes` | 保存したファイルのサイズ [B] |

**注意**：ファイルを閉じる前に電源が切れると（墜落でバッテリーが外れた、閉じ終わる前に電源を切った）、そのファイルは壊れる。電源を切るのは `usdSave` = 4、またはコンソールに `log saved` が出てからにする。

### cfclient から飛ばしたとき

アプリが IDLE のまま cfclient で arm して飛ばした場合も、同じ仕組みでログを取って保存する（`samp3d.extLog` = 1、既定）。

| きっかけ | 動作 |
|---|---|
| cfclient から arm した（またはモーターが回り始めた） | 記録開始 |
| 転倒（`sys.isTumbled` / 傾き 60° 超）、supervisor のロック | 墜落として 500 ms 後に閉じる（`crashWhy` = 2 / 3） |
| 空中（h > `samp3d.extAirM` = 0.10 m）で disarm された（緊急停止など） | 墜落として 500 ms 後に閉じる（`crashWhy` = 3） |
| 床の上で disarm した、またはモーターがアイドルのまま 2 s（supervisor の `isFlying` が 0） | 着陸として 300 ms 後に閉じる |

- `samp3d.extFlight`：0 = なし、1 = arm 中（未離陸）、2 = 飛行中。
- arm したまま飛ばずに終わった場合も、disarm した時点で保存する。着陸後に arm したまま再離陸すると、新しいファイルになる。
- 墜落時、アプリはモーターを止めない（cfclient の飛行に手を出さない。転倒時は supervisor が止める）。
- cfclient から arm・飛行している間は、アプリのミッション（`start`、ハンドトリガー、autoStart）は開始しない。
- **変更点**：以前の IDLE は優先度 3 の停止 setpoint を出し続けていたため、cfclient の操縦（優先度 2）が効かなかった。今は IDLE に入ったときに 1 回だけ停止を送り、優先度を戻す。
- `vl53l8cx_t` の意味は Lighthouse 版の readme と同じ（測距時刻は `(prvN + rdyN) / 2`）。

## 準備

1. ビルドして書き込む（このフォルダで）。

```
make cf21bl_defconfig   # 初回のみ
make -j$(nproc)
make cload
```

   - `app-config` で `CONFIG_DECK_LIGHTHOUSE` を無効にしてある。有効にするとビルドエラーにしてある（Lighthouse のドライバがあると EKF に入ってしまうため）。
   - Lighthouse deck を載せたままでも動く。ドライバがないデッキは無視される。
2. `config.txt` を SD にコピーする。
3. 機体をトンネル内に置く。機首はトンネルの軸方向に向ける。
4. 電源を入れる。起動完了の 3 s 後に自動で開始し、flow deck がそろったら Kalman をリセットして arm・離陸する。
   - 自動で飛ばしたくないときは、**書き込み前に `autoStart` の既定値を 0 にする**（パラメータは再起動で既定値に戻るため）。

**注意**

- **ハンドトリガー**（s8 を有効にした場合のみ）：電源投入時に s8 が 300 mm 以内に何かを検出すると、すぐに離陸する。トンネル内で電源を入れる場合は `samp3d.handEn` = 0 にしてから `start` で開始する。
- **`fanAlphaDeg`**：既定の 25° は 4×4 平均で較正した値。8×8 平均では、直線飛行のログ（`samp3d.wallPsi`）を見て再確認すること。

## パラメータ・ログ

`samp3d.*`、`samp3dRng.*` は Lighthouse 版と同じ。`samp3dLh` グループは解析ツールとの互換のため名前を残してあり、高さ関係だけになっている。

| group.name | 既定値 | 意味 |
|---|---|---|
| `samp3dLh.zrTiltComp` | 1 | h にチルト補正をかける |
| `samp3dLh.zOffTauS` | 0.5 | zOff の時定数 [s] |
| `samp3dLh.zrLostS` | 1.0 | zrange 喪失で着陸するまでの時間 [s] |

| ログ `samp3dLh.*` | 内容 |
|---|---|
| `h` | 高さ。zrange をチルト補正した値 [m]（−1 = 無効） |
| `hRef` | 指令した高さ [m] |
| `zOff` | estZ − h を平滑化した値 [m] |
| `advT` | ADVANCE に入ってからの時間 [s] |
| `startYaw` | 離陸時のヨー [deg] |
| `landWhy` | 着陸理由（上の表） |
