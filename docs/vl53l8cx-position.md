# VL53L8CX センサの取り付け位置と向き

出典: `docs/sensors_position.pdf` (Mounting Position and Orientation of Each Sensor)

## 座標系と角度の定義

[Bitcraze の Crazyflie 2.x 座標系](https://www.bitcraze.io/documentation/system/platform/cf2-coordinate-system/) に従う。

- 機体座標系は右手系で、**x: 前方、y: 左、z: 上**。位置の単位は mm。
- **yaw (ψ)**: z 軸まわり。正 = 光軸が左を向く (+x から +y へ回る向き)。
- **pitch (θ)**: y 軸まわり。正 = 光軸が上を向く (Bitcraze の Euler 角の定義。`stabilizer.pitch` と同じ符号)。
- **roll**: 全センサ 0。

光軸の単位ベクトルは

```
d = (cos θ · cos ψ,  cos θ · sin ψ,  sin θ)
```

**注意 (pitch の符号)**: 上の θ は「機首上げが正」の Euler 角であり、y 軸まわりの右手回転
(`R_y(θ)`、機首下げが正) とは符号が逆。回転行列を `R_z(ψ)·R_y(θ)` の形で組む実装では
**`-θ` を渡す**こと (Bitcraze の座標系ページにも "negate the pitch when converting" とある)。

## 一覧

| センサ | x [mm] | y [mm] | z [mm] | yaw ψ [deg] | pitch θ [deg] | 光軸の向き |
|---|---|---|---|---|---|---|
| S0 | 56.6 | 9.5 | 0.0 | 22.5 | 0 | 前方左 |
| S1 | 59.2 | 0.0 | 0.0 | 0 | 0 | 前 |
| S2 | 56.6 | -9.5 | 0.0 | -22.5 | 0 | 前方右 |
| S3 | 56.6 | 0.0 | 9.5 | 0 | 22.5 | 前方上 |
| S4 | 56.6 | 0.0 | -9.5 | 0 | -22.5 | 前方下 |
| S5 | 0.0 | 21.7 | 0.0 | 90 | 0 | 左 |
| S6 | 0.0 | -21.7 | 0.0 | -90 | 0 | 右 |
| S7 | -59.2 | 0.0 | 0.0 | 180 | 0 | 後 |
| S8 | -2.0 | 0.0 | 4.2 | 0 | 90 | 上 |
| S9 | 28.5 | 0.0 | -4.2 | 0 | -90 | 下 |
| S10 | -37.5 | 0.0 | -4.2 | 0 | -90 | 下 |

## 各センサ

### sensor0
- x: 56.6
- y: 9.5
- z: 0.0
- Yaw: 22.5
- pitch: 0
- roll: 0
- 光軸: 前方左

### sensor1
- x: 59.2
- y: 0.0
- z: 0.0
- Yaw: 0
- pitch: 0
- roll: 0
- 光軸: 前

### sensor2
- x: 56.6
- y: -9.5
- z: 0.0
- Yaw: -22.5
- pitch: 0
- roll: 0
- 光軸: 前方右

### sensor3
- x: 56.6
- y: 0.0
- z: 9.5
- Yaw: 0
- pitch: 22.5
- roll: 0
- 光軸: 前方上

### sensor4
- x: 56.6
- y: 0.0
- z: -9.5
- Yaw: 0
- pitch: -22.5
- roll: 0
- 光軸: 前方下

### sensor5
- x: 0.0
- y: 21.7
- z: 0.0
- Yaw: 90
- pitch: 0
- roll: 0
- 光軸: 左

### sensor6
- x: 0.0
- y: -21.7
- z: 0.0
- Yaw: -90
- pitch: 0
- roll: 0
- 光軸: 右

### sensor7
- x: -59.2
- y: 0.0
- z: 0.0
- Yaw: 180
- pitch: 0
- roll: 0
- 光軸: 後

### sensor8
- x: -2.0
- y: 0.0
- z: 4.2
- Yaw: 0
- pitch: 90
- roll: 0
- 光軸: 上

### sensor9
- x: 28.5
- y: 0.0
- z: -4.2
- Yaw: 0
- pitch: -90
- roll: 0
- 光軸: 下

### sensor10
- x: -37.5
- y: 0.0
- z: -4.2
- Yaw: 0
- pitch: -90
- roll: 0
- 光軸: 下
