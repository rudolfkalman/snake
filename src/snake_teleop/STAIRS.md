# 中央階段（9段・30°）の昇降

`snake_controller` には、ワールド内の新階段 `new_stairs`（全9段・30°・幅 `0.620 m`・中心 `Y = 0.223 m`）を
5モジュール・10輪・4 lift 機体で自動昇降する閉ループ制御モードがあります。TF から得た各モジュールの
ワールド座標 $(x_i, y_i, z_i)$ に基づき、30° 上側包絡線追従・1モジュール限定段鼻クリアランス補正・
重力垂れ下がり補償・スタック自動脱出・差動レーン追従を組み合わせて走行します。

## 対象階段と機体仕様

- **機体（v2 モデル）**：5モジュール（`base_start_1`, `base1_1`, `base2_1`, `base3_1`, `base_end_1`）、10輪（半径 `0.040 m`）、合計質量 `5.00 kg`、
  lift 4軸（`lift_base`, `lift1..lift3`、可動範囲 `±1.5708 rad`、最大トルク `14.71 N·m`、150 kgf·cm DSSERVO）、
  モジュール間隔 `0.3125 m`（`steer` `0.1065 m` → `lift` `0.1165 m` → 次車軸 `0.0895 m`）、
  先頭固定回収機構（前方 `+0.171 m`、最低地上高 `11.1 mm`）＋Livox Mid-360（前方 `+0.194 m`）
- **階段（`world.sdf` の `new_stairs`）**：開始端 `X = -1.232025 m`、最上段背面 `X = 1.260000 m`、総高さ `1.417 m`
  - 1段目蹴上げ `0.137 m`、2〜9段目蹴上げ `0.160 m × 8`、1〜8段目踏面 `0.277128 m`（30°）、9段目踏面 `0.275 m`
  - 上段床（`X >= 1.260 m`）は高さ `1.400 m` であり、最上段（`1.417 m`）との `17 mm` 段差を通過する制御を組み込んでいます

## シミュレーションでの配置

上りは、先頭モジュール `base_end_1` を最下段へ向けます（既定スポーン値）。全モジュール車軸 $Y$ が階段中心 `0.223 m` に一致するよう、`spawn_y` は `0.223 m` を使用します。

```bash
ros2 launch snake_bringup snake_bringup.launch.py \
  spawn_x:=-2.90 spawn_y:=0.223 spawn_z:=0.02 spawn_yaw:=0.0
```

下りは機体を反転（`spawn_yaw:=3.14159`）し、先頭モジュール `base_end_1` を最上段側（`-X` 方向）へ向けます。

```bash
ros2 launch snake_bringup snake_bringup.launch.py \
  spawn_x:=2.85 spawn_y:=0.223 spawn_z:=1.42 spawn_yaw:=3.14159
```

開始時は全 `steer` を `0 rad` に保ってください。

## 開始と停止

DualSense では十字キー上が上り、十字キー下が下り、`△` が即時中断です。端末からも操作できます。

```bash
ros2 service call /snake/stairs/up std_srvs/srv/Trigger '{}'
ros2 service call /snake/stairs/down std_srvs/srv/Trigger '{}'
ros2 service call /snake/stairs/status std_srvs/srv/Trigger '{}'
ros2 service call /snake/stairs/cancel std_srvs/srv/Trigger '{}'
```

中断、過度なロール傾き（`max_roll_deg = 35°` 超過）、重大な関節追従エラー（`0.75 rad` 超過）、
または `90秒` のタイムアウト時は、全 wheel を直ちに `0 rad/s` にし、lift はその時点の角度を保持します。
`fault` 後は `/snake/stairs/cancel` を実行してから再開します。

## 閉ループ制御の流れ

### 上り（`UP_*` ステージ）
1. `Prepare`: 現在の lift 角から水平姿勢へ角速度制限付きで揃える。
2. `UP_approach`: 全輪接地で 1段目手前（`x_w4 >= -1.532 m`）まで接近する。
3. `UP_step1_lift`: 2段階・停止優先の `lift2 + lift3` 連携持ち上げを行う。まず `lift3 = -0.85, lift2 = -0.25` で先頭をカールさせて前方転倒を防ぎ、次に `lift2 = -1.00, lift3 = -0.10`（`ml2 <= -0.80` まで停止待機）で `mod 4` を `342.7 mm` まで持ち上げて1段目踏面へ乗せる。
4. `UP_step1_plant`: `mod 4` を1段目へ水平着地（`lift2 = -0.52, lift3 = +0.52`）させた後、`mod 3` 壁手前で `lift1 = -0.70, lift2 = +0.20`（`ml1 <= -0.50` まで停止待機）の2関節連携持ち上げを行い、`mod 3` を1段目、`mod 4` を2段目へ乗せる。
5. `UP_climb_wave`: 位置同期 30° 上側包絡線追従＋蠕動アーチ波（`{-a, +a, +a, -a}` による同位相腹突き解消）＋2関節連携段鼻クリアランス補正＋重力垂れ下がり補償＋2フェーズ微後退型スタック自動脱出（Anti-Stall）＋差動レーン追従で 2〜9段目を登る。
6. `UP_top_out`: 9段目から上段床（`17 mm` 下がり段差 `X = 1.260 m`）へ抜け、最後尾 `mod 0` が上段床に到達したら `Level` へ移行して全 lift を `0 rad` へ戻す。

### 下り（`DOWN_*` ステージ）
1. `DOWN_approach_17mm`: 上段床から前進し、`X = 1.260 m` の `17 mm` 上り段差を通過するモジュールを持ち上げる（先頭 `mod 4` の回収機構 `11.1 mm` クリアランス保護のため `wx4 ∈ [1.21, 1.48]` で `lift3 = -0.35`、後続は `-0.30`）。
2. `DOWN_step9_drop`: `mod 3` が9段目先端（`X = 0.985 m`）を `wx3 <= 0.90` まで水平のまま十分突き出させてから、`lift2 = +0.52 * t` で降下させつつ `lift3 = -0.45 * t` で先頭を水平保持して8段目・7段目へのノーズダイブを防ぐ。
3. `DOWN_descend_wave`: 後方遅延・直接角度関数（`mod 4` は `max_head_down_pitch = 0.08 rad` で水平保持）＋下り蠕動アーチ波（`descent_arch_amplitude = 0.65 rad`）＋2関節 Anti-Stall＋差動レーン追従（速度 `2.2 rad/s`）で 8〜1段目を下る。
4. `DOWN_exit_bottom`: 先頭 `mod 4` を水平に保ったまま地面（`Z = 0.0 m`）へ着地させ、最後尾 `mod 0` が地面到達後 `Level` で全 lift を `0 rad` に戻す。

TF が一時取得できない場合のみ開ループ `profile()` へフォールバックします。実行ログは `stair_log_dir`（既定 `/home/ubuntu/project/log`、失敗時 `log/`）へ `stair_run_{up|down}_YYYYMMDD_HHMMSS.log` として保存されます。

通常は `controller_lift:=true`（既定値）で起動します。`controller_lift:=false` にすると GUI 側へ lift topic の所有権が移り、階段サービスは開始しません。

## 実機で調整する前に

現在の URDF には駆動輪モータの最大トルク、減速比、最高回転数が入っていません。また、摩擦係数は初期推定値です。実機適用時は治具と非常停止を用意し、`stair_wheel_speed`・`stair_descent_wheel_speed` を低くして、実測した wheel 半径・摩擦・電流制限を反映してください。lift の堵転トルク（`14.71 N·m`）を連続使用可能なトルクとして扱わないでください。
