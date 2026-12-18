# 5モジュール機体 × 新階段（9段・30°）自動階段昇降 実装設計書（指示書・Rev.2）

本設計書は、`/home/yu-rei/snake` における **5モジュール蛇型ロボット × 新階段 `new_stairs`（9段・30°・幅 0.620 m）** の Gazebo 物理シミュレーション自動昇降（上り・下り）を完走させるための **Rev.2 実装指示書（第1回 Gazebo 実走ログ反映版）** である。

---

## 1. 現状の整理（Rev.1 完了状況と第1回 Gazebo 実走ログ診断結果）

### 1.1 Rev.1 で完了済みの実装・検証
以下はすでに実装済みであり、Docker コンテナ `snake-ros2-1` 内での `colcon build`（全5パッケージ）および `colcon test --packages-select snake_teleop`（15 tests, 0 errors, 0 failures、`ament_uncrustify` 含む）に PASS している：
- `src/snake_teleop/include/snake_teleop/stair_gait.hpp`：5モジュール・9段・閉ループパラメータ群・`end_rolls_deg` 引数・内部状態メンバを追加済み。
- `src/snake_teleop/src/stair_gait.cpp`：閉ループ多段階ステートマシン・包絡線・差動レーン追従・重力垂れ下がり補償・Anti-Stall・ロール転倒フォルトの基本骨格を実装済み。
- `src/snake_teleop/src/snake_controller.cpp`：新 ROS パラメータ全露出、`end_rolls_deg` 受け渡し、35列 CSV ログ記録を実装済み。
- `src/snake_teleop/test/test_stair_gait.cpp`：11個の単体テストを実装済み。
- `src/snake_bringup/launch/snake_bringup.launch.py` / `snake_bringup_jsp.launch.py` / `src/snake_teleop/STAIRS.md`：更新済み。

### 1.2 第1回 Gazebo 実走ログから特定された2つの構造的不具合（要修正）

#### 不具合 A（上り）：`log/stair_run_up_20261217_064833.log`
- **現象**: `spawn_x:=-2.68` で開始。`t=1.527s` に `UP_step1_lift`（Stage 2）へ入ったが、`cl3 = -0.78 rad` 指令に対し `ml3` が `-0.01 -> -0.175 rad` しか上がらず、`x4 = -1.347 -> -1.359 m` で完全停滞。
- **物理的原因（100% 特定済み）**:
  1. `Prepare`（1.5s）終了時点で `x4 = -1.3474 m` に位置しており、`base_end_1` 前端（リンク原点から `+0.1150 m`）が **`X = -1.2324 m`** に達して 1段目蹴上げ壁（`X = -1.232025 m`）と接触していた。
  2. その状態で `UP_step1_lift` が先頭を持ち上げながら **同時に車輪を `w = 2.2 rad/s` で前進させた** ため、`base_end_1` 前端が壁に強く押し付けられ、壁面摩擦により `lift3`（`5.88 N·m`）が持ち上がれずロックした（実際、`t=2.03s` に一時的に `w = 0.0` になった瞬間だけ `ml3` が `-0.01 -> -0.04` へ持ち上がり、`w` 再開直後に再ロックした）。
  3. 同様に、階段途中のスタック時（Anti-Stall）でも車輪を前へ回したまま（`w > 0`）持ち上げようとすると壁押し付け摩擦でロックする。

#### 不具合 B（下り）：`log/stair_run_down_20261217_065002.log`
- **現象**: `spawn_x:=2.70` で開始。`DOWN_approach_17mm` で `17 mm` 段差を通過し `t=2.747s` に `DOWN_step9_drop` へ移行したが、`t=5.55s` 以降 `x=(2.217, 1.893, 1.568, 1.249, 0.920)`, `z=(1.510, 1.510, 1.512, 1.536, 1.452)`, `cl=[0, 0, -0.10, +0.52]` で完全停滞し空転し続けた。
- **物理的原因（100% 特定済み）**:
  1. `DOWN_step9_drop` が **`wx4 <= 1.05 m`**（`mod 4` がまだ 9段目踏面上にいる早すぎる位置）から `lift3` を `+0.52 rad` へ下げ始めたため、`mod 4` が 9段目を押して `mod 3` を持ち上げ、直後に **`base4` 後端（`-0.0467 m`）が `X = 0.994 m, Z = 1.413 m` で 9段目先端角（`X = 0.985 m, Z = 1.417 m`）に `-4.0 mm` 食い込んで腹突き（エッジ引っかかり）** を起こした。
  2. 同時に、`mod 3` が `x3 = 1.249 m` で `cl2 = -0.10 rad` を維持していたため `mod 3` のタイヤも 9段目から `25 mm` 宙に浮き、`mod 4` のタイヤも 8段目から `102 mm` 宙に浮いて空転した。
  3. さらに、既存の `DOWN_descend_wave` も `envelope_z_down(wx[i] - 0.16)` の **前方先読み** を使っていたため、後続モジュール（`mod 3, 2, 1, 0`）でも 9段目先端 `0.985 m` の手前で早すぎる下曲げによる腹突きが発生する構造だった。

### 1.3 流用する既存部品 vs Rev.2 で改修する部品
- **変更不要（そのまま維持）**:
  - `stair_gait.hpp` の定数・`StairGaitParameters` フィールド・`update()` シグネチャ・メンバ変数群（ヘッダ変更は最小または不要）。
  - `snake_controller.cpp` の TF 取得、JointState 処理、CSV ログ（35列）、ROS パラメータ宣言、サービス・Joy 排他。
- **Rev.2 で改修する箇所**:
  - `src/snake_teleop/src/stair_gait.cpp`：上り Stage 1〜3 の位置閾値と「持ち上げ優先の停止保持」、Anti-Stall の「微後退による壁摩擦解放」、下り Stage 1〜4 の「9段目先端クリア後の遅延曲げ（`wx <= 0.86 m`）」および直接角度関数 $\theta_{\text{down}}(x_w)$ への置き換え。
  - `src/snake_teleop/test/test_stair_gait.cpp`：Rev.2 の新挙動（停止持ち上げ・微後退 Anti-Stall・下り遅延曲げ）の検証追加。
  - `src/snake_bringup/launch/snake_bringup.launch.py` / `snake_bringup_jsp.launch.py` / `src/snake_teleop/STAIRS.md`：上りスポーン座標 `spawn_x := -2.85` への更新。

---

## 2. 全体の設計方針（Rev.2 改訂仕様）

### 2.1 URDF 符号規約・干渉制約（実測検証済み）
- **モジュール連結順**: `mod 0`（`base_start_1`, 尾部）→ `lift_base`（`lift[0]`）→ `mod 1` → `lift1`（`lift[1]`）→ `mod 2` → `lift2`（`lift[2]`）→ `mod 3` → `lift3`（`lift[3]`）→ `mod 4`（`base_end_1`, 先頭）。
- **`lift` 符号**: `lift < 0` で先頭側上げ、`lift > 0` で先頭側下げ。最大トルク `5.88 N·m`（1モジュール片持ち $\approx 3.06\text{ N}\cdot\text{m}$ は安全、2モジュール片持ち $\approx 9.49\text{ N}\cdot\text{m}$ は飽和）。
- **干渉境界**:
  - `base*_1` 前端はリンク原点から `+0.1150 m`（車輪中心 `+0.0133 m` より `+0.1017 m` 前方）、後端は `-0.0467 m`、底面クリアランス `28.9 mm`。
  - **上りの鉄則**: `base` 前端が蹴上げ壁に当たる前に（余裕を持って）持ち上げ、**持ち上げ完了までは車輪を前へ押し付けない**。
  - **下りの鉄則**: 凸角（9段目先端 `X = 0.985 m`）を跨ぐ際、`mod j+1` の車輪中心が **`wx <= 0.860 m`**（9段目先端より `125 mm` 突き出した位置）に達するまでは `lift_j = 0.0`（水平）を維持する。幾何検証の結果、`wx = 0.86 -> 0.76 m` で `0.0 -> +0.55 rad` へ曲げることで、全位置で `arm_pitch` クリアランス `>= +11.0 mm`、`base` 後端クリアランス `>= +46.1 mm` が保証される。

### 2.2 改訂後の制御設計（上り・下り）

#### 2.2.1 上り（Ascent）Rev.2 仕様
- **推奨スポーン座標（改訂）**:
  `spawn_x := -2.85`, `spawn_y := 0.1755`, `spawn_z := 0.08`, `spawn_yaw := 0.0`
  （`base_end_1` 原点 `-1.570 m`、前端 `-1.455 m` で 1段目壁 `-1.232025 m` まで **`223 mm`** の余裕を確保）
- **ステージ遷移と具体的数値**:
  1. **Stage 1 `UP_approach`**:
     - `target_lifts = {0, 0, 0, 0}`、`desired_wheel_speed = wheel_speed_rad_s`（`3.0 rad/s`）。
     - 遷移条件：`wheels[4].x_m >= stair_start_x_m - 0.27`（`-1.502 m`、前端が壁の `155 mm` 手前）で Stage 2 へ。
  2. **Stage 2 `UP_step1_lift`（壁摩擦ロック根絶のため「持ち上げ完了まで停止」を追加）**:
     - `target_lifts = {0.0, 0.0, 0.0, -0.82}`（$-47^\circ$、車輪底面高さ $0.181\text{ m} > 0.137\text{ m}$）。
     - **車輪速度の条件分岐**:
       ```cpp
       const double head_lift_actual =
         measured_lifts_rad.has_value() ? (*measured_lifts_rad)[3] : lift_targets_rad_[3];
       const bool head_raised = (head_lift_actual <= -0.58);
       desired_wheel_speed = head_raised ? std::min(parameters_.wheel_speed_rad_s, 2.2) : 0.0;
       ```
       ※まず平地上で確実に `ml3 <= -0.58 rad` まで持ち上げてから前進を開始する。
     - 遷移条件：`wheels[4].x_m >= stair_start_x_m + 0.085`（`-1.147 m`、1段目踏面上に `85 mm` 進入）かつ `wheels[4].z_m >= 0.170` で Stage 3 へ。
  3. **Stage 3 `UP_step1_plant`（`mod 4` 着地 → `mod 3` 壁手前で安全ランプ形成）**:
     - `wheels[3].x_m < stair_start_x_m - 0.165`（`-1.397 m`、`base3` 前端が壁まで `65 mm` 以上手前）の間：
       `target_lifts = {0.0, 0.0, 0.0, 0.05}` として `mod 4` を 1段目踏面にソフト着地させ、`desired_wheel_speed = std::min(parameters_.wheel_speed_rad_s, 2.0)` で前進。
     - `wheels[3].x_m >= stair_start_x_m - 0.165` に達したら：
       `target_lifts = {0.0, -0.26, -0.35, 0.09}` へ移行する。この際、`ml2 > -0.20`（まだ `mod 3` が持ち上がり切っていない）の間は **`desired_wheel_speed = 0.0`**（壁に押し付けない）、`ml2 <= -0.20`（あるいは `stage_elapsed_s_ > 1.8`）で `desired_wheel_speed = std::min(parameters_.wheel_speed_rad_s, 2.2)` で前進する。
     - 遷移条件：`wheels[3].x_m >= stair_start_x_m + 0.020`（`-1.212 m`）かつ `wheels[3].z_m >= 0.165` で Stage 4 へ。
  4. **Stage 4 `UP_climb_wave` & Stage 5 `UP_top_out`**:
     - 基本包絡線追従・1モジュール限定段鼻クリアランス・重力垂れ下がり補償は Rev.1 通り維持する。
     - **Anti-Stall Recovery（2フェーズ微後退脱出パルスへ強化）**:
       スタック検知（`current_wheel_cmd_rad_s_ > 0.5 && forward_vx < stall_speed_threshold_m_s` が `stall_detect_time_s = 0.60 s` 継続）時に `recovery_remaining_s_ = stall_recovery_duration_s`（`0.80 s`）を起動する：
       - **前半（`recovery_remaining_s_ > 0.50 * stall_recovery_duration_s`、最初の `0.40 s`）**：
         車輪を **微後退 `desired_wheel_speed = -0.6 rad/s`** にして壁押し付け摩擦を完全に解放しつつ、対象モジュール `idx` へ `target_lifts[idx - 1] -= 0.38`、`target_lifts[idx] += 0.28` を与える。
       - **後半（残り `0.40 s`）**：
         持ち上げた姿勢を保ったまま `desired_wheel_speed = parameters_.wheel_speed_rad_s` で前進して段鼻を乗り越える。
     - 完了条件（Stage 5）：`wheels[0].x_m >= stair_top_back_x_m + 0.06`（`1.320 m`）かつ `wheels[0].z_m >= upper_floor_z_m + 0.025`（`1.425 m`）で `Level` へ。

#### 2.2.2 下り（Descent）Rev.2 仕様
- **推奨スポーン座標（変更なし）**:
  `spawn_x := 2.70`, `spawn_y := 0.2705`, `spawn_z := 1.48`, `spawn_yaw := 3.14159`
- **後方遅延・直接角度関数 $\theta_{\text{down}}(x_w)$（腹突き・鼻先突き刺し両方を根絶）**:
  9段目先端 `x_nose8 = stair_start_x_m + riser_positions_m.back()`（`0.985 m`）、1段目先端 `x_nose0 = stair_start_x_m`（`-1.232025 m`）、階段斜度 `slope_rad = std::atan((total_height - h0) / (x_nose8 - x_nose0))`（`0.523599 rad` = $30.0^\circ$）として：
  $$\theta_{\text{down}}(x_w) = \begin{cases} 0.0, & x_w \ge x_{\text{nose},8} - 0.125 \quad (= 0.860) \\ +\text{slope\_rad} \cdot S\!\left(\frac{(x_{\text{nose},8} - 0.125) - x_w}{0.200}\right), & x_{\text{nose},8} - 0.325 \le x_w < x_{\text{nose},8} - 0.125 \quad ([0.660, 0.860]) \\ +\text{slope\_rad}, & x_{\text{nose},0} + 0.132 \le x_w < x_{\text{nose},8} - 0.325 \quad ([-1.100, 0.660]) \\ +\text{slope\_rad} \cdot \left(1.0 - S\!\left(\frac{(x_{\text{nose},0} + 0.132) - x_w}{0.240}\right)\right), & x_{\text{nose},0} - 0.108 \le x_w < x_{\text{nose},0} + 0.132 \quad ([-1.340, -1.100]) \\ 0.0, & x_w < x_{\text{nose},0} - 0.108 \quad (< -1.340) \end{cases}$$
- **ステージ遷移と具体的数値**:
  1. **Stage 1 `DOWN_approach_17mm`**:
     - `target_lifts = {0, 0, 0, 0}`。`17 mm` 上り段差通過帯 `wheels[j + 1].x_m >= 1.24 && wheels[j + 1].x_m <= 1.36` のみ `target_lifts[j] = (j == 3) ? -0.14 : -0.10`（`1.24` を通過したら即 `0.0` に戻す）。
     - `desired_wheel_speed = parameters_.descent_wheel_speed_rad_s`（`2.2 rad/s`）。
     - 遷移条件：`wheels[4].x_m <= 1.18 && wheels[4].z_m >= 1.445` で Stage 2 へ。
  2. **Stage 2 `DOWN_step9_drop`（遅延曲げにより9段目角の腹突きを根絶）**:
     - `target_lifts = {0, 0, 0, 0}`。
     - 後続 `j < 3` の `17 mm` 軽微持ち上げは `wheels[j + 1].x_m >= 1.25 && wheels[j + 1].x_m <= 1.35 && wheels[4].x_m > 0.90` の間だけ適用し、`wheels[4].x_m <= 0.90` になったら `mod 3` 接地を最優先するため `target_lifts[2] = 0.0` にする。
     - **`lift3` の遅延下げ**:
       - `wheels[4].x_m > 0.86` の間は **`target_lifts[3] = 0.0`**（水平保持で 9段目先端から `125 mm` 突き出させる）。
       - `wheels[4].x_m <= 0.86` になって初めて `t = clamp((0.86 - wheels[4].x_m) / 0.10, 0.0, 1.0)` で `target_lifts[3] = 0.55 * t` へ下げる。
     - Stage 2 でもスタック検知（`forward_vx < stall_speed_threshold_m_s` が `stall_detect_time_s` 継続）が起きた場合、`recovery_remaining_s_` を起動して `target_lifts[3] -= 0.25` で腹突きを即時解除する。
     - 遷移条件：`(wheels[4].x_m <= 0.78 && wheels[4].z_m <= 1.38) || (wheels[4].x_m <= 0.74)` で Stage 3 へ。
  3. **Stage 3 `DOWN_descend_wave` & Stage 4 `DOWN_exit_bottom`**:
     - 各モジュール $i$ の目標ピッチを上記 $\theta_{\text{down}}(\text{wheels}[i].x\_m)$ で直接計算し、`target_lifts[j] = clamp_symmetric(theta_des[j+1] - theta_des[j], max_lift_angle_rad)` とする。
     - 後続 `j < 3` の `17 mm` 段差通過（`wheels[j + 1].x_m >= 1.25 && wheels[j + 1].x_m <= 1.35`）のみ `-0.08` 以下に軽く補正。
     - 下り Anti-Stall（腹突き解除）：`recovery_remaining_s_ > 0.0` の間、凸角最近傍の `idx` に対し `target_lifts[idx - 1] -= 0.25` を適用し、前半 `0.25 s` は速度を `1.0 rad/s` に落として腹を浮かせる。
     - Stage 3 → Stage 4 遷移：`wheels[4].x_m <= stair_start_x_m + 0.05`（`-1.182 m`）。
     - 完了条件（Stage 4）：`wheels[0].x_m <= stair_start_x_m - 0.08`（`-1.312 m`）かつ `wheels[0].z_m <= 0.085` で `Level` へ。

#### 2.2.3 `apply_lane_tracking()` の微後退対応
- `forward_wheel_speed_rad_s < 0.0` のとき（上り Anti-Stall 前半の `-0.6 rad/s` 微後退時）は差動レーン補正をかけず、そのまま `return command(forward_wheel_speed_rad_s);` を返す（`== 0.0` のときは `command(0.0)`、`> 0.0` のときは従来通り差動レーン追従）。
- `ramp_wheel_speed()` は符号を跨ぐ場合も `wheel_decel_rad_s2`（`25.0 rad/s^2`）で素早く減速・反転できるようにする（`delta >= 0.0` かつ `target > 0` は accel、減速・反転は decel）。

---

## 3. Rev.2 実装タスクリスト（ステップ順）

**必ず Step R1 から順番に** 1ステップずつ実装・検証 PASS させてから次へ進むこと。命名規則・型定義・ROS パラメータ名・CSV 35列フォーマットは変更しないこと。

---

### Step R1: `stair_gait.cpp` の Rev.2 制御ロジック反映
1. **対象ファイル・箇所**:
   - `src/snake_teleop/src/stair_gait.cpp`（`apply_lane_tracking`, `ramp_wheel_speed`, `update_closed_loop`、および必要に応じてファイル内無名名前空間の `theta_down_at_x` ヘルパ）
   - ※ `stair_gait.hpp` の公開シグネチャ・パラメータ名・メンバ変数は変更しないこと。
2. **具体的な変更内容**:
   - `apply_lane_tracking()`：
     ```cpp
     if (forward_wheel_speed_rad_s < 0.0) {
       return command(forward_wheel_speed_rad_s);
     }
     if (forward_wheel_speed_rad_s == 0.0) {
       return command(0.0);
     }
     ```
   - `ramp_wheel_speed()`：
     `target_speed_rad_s` へ向かう際、絶対値が増える（加速）ときは `wheel_accel_rad_s2 * dt_s`、絶対値が減るまたは符号反転する（減速）ときは `wheel_decel_rad_s2 * dt_s` を使う。
   - 上り `update_closed_loop()`：
     - Stage 1 (`UP_approach`): `wheels[4].x_m >= parameters_.stair_start_x_m - 0.27` で Stage 2 へ。
     - Stage 2 (`UP_step1_lift`): `target_lifts = {0.0, 0.0, 0.0, -0.82}`。`head_lift_actual <= -0.58` になるまで `desired_wheel_speed = 0.0`、達成後 `std::min(parameters_.wheel_speed_rad_s, 2.2)`。遷移は `wheels[4].x_m >= parameters_.stair_start_x_m + 0.085 && wheels[4].z_m >= 0.170`。
     - Stage 3 (`UP_step1_plant`): `wheels[3].x_m < parameters_.stair_start_x_m - 0.165` では `{0.0, 0.0, 0.0, 0.05}`・速度 `std::min(wheel_speed, 2.0)`。それ以降は `{0.0, -0.26, -0.35, 0.09}` とし、`ml2 > -0.20 && stage_elapsed_s_ < 1.8` の間 `desired_wheel_speed = 0.0`、その後 `std::min(wheel_speed, 2.2)`。遷移は `wheels[3].x_m >= parameters_.stair_start_x_m + 0.020 && wheels[3].z_m >= 0.165`。
     - Stage 4/5 (`UP_climb_wave` / `UP_top_out`): Anti-Stall Recovery 発動時、前半 `recovery_remaining_s_ > 0.5 * parameters_.stall_recovery_duration_s` で `desired_wheel_speed = -0.6`（微後退して壁摩擦解放＋対象モジュール持ち上げ）、後半は通常前進。
   - 下り `update_closed_loop()`：
     - Stage 1 (`DOWN_approach_17mm`): `17 mm` 持ち上げ帯を `wheels[j + 1].x_m >= 1.24 && wheels[j + 1].x_m <= 1.36` に限定。
     - Stage 2 (`DOWN_step9_drop`):
       - `wheels[4].x_m > 0.86` の間は `target_lifts[3] = 0.0`。
       - `wheels[4].x_m <= 0.86` で `t = std::clamp((0.86 - wheels[4].x_m) / 0.10, 0.0, 1.0); target_lifts[3] = 0.55 * t;`。
       - 後続 `j < 3` の `-0.10` は `wheels[j + 1].x_m >= 1.25 && wheels[j + 1].x_m <= 1.35 && wheels[4].x_m > 0.90` の間のみ。
       - Stage 2 でもスタック検知（`current_wheel_cmd_rad_s_ > 0.5 && forward_vx < stall_speed_threshold_m_s`）を行い、発動時は `target_lifts[3] -= 0.25`。
       - 遷移条件：`(wheels[4].x_m <= 0.78 && wheels[4].z_m <= 1.38) || (wheels[4].x_m <= 0.74)` で Stage 3 へ。
     - Stage 3/4 (`DOWN_descend_wave` / `DOWN_exit_bottom`):
       - セクション 2.2.2 の直接角度関数 $\theta_{\text{down}}(x_w)$（`x_nose8 - 0.125` 〜 `x_nose8 - 0.325` で `0 -> +slope_rad`、`x_nose0 + 0.132` 〜 `x_nose0 - 0.108` で `+slope_rad -> 0`）を用いて `theta_des[i]` を計算する。
       - Anti-Stall 時は `target_lifts[idx - 1] -= 0.25`、かつ前半 `0.25 s` は速度を `1.0 rad/s` へ減速。
3. **エッジケース・注意点**:
   - `ament_uncrustify`（1行100文字以内・インデント2スペース）を遵守すること。
   - `UP_step1_lift` で `measured_lifts_rad == std::nullopt` のときも `lift_targets_rad_[3] <= -0.58` で前進できるようにフォールバックすること。
   - `UP_step1_plant` の `ml2` 参照も同様に `measured_lifts_rad.has_value() ? (*measured_lifts_rad)[2] : lift_targets_rad_[2]` とすること。
4. **完了条件と検証コマンド**:
   ```bash
   cd /home/yu-rei/snake && g++ -std=c++17 -Wall -Wextra -Wpedantic -Isrc/snake_teleop/include -c src/snake_teleop/src/stair_gait.cpp -o /tmp/stair_gait.o && rm /tmp/stair_gait.o
   ```

---

### Step R2: 単体テストの更新と `colcon test` 全 PASS
1. **対象ファイル・箇所**:
   - `src/snake_teleop/test/test_stair_gait.cpp`
2. **具体的な変更内容**:
   - `test_slew_rate_is_limited()` と `test_closed_loop_up_completes_without_double_cantilever()` の初期開始位置を新スポーン `-2.85` 相当（`UP_approach` を確実に経由する `-2.90` 等）へ合わせる。
   - 新テスト項目を追加（または既存テスト内にアサーション追加）：
     1. **`UP_step1_lift` の停止持ち上げ検証**：`ml3 = 0.0`（未上昇）の間は `wheel_speed_rad_s == 0.0` となり、`ml3 = -0.60` を与えた後に `wheel_speed_rad_s > 0.0` となること。
     2. **上り Anti-Stall 微後退検証**：Stage 4 でスタックさせた直後、`wheel_speed_rad_s < 0.0`（微後退）かつ持ち上げパルスが発生すること。
     3. **下り `DOWN_step9_drop` 遅延曲げ検証**：`wx4 = 0.92`（9段目角直後）では `cl3 == 0.0`（水平保持）であり、`wx4 = 0.80` へ進んで初めて `cl3 > 0.0` となること。
3. **エッジケース・注意点**:
   - `test_closed_loop_up_completes_without_double_cantilever()` の擬似物理ループ内で `UP_step1_lift` / `UP_step1_plant` の停止持ち上げ中に `cmd.lift_positions_rad` を次ステップの `measured` として渡していれば自動で `ml3 <= -0.58` を満たして前進する。
   - `ament_uncrustify`（行長100文字以内）を守ること。
4. **完了条件と検証コマンド**:
   ```bash
   cd /home/yu-rei/snake && g++ -std=c++17 -Wall -Wextra -Wpedantic -Isrc/snake_teleop/include src/snake_teleop/src/stair_gait.cpp src/snake_teleop/test/test_stair_gait.cpp -o /tmp/test_stair_gait && /tmp/test_stair_gait && rm /tmp/test_stair_gait
   docker exec snake-ros2-1 bash -c "cd /home/ubuntu/project && source /opt/ros/jazzy/setup.bash && colcon build --packages-select snake_teleop && colcon test --packages-select snake_teleop && colcon test-result --verbose"
   ```
   ※ `Summary: ... 0 errors, 0 failures` であること。

---

### Step R3: Launch スポーン座標・ドキュメントの更新と全体ビルド
1. **対象ファイル・箇所**:
   - `src/snake_bringup/launch/snake_bringup.launch.py`（L82: `spawn_x` の `default_value` を `'-2.85'` へ）
   - `src/snake_bringup/launch/snake_bringup_jsp.launch.py`（L102: `spawn_x` の `default_value` を `'-2.85'` へ）
   - `src/snake_teleop/STAIRS.md`（上りスポーン例 `spawn_x:=-2.85` と Rev.2 挙動の反映）
2. **具体的な変更内容**:
   - 上記3箇所の `spawn_x` を `-2.68` から `-2.85` へ更新する。
3. **完了条件と検証コマンド**:
   ```bash
   docker exec snake-ros2-1 bash -c "cd /home/ubuntu/project && source /opt/ros/jazzy/setup.bash && colcon build"
   ```

---

### Step R4: Gazebo 実走検証（上り・下り）および失敗時ログ診断プロトコル

#### R4.1 実行上の注意（Docker コンテナ `snake-ros2-1`）
- ビルド・Gazebo 起動・サービス呼び出しはすべて `docker exec snake-ros2-1 bash -c "..."` で実行する。
- プロセス終了時は `pkill -f 'gz sim'` が自身の bash 文字列に一致して終了コード 143 になるのを防ぐため、必ず `pkill -INT -x ros2 || true; pkill -f '[g]z sim' || true` を使用する。

#### R4.2 上り実走手順
1. 起動（`IsDaemon: true`）：
   ```bash
   docker exec snake-ros2-1 bash -c "cd /home/ubuntu/project && source /opt/ros/jazzy/setup.bash && source install/setup.bash && ros2 launch snake_bringup snake_bringup.launch.py spawn_x:=-2.85 spawn_y:=0.1755 spawn_z:=0.08 spawn_yaw:=0.0"
   ```
2. 起動完了後（`/joint_states_sim` 応答確認後）にサービス呼び出し：
   ```bash
   docker exec snake-ros2-1 bash -c "source /opt/ros/jazzy/setup.bash && ros2 topic echo /joint_states_sim --once --no-arr && ros2 service call /snake/stairs/up std_srvs/srv/Trigger '{}'"
   ```
3. `schedule`（20〜30秒間隔）で `/snake/stairs/status` とログ末尾を確認し、`phase=complete`・`phase=fault`・または明確な長期スタック（15秒以上 `x` が `0.02 m` 未満の変化）を確認したら Gazebo を停止する。

#### R4.3 下り実走手順
1. 上りの Gazebo プロセスが完全に停止していることを確認（`pgrep -af 'ros2|gz sim|snake_controller'`）。
2. 下り起動（`IsDaemon: true`）：
   ```bash
   docker exec snake-ros2-1 bash -c "cd /home/ubuntu/project && source /opt/ros/jazzy/setup.bash && source install/setup.bash && ros2 launch snake_bringup snake_bringup.launch.py spawn_x:=2.70 spawn_y:=0.2705 spawn_z:=1.48 spawn_yaw:=3.14159"
   ```
3. `/joint_states_sim` 応答確認後に `/snake/stairs/down` を実行し、同様に完走または停止条件まで監視して Gazebo を停止する。

#### R4.4 成功判定基準（厳守）
最新ログ `log/stair_run_{up|down}_*.log` において以下をすべて満たすこと：
1. `# END note=complete phase=complete`（`t_seq < 90.0 s`、fault なし）。
2. 全行で `|roll0_deg| < 25.0` かつ `|roll4_deg| < 25.0`。
3. **上り**: 最終行 `x0 >= 1.30`, `z0 >= 1.43`, `z4 >= 1.43`、かつ全 `|ml0..ml3| < 0.15 rad`。
4. **下り**: 最終行 `x0 <= -1.28`, `z0 <= 0.13`, `z4 <= 0.13`、かつ全 `|ml0..ml3| < 0.15 rad`。

#### R4.5 失敗時ログ診断＆報告停止ルール（Hydrogen 厳守）
万一、上り・下りのいずれかで完走できなかった場合、**闇雲にコードや数値を書き換えて再試行してはならない**。必ず以下の診断スクリプトで最新ログを抽出し、**詰まった時刻・ステージ・全5モジュールの `x/z`・指令角 vs 実測角の乖離・車輪速度・ロール角** をまとめてユーザーに報告して停止すること。

```bash
cd /home/yu-rei/snake && python3 - <<'EOF'
import glob, os

logs = sorted(glob.glob("log/stair_run_*.log"), key=os.path.getmtime)
for path in logs[-2:]:
    print("=== ANALYZING:", path)
    rows = []
    with open(path) as f:
        for line in f:
            if line.startswith("#"):
                print("FOOTER:", line.strip())
            elif not line.startswith("t_seq"):
                rows.append(line.strip().split(","))
    print(f"Total rows: {len(rows)}")
    if rows:
        prev = None
        for c in rows:
            st = (c[2], c[3], c[4])
            if st != prev:
                print(f"  t={c[0]:>6s} {c[2]:8s} [{c[3]}] {c[4]:20s} x=({c[19]},{c[22]},{c[25]},{c[28]},{c[31]}) z=({c[21]},{c[24]},{c[27]},{c[30]},{c[33]})")
                prev = st
        max_roll = max(max(abs(float(c[9])), abs(float(c[10]))) for c in rows if c[6] == "1")
        max_jerr = max(max(abs(float(c[11+i]) - float(c[15+i])) for i in range(4)) for c in rows)
        print(f"Max |roll| = {max_roll:.2f} deg, Max |cl - ml| = {max_jerr:.3f} rad")
        print("Last 5 rows:")
        for c in rows[-5:]:
            errs = [round(float(c[11+i]) - float(c[15+i]), 3) for i in range(4)]
            print(f"  t={c[0]} stage={c[4]} tf={c[6]} w=({c[7]},{c[8]}) jerr={errs} x0={c[19]} x4={c[31]} z0={c[21]} z4={c[33]}")
EOF
```
