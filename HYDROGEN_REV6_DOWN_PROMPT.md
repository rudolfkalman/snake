# Gemini 4 Hydrogen 実装指示書（v2 自動階段昇降 Rev.6：下り真っ直ぐ滑降・Straight-Glide 仕様）

あなたは `/home/yu-rei/snake` の実装担当です。今回は **下り（Descent）の完走に集中** し、Rev.5 で横転・前進ロックの原因となった「階段途中での先頭反り返り＋大振幅アーチ波」を廃止して、**「なるべく真っ直ぐ（`lift = 0`）を維持して 30° 斜面を滑り降り、上端進入と最下段着地だけ最小限に曲げる（Straight-Glide）」** 方式へ移行します。

> **厳守ルール**
> - 各ステップの検証コマンド（`g++` 単体テスト・Docker `snake-ros2-1` 内 `colcon test` / `colcon build`）が **0 errors, 0 failures** で PASS してから次ステップへ進むこと。
> - **上り（`direction_ == StairDirection::Up`）のロジックや `snake.xacro` は一切変更しないこと**（待機ドリフト `0.00 mm/s` と協調ステア型レーン追従を維持する）。
> - Step G3 完了後、Step G4 の下り実走手順をユーザーへ案内して実走結果を待つこと。

---

## 1. 現状の整理（Rev.5 実走結果と物理検証）

### 1.1 Rev.5 ログ（`stair_run_down_20261218_013910.log`）の停止・横転原因
- `t = 0.0 → 15.27 s`（`17 mm` 段差〜9段目進入）までは `roll = 0.0°`, `y = 0.223 m` で完全に正常だった。
- `t = 15.37 s`（`DOWN_descend_wave` 移行直後）から以下3つが連鎖して `x4 = 0.34 m` で停止し、`t = 68.5 s` で横転（`roll = -69.9°`）した：
  1. **階段途中での先頭反り返り**：`max_head_down_pitch_rad = 0.08` により 30° 斜面上で `lift3 = -0.44 〜 -1.36 rad` と V 字に折れ、7段目段鼻（`x = 0.431 m`）に引っかかって前進ロックした。
  2. **大振幅アーチ波（`0.80 rad`）＋ Anti-Stall（`±0.45 rad`）**：`cl = (-0.92, +1.19, +1.27, -1.36)` まで激しく折れ曲がり、機体が縮んで先頭が後ろ（`+X`）へ引き戻されるとともに中央 `z2` が `1.56 m` まで浮いて重心が上がり横転した。
  3. **Stage 2 終端の `lift3 = -0.45 * t`**：Stage 2 時点から先頭反り返りが始まっていた。

### 1.2 「真っ直ぐ滑降（Straight-Glide）」の物理的根拠
- `snake.xacro` の本体摩擦係数 `plastic_friction = 0.50 < tan(30°) = 0.5774` のため、真っ直ぐ（全 `lift = 0`）で 30° 斜面に乗れば、腹が段鼻に触れても重力成分（`24.5 N`）が静止摩擦（`21.2 N`）を上回り滑らかに滑り降りる。
- タイヤ摩擦 `0.90 > tan(30°)` とピッチ位相差（`0.3125 m` vs 段鼻 `0.320 m`）により、常時複数輪が接地して車輪指令 `w_cmd` で定速制御できる。
- 重心が最も低く、ロール安定性が最大になる。

---

## 2. 全体の設計方針（Rev.6 Straight-Glide 仕様）

1. **階段途中は完全真っ直ぐ（`cl = {0, 0, 0, 0}`）**：
   - `descent_arch_amplitude_rad = 0.0`（大振幅アーチ波を無効化）。
   - `max_head_down_pitch_rad = 0.60`（34.4° > 30°。ROS パラメータ互換性を維持しつつ階段途中での先頭反り返りを解除）。
2. **Stage 2（`DOWN_step9_drop`）と Stage 3/4 の姿勢生成を `theta_down_at_x()` へ統一**：
   - 9段目先端（`x ∈ [0.790, 0.970]`）を通過するモジュールから順に `0° → 30°` へソフトに傾き、全モジュールが階段に乗ったら `cl = {0, 0, 0, 0}` の一直線になる。
   - 後方モジュールの `17 mm` 段差通過補助（`j < 3 && x ∈ [1.22, 1.46]` で `min(angle, -0.20)`）は現行維持。
3. **最下段フレア着地（`base_end_1` の地面突き刺さり防止）**：
   - `theta_down_at_x()` の平地戻しを `lower_flat_start_x = x_nose0_m + 0.280`（`-0.952 m`）、`lower_flat_end_x = x_nose0_m - 0.020`（`-1.252 m`、幅 `0.300 m`）へ前倒しする。
   - 幾何シミュレーション確認済み：`x4 = +1.10 → -1.50 m` の全区間で `base_end_1` 先端（`+0.171 m`）のクリアランス最小 `+15.8 mm`（衝突ゼロ）。
4. **万一の引っかかり用 Anti-Stall を「微小ウィグル（`±0.15 rad`）」へ変更**：
   - 停滞時のみ、重心を持ち上げず横転させない `±0.15 rad`（`±8.6°`）の交互ピッチ揺動で段鼻の噛み込みを外す。
- **不変規約**：`kLiftJointCount = 4`, `kModuleCount = 5`, `kRiserCount = 9`、CSV 35列フォーマット、上りロジック・`snake.xacro` 無変更、`ament_uncrustify`（1行100文字以内・2スペースインデント・`-Wall -Wextra -Wpedantic` 警告ゼロ）。

---

## 3. 今後の実装タスクリスト（ステップ順）

### Step G1: パラメータ既定値の更新（`stair_gait.hpp` + `snake_controller.cpp`）

1. **対象ファイル・変更箇所**:
   - [stair_gait.hpp](file:///home/yu-rei/snake/src/snake_teleop/include/snake_teleop/stair_gait.hpp)（`StairGaitParameters` L74–75）
   - [snake_controller.cpp](file:///home/yu-rei/snake/src/snake_teleop/src/snake_controller.cpp)（コンストラクタ L137–142）
2. **具体的な変更内容**:
   - `stair_gait.hpp`:
     ```cpp
     double descent_arch_amplitude_rad = 0.0;
     double max_head_down_pitch_rad = 0.60;
     ```
   - `snake_controller.cpp`:
     ```cpp
     stair_parameters.descent_arch_amplitude_rad = std::clamp(
         this->declare_parameter<double>("stair_descent_arch_amplitude", 0.0),
         0.0, 1.10);
     stair_parameters.max_head_down_pitch_rad = std::clamp(
         this->declare_parameter<double>("stair_max_head_down_pitch", 0.60),
         0.0, 0.80);
     ```
3. **完了条件と検証コマンド**:
   ```bash
   cd /home/yu-rei/snake && g++ -std=c++17 -Wall -Wextra -Wpedantic -Isrc/snake_teleop/include -c src/snake_teleop/src/stair_gait.cpp -o /tmp/stair_gait.o && rm /tmp/stair_gait.o
   ```

---

### Step G2: 下り Straight-Glide・早期フレア・微小ウィグル Anti-Stall 実装（`stair_gait.cpp`）

1. **対象ファイル・変更箇所**:
   - [stair_gait.cpp](file:///home/yu-rei/snake/src/snake_teleop/src/stair_gait.cpp)（`theta_down_at_x` L39–64、下り Stage 2 L806–842、下り Stage 3/4 Anti-Stall L886–895）
2. **具体的な変更内容**:
   - `theta_down_at_x()` の `lower_flat_*` を前倒し（幅 `0.300 m`）：
     ```cpp
     const double upper_bend_start_x = x_nose8_m - 0.015;
     const double upper_bend_end_x = x_nose8_m - 0.195;
     const double lower_flat_start_x = x_nose0_m + 0.280;
     const double lower_flat_end_x = x_nose0_m - 0.020;

     if (x_w_m >= upper_bend_start_x) {
       return 0.0;
     }
     if (x_w_m >= upper_bend_end_x) {
       return slope_rad * local_smoothstep((upper_bend_start_x - x_w_m) / 0.180);
     }
     if (x_w_m >= lower_flat_start_x) {
       return slope_rad;
     }
     if (x_w_m >= lower_flat_end_x) {
       return slope_rad *
              (1.0 - local_smoothstep((lower_flat_start_x - x_w_m) / 0.300));
     }
     return 0.0;
     ```
   - 下り Stage 2 (`DOWN_step9_drop`, L806–842) を `theta_down_at_x()` ベースへ統一（先頭反り返り `lift3 = -0.45 * t` を廃止）：
     ```cpp
     } else if (closed_loop_stage_ == 2) {
       const double h0 = parameters_.riser_heights_m.front();
       const double slope_rad = std::atan(
         (step_top_z.back() - h0) / (nose_x.back() - nose_x.front()));
       std::array<double, kModuleCount> theta_des{};
       for (std::size_t i = 0; i < 4U; ++i) {
         theta_des[i] = theta_down_at_x(
           wheels[i].x_m, nose_x.front(), nose_x.back(), slope_rad);
       }
       theta_des[4] = std::min(
         theta_down_at_x(wheels[4].x_m, nose_x.front(), nose_x.back(), slope_rad),
         parameters_.max_head_down_pitch_rad);
       for (std::size_t j = 0; j < kLiftJointCount; ++j) {
         double angle = theta_des[j + 1U] - theta_des[j];
         if (j < 3U && wheels[j + 1U].x_m >= 1.22 && wheels[j + 1U].x_m <= 1.46) {
           angle = std::min(angle, -0.20);
         }
         target_lifts[j] = angle;
       }
       desired_wheel_speed = parameters_.descent_wheel_speed_rad_s;
       if (recovery_remaining_s_ > 0.0) {
         recovery_remaining_s_ = std::max(0.0, recovery_remaining_s_ - dt_s);
         const double wiggle = 0.15 * std::sin(kTwoPi * recovery_remaining_s_);
         target_lifts[0] += wiggle;
         target_lifts[1] -= wiggle;
         target_lifts[2] += wiggle;
         target_lifts[3] -= wiggle;
       }
       if (current_wheel_cmd_rad_s_ > 0.5 &&
         forward_vx < parameters_.stall_speed_threshold_m_s)
       {
         stall_accum_s_ += dt_s;
         if (stall_accum_s_ >= parameters_.stall_detect_time_s) {
           stall_accum_s_ = 0.0;
           recovery_remaining_s_ = parameters_.stall_recovery_duration_s;
           recovery_module_idx_ = 3;
         }
       } else {
         stall_accum_s_ = 0.0;
       }
       if ((wheels[3].x_m <= 0.78 && wheels[4].z_m <= 1.35) ||
         wheels[3].x_m <= 0.74)
       {
         set_closed_loop_stage(3);
       }
     } else {
     ```
   - 下り Stage 3/4 の Anti-Stall（L886–893）を微小ウィグルへ変更：
     ```cpp
     if (recovery_remaining_s_ > 0.0) {
       recovery_remaining_s_ = std::max(0.0, recovery_remaining_s_ - dt_s);
       const double wiggle = 0.15 * std::sin(kTwoPi * recovery_remaining_s_);
       target_lifts[0] += wiggle;
       target_lifts[1] -= wiggle;
       target_lifts[2] += wiggle;
       target_lifts[3] -= wiggle;
     }
     ```
3. **エッジケース・注意点**:
   - 上り（`direction_ == StairDirection::Up`）のブロックには一切触れないこと。
   - 下り Stage 3/4 のアーチ波ブロック自体は残しておき、`descent_arch_amplitude_rad == 0.0` で自動的に無効化される構造を維持すること（後からパラメータ実験も容易になる）。
   - `ament_uncrustify`（1行100文字以内・2スペースインデント）厳守。
4. **完了条件と検証コマンド**:
   ```bash
   cd /home/yu-rei/snake && g++ -std=c++17 -Wall -Wextra -Wpedantic -Isrc/snake_teleop/include -c src/snake_teleop/src/stair_gait.cpp -o /tmp/stair_gait.o && rm /tmp/stair_gait.o
   ```

---

### Step G3: 単体テスト更新・`colcon test` 全 PASS・全体ビルド

1. **対象ファイル・変更箇所**:
   - [test_stair_gait.cpp](file:///home/yu-rei/snake/src/snake_teleop/test/test_stair_gait.cpp)（`test_closed_loop_down_handles_17mm_and_completes()` L382–432 および `test_down_early_bend_arch_and_antistall()` L580–635）
2. **具体的な変更内容**:
   - `test_closed_loop_down_handles_17mm_and_completes()` の下り姿勢アサーションを Straight-Glide 仕様へ更新：
     - `stage == 1U && wx4 >= 1.21 && wx4 <= 1.48`: `lift3 <= 1e-6`、最小 `<= -0.25`（現行維持）
     - `stage == 2U && wx4 > 0.97`: `lift3 <= 1e-6`（9段目先端手前では下げない）
     - `stage == 3U && poses[0].x_m <= 0.75 && wx4 >= -0.90`: 全 `j` で `std::abs(cmd.lift_positions_rad[j]) <= 0.05`（階段途中は完全真っ直ぐ！）
     - `(stage == 3U || stage == 4U) && wx4 >= -1.25 && wx4 <= -1.10`: `cmd.lift_positions_rad[3] <= -0.20`（最下段で地面平行フレア着地！）
   - `test_down_early_bend_arch_and_antistall()` を `test_down_straight_glide_flare_and_wiggle()` へ差し替え（`main()` 呼び出しも更新）：
     1. Stage 3 で全モジュールが階段中央にある姿勢 `x = (0.70, 0.43, 0.16, -0.11, -0.38)`, `z = (1.29, 1.13, 0.97, 0.81, 0.65)` を与えたとき、全関節が真っ直ぐ（`maximum_absolute(cmd.lift_positions_rad) < 0.05`）になること。
     2. そのまま停滞させて Anti-Stall を発動させたとき、微小ウィグルが発生（`max_abs_during_wiggle > 0.05` かつ `<= 0.25`）し、フォルトせず車輪速度が正のまま維持されること。
     3. 最下段接近姿勢 `x = (-0.08, -0.36, -0.64, -0.92, -1.20)`, `z = (0.83, 0.67, 0.51, 0.35, 0.18)` を与えたとき、`cmd.lift_positions_rad[3] < -0.35`（先頭が地面と平行へフレア）になること。
3. **完了条件と検証コマンド**:
   ```bash
   cd /home/yu-rei/snake && g++ -std=c++17 -Wall -Wextra -Wpedantic -Isrc/snake_teleop/include src/snake_teleop/src/stair_gait.cpp src/snake_teleop/test/test_stair_gait.cpp -o /tmp/test_stair_gait && /tmp/test_stair_gait && rm /tmp/test_stair_gait
   docker exec snake-ros2-1 bash -c "cd /home/ubuntu/project && source /opt/ros/jazzy/setup.bash && colcon build && colcon test --packages-select snake_teleop && colcon test-result --verbose"
   ```
   ※ `Summary: ... 0 errors, 0 failures` かつ全5パッケージビルド成功であること。

---

### Step G4: ユーザー下り実走検証の案内＆失敗時ログ診断プロトコル

Step G3 が全 PASS したら、ユーザーへ以下の **下り実走コマンド** を案内して結果を待つこと：

```bash
# 事前掃除
docker exec snake-ros2-1 bash -c "pkill -INT -x ros2 || true; pkill -f '[g]z sim' || true; pkill -f '[s]nake_controlle[r]' || true"

# ターミナル A（下りスポーンで起動）
docker exec -it snake-ros2-1 bash -c "cd /home/ubuntu/project && source /opt/ros/jazzy/setup.bash && source install/setup.bash && ros2 launch snake_bringup snake_bringup.launch.py spawn_x:=2.85 spawn_y:=0.223 spawn_z:=1.42 spawn_yaw:=3.14159"

# ターミナル B（/joint_states_sim 確認後に下り開始）
docker exec snake-ros2-1 bash -c "source /opt/ros/jazzy/setup.bash && ros2 topic echo /joint_states_sim --once --no-arr && ros2 service call /snake/stairs/down std_srvs/srv/Trigger '{}'"
```

- **下り成功判定基準（厳守）**：
  - 最新 `log/stair_run_down_*.log` で `# END note=complete phase=complete`、`t_seq < 90.0 s`、全行 `|roll0_deg| < 25`・`|roll4_deg| < 25`。
  - 最終行：`x0 <= -1.30`, `z0 ∈ [0.025, 0.070]`, `z4 ∈ [0.025, 0.070]`, `|ml0..3| < 0.15`。
- **未完走時ルール（Hydrogen 厳守）**：推測で数値を改変して再試行せず、最新ログから詰まった時刻・ステージ・5モジュール `(x, y, z)`・指令角 vs 実測角・車輪速度・ロール角を抽出して報告し停止すること。
