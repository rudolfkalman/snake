# Gemini 4 Hydrogen 実装指示書（v2 自動階段昇降 Rev.5：下り完走特化・腹突き空転の解消）

あなたは `/home/yu-rei/snake` の実装担当です。今回は **下り（Descent）の完走に集中** します（上り `UP_*` のコードは今回一切触らないこと）。以下の **1. 現状の整理** と **2. 全体の設計方針** を厳守し、**3. 今後の実装タスクリスト** を **Step D1 から順番に** 1ステップずつ実装・検証してください。

> **厳守ルール**
> - 各ステップの検証コマンド（`g++` 単体テスト・Docker `snake-ros2-1` 内 `colcon test` / `colcon build`）が **0 errors, 0 failures** で PASS してから次ステップへ進むこと。
> - **上り（`direction_ == StairDirection::Up`）のロジックや `snake.xacro` は一切変更しないこと**（Rev.4 の待機ドリフト解消 `0.00 mm/s` と協調ステア型レーン追従 `y_avg = 0.215 m` は既に完全成功しているため維持する）。
> - Step D3 完了後、Step D4 の下り実走手順をユーザーへ案内して実走結果を待つこと。

---

## 1. 現状の整理（Rev.4 実走結果とログ突合）

### 1.1 Rev.4 で完全に解決した項目（維持すること）
- **待機ドリフト根絶**：`log/stair_run_up_20261218_010537.log` の `Prepare`（`w = 0`）で `dx = +0.00 mm (0.00 mm/s), dy = +0.00 mm` を確認。
- **下りレーン追従**：`log/stair_run_down_20261218_010831.log` の全区間で **`y_avg = 0.215 〜 0.223 m`**（階段中心 `0.223 m` から `8 mm` 以内、`roll ∈ [-4.3°, 0°]`）を維持し、左端からの転落は完全に解消した。
- **下り序盤（`17 mm` 段差〜9段目→6段目）**：`t = 1.53 → 18.61 s` で `17 mm` 段差・`DOWN_step9_drop` を無衝突でスムーズに通過した。

### 1.2 下りが頭4段目付近（`t = 18.61 s` 以降）でタイヤ浮き・空転停止した3つの直接原因
`log/stair_run_down_20261218_010831.log` の停止姿勢（`t = 20.10 〜 90.02 s`）：
- 位置：`x = (1.485, 1.191, 0.898, 0.620, 0.355) m`、`z = (1.604, 1.504, 1.397, 1.260, 1.117) m`
- 指令角：`cl = (0.00, 0.00, +0.27, -0.59)`
- 各輪の踏面からの浮き量：**`mod 0: +164.4 mm`, `mod 1: +46.5 mm`, `mod 2: +99.9 mm`, `mod 3: +123.5 mm`, `mod 4: +139.9 mm`**（全10輪が宙に浮いて空転）。

2D 厳密重力平衡解析により以下3点が 100% 特定された：
1. **【原因 1】`theta_down_at_x()` の曲げ開始が遅く、`mod 0–1–2` が9段目角でシーソー状態になった**
   - 現行は `upper_bend_start_x = x_nose8 - 0.085`（`0.900 m`）のため、`mod 2` が `0.898 m`（9段目先端 `0.985 m` を `87 mm` 通過済み）に達しても `cl1 = 0.00 rad` のままだった。その結果、`mod 1` の `arm-yaw` が9段目角に載って `mod 0, 1` を上段床・9段目から `+46〜+164 mm` 浮かせた。
2. **【原因 2】下り蠕動アーチ波（`arch_w`）の開始条件が遅すぎ、停止時点で `0.000` のまま未発動だった**
   - [stair_gait.cpp](file:///home/yu-rei/snake/src/snake_teleop/src/stair_gait.cpp) L850 が `w_enter = smoothstep((nose_x.back() + 0.05 - wheels[0].x_m) / 0.25)`（尾 `mod 0` が `1.035 m` 以下になるまで発動しない）となっていたため、`mod 4` が既に4段目（`0.355 m`）まで降りているのに `mod 0 = 1.485 m > 1.035 m` で `arch_w = 0.0` のままだった。
3. **【原因 3】下り Anti-Stall が逆効果（タイヤをさらに浮かせる方向）に動作していた**
   - [stair_gait.cpp](file:///home/yu-rei/snake/src/snake_teleop/src/stair_gait.cpp) L873–878 はスタック時に `target_lifts[idx - 2] -= 0.25; target_lifts[idx - 1] -= 0.15;` を行うため、`cl2` を `+0.52 → +0.27`・`cl3` を `-0.44 → -0.59` へ引き上げてしまい、前輪をさらに宙へ浮かせて永久ループに陥った。

---

## 2. 全体の設計方針（Rev.5 下り特化仕様・2D 物理検証済み）

全9段（`x0 = 1.70 → -1.25 m`, 60点）の 2D 重力平衡シミュレーションで **全60点中 0 点（デッドゾーン完全ゼロ）** を確認済みの3点の改修を行う：

1. **`theta_down_at_x()` の9段目曲げ開始を前倒し（シーソー解消）**:
   - `upper_bend_start_x = x_nose8_m - 0.015`（`0.970 m`）
   - `upper_bend_end_x = x_nose8_m - 0.195`（`0.790 m`、幅 `0.180 m`）
   - これにより `mod 2` が `0.90 m` に達した時点で `lift1` が既に `+0.30〜+0.52 rad` へ下向きに折れ、`mod 1`・`mod 0` が9段目・上段床へ接地（`wheel_gap = 0.0 mm`）して機体を確実に押し出す。
2. **下り蠕動アーチ波の早期開始＋振幅適正化（全9段で接地輪を常時確保）**:
   - 開始条件を尾 `wheels[0]` 基準から **先頭 `wheels[4]` 基準** へ変更し、終了条件を **尾 `wheels[0]` が1段目手前へ来るまで維持** に変更する：
     ```cpp
     const double w_enter = smoothstep((0.75 - wheels[4].x_m) / 0.25);
     const double w_exit = 1.0 - smoothstep(
       (parameters_.stair_start_x_m + 0.15 - wheels[0].x_m) / 0.25);
     ```
   - 既定パラメータを `descent_arch_amplitude_rad = 0.80`（旧 `0.65`）、`arch_period_s = 2.40`（旧 `2.60`）へ更新する（最大角速度 `1.05 rad/s < max_lift_rate_rad_s = 2.20 rad/s`）。
3. **下り Anti-Stall を「凸アーチ腹浮かせパルス」へ刷新**:
   - 下りで腹突き空転を検知したら、負方向持ち上げではなく **中央の腹を段鼻から浮かせて前後輪を踏面へ押し付ける凸アーチパルス** を加え、車輪速度は `descent_wheel_speed_rad_s` のまま維持して脱出する：
     ```cpp
     if (recovery_remaining_s_ > 0.0) {
       recovery_remaining_s_ = std::max(0.0, recovery_remaining_s_ - dt_s);
       target_lifts[0] -= 0.40;
       target_lifts[1] += 0.45;
       target_lifts[2] += 0.45;
       target_lifts[3] -= 0.40;
     }
     ```
- **不変規約**：`kLiftJointCount = 4`, `kModuleCount = 5`, `kRiserCount = 9`、CSV 35列フォーマット、上りロジック・`snake.xacro` 無変更、`ament_uncrustify`（1行100文字以内・2スペースインデント・`-Wall -Wextra -Wpedantic` 警告ゼロ）。

---

## 3. 今後の実装タスクリスト（ステップ順）

### Step D1: パラメータ既定値の更新（`stair_gait.hpp` + `snake_controller.cpp`）

1. **対象ファイル・変更箇所**:
   - [stair_gait.hpp](file:///home/yu-rei/snake/src/snake_teleop/include/snake_teleop/stair_gait.hpp)（`StairGaitParameters` の `arch_period_s`, `descent_arch_amplitude_rad`）
   - [snake_controller.cpp](file:///home/yu-rei/snake/src/snake_teleop/src/snake_controller.cpp)（コンストラクタの `stair_arch_period`, `stair_descent_arch_amplitude` 既定値）
2. **具体的な変更内容**:
   - `stair_gait.hpp`:
     `double arch_period_s = 2.40;`
     `double descent_arch_amplitude_rad = 0.80;`
   - `snake_controller.cpp`:
     `this->declare_parameter<double>("stair_arch_period", 2.40)`
     `this->declare_parameter<double>("stair_descent_arch_amplitude", 0.80)`
3. **完了条件と検証コマンド**:
   ```bash
   cd /home/yu-rei/snake && g++ -std=c++17 -Wall -Wextra -Wpedantic -Isrc/snake_teleop/include -c src/snake_teleop/src/stair_gait.cpp -o /tmp/stair_gait.o && rm /tmp/stair_gait.o
   ```

---

### Step D2: 下り `theta_down_at_x()`・早期アーチ波・凸アーチ Anti-Stall 実装（`stair_gait.cpp`）

1. **対象ファイル・変更箇所**:
   - [stair_gait.cpp](file:///home/yu-rei/snake/src/snake_teleop/src/stair_gait.cpp)（`theta_down_at_x` L39–64、`update_closed_loop` 下り Stage 3/4 の `w_enter`/`w_exit` L849–862 および下り Anti-Stall L866–880）
2. **具体的な変更内容**:
   - `theta_down_at_x()`:
     ```cpp
     const double upper_bend_start_x = x_nose8_m - 0.015;
     const double upper_bend_end_x = x_nose8_m - 0.195;
     const double lower_flat_start_x = x_nose0_m + 0.180;
     const double lower_flat_end_x = x_nose0_m - 0.050;

     if (x_w_m >= upper_bend_start_x) {
       return 0.0;
     }
     if (x_w_m >= upper_bend_end_x) {
       return slope_rad * local_smoothstep((upper_bend_start_x - x_w_m) / 0.180);
     }
     ```
     （※ `lower_flat_*` 以降は現行維持）
   - 下り Stage 3/4 蠕動アーチ波（L849–853）：
     ```cpp
     const double w_enter = smoothstep((0.75 - wheels[4].x_m) / 0.25);
     const double w_exit = 1.0 - smoothstep(
       (parameters_.stair_start_x_m + 0.15 - wheels[0].x_m) / 0.25);
     const double arch_w = w_enter * w_exit;
     ```
   - 下り Anti-Stall（L866–880）：
     ```cpp
     if (recovery_remaining_s_ > 0.0) {
       recovery_remaining_s_ = std::max(0.0, recovery_remaining_s_ - dt_s);
       target_lifts[0] -= 0.40;
       target_lifts[1] += 0.45;
       target_lifts[2] += 0.45;
       target_lifts[3] -= 0.40;
     }
     ```
3. **エッジケース・注意点**:
   - 上り（`direction_ == StairDirection::Up`）のブロックには一切触れないこと。
   - 下り Stage 3/4 の最後にある `clamp_symmetric(target_lifts[j], parameters_.max_lift_angle_rad)` はそのまま維持すること。
   - `ament_uncrustify`（1行100文字以内・2スペースインデント）厳守。
4. **完了条件と検証コマンド**:
   ```bash
   cd /home/yu-rei/snake && g++ -std=c++17 -Wall -Wextra -Wpedantic -Isrc/snake_teleop/include -c src/snake_teleop/src/stair_gait.cpp -o /tmp/stair_gait.o && rm /tmp/stair_gait.o
   ```

---

### Step D3: 単体テスト追加・`colcon test` 全 PASS・全体ビルド

1. **対象ファイル・変更箇所**:
   - [test_stair_gait.cpp](file:///home/yu-rei/snake/src/snake_teleop/test/test_stair_gait.cpp)（新規テスト関数 `test_down_early_bend_arch_and_antistall()` を追加し `main()` から呼び出し）
2. **具体的な変更内容**:
   - `test_down_early_bend_arch_and_antistall()` で以下を検証する：
     1. Stage 3 (`DOWN_descend_wave`) へ移行後、Rev.4 停止姿勢と同等の座標 `x = (1.49, 1.19, 0.90, 0.62, 0.36)`, `z = (1.44, 1.457, 1.30, 1.14, 0.98)` を数ステップ（`dt = 0.05` × 15回）与えたとき、① `cmd.lift_positions_rad[1] > 0.15`（早期 `theta_down`＋早期アーチ波により `lift1` が正方向へ曲がりシーソーを解消していること）、② `cmd.lift_positions_rad[3] <= 0.15`（先頭水平保護維持）であること。
     2. そのまま同一姿勢で停滞させ Anti-Stall を発動させたとき、`cl[1]` または `cl[2]` が正方向へ増加する凸アーチ脱出パルス（`max_lift12_after > baseline`）が発生し、フォルトしないこと。
3. **完了条件と検証コマンド**:
   ```bash
   cd /home/yu-rei/snake && g++ -std=c++17 -Wall -Wextra -Wpedantic -Isrc/snake_teleop/include src/snake_teleop/src/stair_gait.cpp src/snake_teleop/test/test_stair_gait.cpp -o /tmp/test_stair_gait && /tmp/test_stair_gait && rm /tmp/test_stair_gait
   docker exec snake-ros2-1 bash -c "cd /home/ubuntu/project && source /opt/ros/jazzy/setup.bash && colcon build && colcon test --packages-select snake_teleop && colcon test-result --verbose"
   ```
   ※ `Summary: ... 0 errors, 0 failures` かつ全5パッケージビルド成功であること。

---

### Step D4: ユーザー下り実走検証の案内＆失敗時ログ診断プロトコル

Step D3 が全 PASS したら、ユーザーへ以下の **下り実走コマンド** を案内して結果を待つこと：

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
