# Gemini 4 Hydrogen 実装指示書（v2 自動階段昇降 Rev.4：待機ドリフト根絶＋協調ステア型レーン追従）

あなたは `/home/yu-rei/snake` の実装担当です。以下の **1. 現状の整理** と **2. 全体の設計方針** を厳守し、**3. 今後の実装タスクリスト** を **Step H1 から順番に** 1ステップずつ実装・検証してください。

> **厳守ルール**
> - 各ステップの検証コマンド（`g++` 単体テスト・Docker `snake-ros2-1` 内 `colcon test` / `colcon build`）が **0 errors, 0 failures** で PASS してから次ステップへ進むこと。
> - Gazebo の起動・目視実走はユーザー側で行う（コンテナ内から X11 接続できないため）。Step H4 の全体ビルド完了後、Step H5 の実行手順をユーザーへ案内して実走結果を待つこと。
> - 設計書に記載のない数値改変や推測による追加変更は行わないこと。

---

## 1. 現状の整理（Rev.3 実走結果とログ突合による原因特定）

Rev.3 実装後の実走目視結果と最新ログ2本（`log/stair_run_up_20261218_003308.log`・`log/stair_run_down_20261218_003406.log`）を突合した結果、**3つの明確な原因** を特定した。

### 1.1 実走ログから判明した事実

| 走行 | ユーザー目視 | ログ実測値（決定的証拠） |
| :--- | :--- | :--- |
| **上り**<br>`stair_run_up_20261218_003308.log` | スタートの段階で既に1段目に乗っていた | `t = 0.009 s`（`Prepare`, `w = 0`）時点で既に `x0 = -2.055 m`, `x4 = -0.807 m`（スポーン `-2.90 m` から **`+0.845 m` 前進**）、`y0 = 0.175 m`（`0.223 m` から **`-0.048 m` 左ずれ**）に位置し、`mod 3` が1段目、`mod 4` が2段目へ食い込んでいた。そのため `/snake/stairs/up` 開始直後に Stage 1→2→3→4 を 10 ms で素通りし動作不能となった。 |
| **下り**<br>`stair_run_down_20261218_003406.log` | 左斜めに進み気味で途中で階段から落ちた | ① `t = 0.033 → 1.526 s`（`Prepare`, **`w = (0.00, 0.00)`**）の間に `x0: 3.9012 → 3.9589 m`（スポーン `2.85 m` から既に **`+1.05 m` 後退** し、停止指令中も **`+38.7 mm/s`** でワールド `+X` 方向、**`-2.4 mm/s`** でワールド `-Y` 方向へ這い出し継続）。<br>② 平地走行中（`t = 2.65 → 25.45 s`, `w = 2.2 rad/s`）も期待速度 `-0.088 m/s` に対し実測 `-0.049 m/s`（同じ `+39 mm/s` バイアス）。<br>③ 階段降下中、`y_avg` が `0.241 → 0.148 → 0.004 m` と左端（`-Y` 側、`Y = -0.087 m`）へ流され、`t = 63.30 s` に左端から転落（`roll = -74.6°`、`excessive body roll detected`）。 |

> **重要（ポジティブ所見）**：下りログにおいて、Rev.3 の縦方向制御そのもの——`17 mm` 段差通過（`t = 28..32 s`, `cl3 = -0.35`）、`DOWN_step9_drop` の `lift2 + lift3` 連携降下（`t = 42..48 s`, `cl2 = +0.52, cl3 = -0.44`）、`DOWN_descend_wave`（9段目→5段目 `x4 = 0.11 m, z4 = 0.951 m`）——は **腹突き・ノーズダイブ・ロール振動ゼロで極めて滑らかに機能していた**。

### 1.2 特定された3つの根本原因

1. **【原因 1・最優先】`snake.xacro` の過大 PID ゲイン＋関節減衰ゼロによる DART 振動這い出し（`+38.7 mm/s`）**
   - [snake.xacro](file:///home/yu-rei/snake/src/snake_description/urdf/snake.xacro) L473–478 の `gz_joint_ctrl` が `lift`・`steer` 共通で `<p_gain>800.0</p_gain>`, `<d_gain>10.0</d_gain>` になっている。
   - v2 の最大トルク（`steer = 2.94 N·m`, `lift = 14.71 N·m`）に対して `p_gain = 800` は過大であり、**`steer` は僅か `0.21°`（`0.0037 rad`）、`lift` は `1.05°`（`0.0184 rad`）の誤差でトルク飽和するバンバン振動状態** にある。さらに全18関節に `<dynamics damping>` が一切設定されていない。
   - この高周波 PID チャタリングが DART 物理エンジンの接地接触で整流され、`w = (0, 0)` の待機中からワールド `(+X, -Y)` 方向へ `(+38.7, -2.4) mm/s`（比率 `dy/dx ≈ -0.06`、上り・下り両方で同一）で勝手に這い出す現象を引き起こしていた。
2. **【原因 2・下り転落の直接原因】`apply_lane_tracking()` の2重欠陥（`steer` 未使用＋崖際での逆操舵）**
   - **欠陥 2a（9:1 縦長機体でのスキッドステア限界）**：[snake_controller.cpp](file:///home/yu-rei/snake/src/snake_teleop/src/snake_controller.cpp) L952 は階段自動走行中に全4軸の `steer` を `0.0 rad` に固定しており、全長 `1.250 m`・車輪トレッド `0.1394 m`（縦横比 `9:1`）の剛体板を差動車輪速度（`max_wheel_diff = 0.8 rad/s`）だけで曲げようとしていたため、横方向修正力が圧倒的に不足していた。
   - **欠陥 2b（`lane_yaw_gain` 過大による崖際での逆操舵バグ）**：[stair_gait.cpp](file:///home/yu-rei/snake/src/snake_teleop/src/stair_gait.cpp) L457 の線形結合 `u_diff = lane_y_gain * y_err_left - lane_yaw_gain * yaw_err`（`2.5` vs `3.5`）により、`t = 50.23 s` に `y_avg = +0.004 m`（中央から左へ `219 mm` 逸脱、尾 `y0 = -0.129 m` が既に崖外）かつ機体が右（中央側）へ `13.6°` 向いていたにもかかわらず、`2.5 * (-0.219) - 3.5 * (-0.237) = +0.282 > 0` となって **左（崖側）へ逆操舵** していた。
3. **【原因 3・下り `17 mm` 通過時の後部浮き】**
   - [stair_gait.cpp](file:///home/yu-rei/snake/src/snake_teleop/src/stair_gait.cpp) L779・L793 の中間モジュール（`j < 3`）用 `17 mm` 持ち上げ `-0.30 rad` が大きすぎ、`t = 40.79 s` に `mod 0` が `z0 = 1.563 m`（床から `123 mm` 浮き）まで持ち上がって後輪の横グリップを低下させた。`-0.22 rad` でもタイヤ底面 `+2.5 mm`・本体 `+6.8〜+37 mm` の余裕で `17 mm` 段差を確実に越えられる。

---

## 2. 全体の設計方針（Rev.4 改修仕様）

### 2.1 対策 1：`snake.xacro` の振動ドリフト根絶
- `gz_joint_ctrl` マクロに `p_gain`, `i_gain`, `d_gain` 引数を追加し、特性に応じて適正化する：
  - **`lift` 4軸（`14.71 N·m`）**：`p_gain = 150.0`, `i_gain = 0.05`, `d_gain = 3.0`（固有角振動数 `94 rad/s`、減衰比 `ζ = 0.94`、`5 N·m` 負荷時静的たわみ `1.9°`＝既存の重力補償で十分吸収可能、チャタリングゼロ）。
  - **`steer` 4軸（`2.94 N·m`）**：`p_gain = 60.0`, `i_gain = 0.0`, `d_gain = 1.5`（線形帯域 `±2.8°`、バンバン飽和ゼロ）。
- 全可動関節へ物理的に妥当な粘性減衰・摩擦を追加する：
  - `lift_base, lift1..lift3` / `steer_base, steer1..steer3`：`<dynamics damping="0.3" friction="0.05"/>`
  - `wheel_left_*, wheel_right_*`（10軸）：`<dynamics damping="0.05" friction="0.02"/>`
- `gz_wheel_ctrl` に `<initial_velocity>0.0</initial_velocity>` を明示追加する。

### 2.2 対策 2：ターゲット方位角型レーン追従＋4軸協調 `steer` 制御
- **符号規約の確認（[snake.xacro](file:///home/yu-rei/snake/src/snake_description/urdf/snake.xacro) 実測一致）**：
  - 全 `steer` 軸は `<axis xyz="0 0 1"/>`（機体上向き `+Z`）。**`steer > 0` で進行方向左曲がり、`steer < 0` で進行方向右曲がり**（上り `dir_sign = +1` でも下り `dir_sign = -1` でも機体座標系では同一）。
  - `y_err_left = dir_sign * (lane_center_y_m - y_avg)`（`> 0` で中央が機体の左にある＝左へ曲がりたい）。
  - `yaw_err = std::atan2(dir_sign * (y_corr.back() - y_corr.front()), std::max(0.10, dir_sign * (x4 - x0)))`（`> 0` で機首が左を向いている）。
- **ターゲット方位角型（Pure-Pursuit / Stanley 方式）制御則**：
  ```cpp
  const double target_yaw_left = clamp_symmetric(
    parameters_.lane_heading_gain * y_err_left,
    parameters_.max_lane_heading_rad);
  const double heading_err = target_yaw_left - yaw_err;
  const double u_diff = clamp_symmetric(
    parameters_.lane_yaw_gain * heading_err,
    parameters_.max_wheel_diff_rad_s);
  const double steer_angle = clamp_symmetric(
    parameters_.lane_steer_gain * heading_err,
    parameters_.max_stair_steer_rad);
  ```
  - 既定値：`lane_heading_gain = 1.8`（`[rad/m]`）、`max_lane_heading_rad = 0.30`（`17.2°` 上限）、`lane_yaw_gain = 3.5`（維持）、`lane_steer_gain = 0.45`（`[rad/rad]`）、`max_stair_steer_rad = 0.14`（`±8.0°`/関節、`arm_yaw` 干渉ゼロ）。
  - 動作検証（`t = 50.23 s` の崖際ケース：`y_err_left = -0.219 m`, `yaw_err = -0.237 rad`）：
    `target_yaw_left = -0.30 rad` → `heading_err = -0.30 - (-0.237) = -0.063 rad < 0` → `u_diff < 0`（`w_l > w_r`）かつ `steer_angle < 0`（右操舵＝中央復帰方向）となり、**崖側への逆操舵が構造的に発生しない**。
  - **停止・微後退時（`forward_wheel_speed_rad_s <= 0.0`）**：`steer_angle_rad = 0.0`（直進姿勢保持）、差動補正なし。
- **データフロー**：
  - `StairCommand` に `double steer_angle_rad = 0.0;` を追加。
  - `SnakeController` に `double stair_steer_angle_rad_ = 0.0;` を追加し、`stair_gait_.blocks_manual_control()` の間は `stair_steer_angle_rad_ = stair_command.steer_angle_rad` を保持し、`publish_steer_commands()` で全4軸 `steer` へ `std::clamp(stair_steer_angle_rad_, lower, upper)` を配信する（非走行時は従来通り `l_stick_y_` による手動一定曲率制御）。

### 2.3 対策 3：下り `17 mm` 中間モジュール持ち上げ角の適正化
- `stair_gait.cpp` の下り Stage 1（L779）および Stage 2（L793）の `j < 3` 持ち上げ角を `-0.30` → **`-0.22`** へ、Stage 3/4（L844）の `angle = std::min(angle, -0.28)` → **`-0.20`** へ変更する（先頭 `j == 3` の `-0.35` は回収機構 `11.1 mm` 保護のため維持）。

### 2.4 追加パラメータ・不変規約
| `StairGaitParameters` フィールド名 | ROS パラメータ名 | 既定値 | 検証条件 (`validate_parameters`) |
| :--- | :--- | :---: | :--- |
| `lane_heading_gain` | `stair_lane_heading_gain` | `1.8` | `>= 0.0` |
| `max_lane_heading_rad` | `stair_max_lane_heading` | `0.30` | `> 0.0 && <= 0.75` |
| `lane_steer_gain` | `stair_lane_steer_gain` | `0.45` | `>= 0.0` |
| `max_stair_steer_rad` | `stair_max_steer_angle` | `0.14` | `>= 0.0 && <= 0.35` |

- **不変規約**：`kLiftJointCount = 4`, `kModuleCount = 5`, `kRiserCount = 9`、CSV 35列フォーマット、4サービス名、`controller_lift:=false` 排他、`ament_uncrustify`（1行100文字以内・2スペースインデント・`-Wall -Wextra -Wpedantic` 警告ゼロ）。

---

## 3. 今後の実装タスクリスト（ステップ順）

### Step H1: `snake.xacro` の PID 適正化・関節減衰追加・車輪初期速度明示

1. **対象ファイル・変更箇所**:
   - [snake.xacro](file:///home/yu-rei/snake/src/snake_description/urdf/snake.xacro)（L313–456 の全18可動関節、L468–486 の `gz_joint_ctrl`、L502–510 の `gz_wheel_ctrl`）
2. **具体的な変更内容**:
   - 全 `wheel_left_*` / `wheel_right_*`（10軸）に `<dynamics damping="0.05" friction="0.02"/>` を追加。
   - 全 `steer_*` / `lift_*`（8軸）に `<dynamics damping="0.3" friction="0.05"/>` を追加。
   - `gz_joint_ctrl` マクロ（L468–486）を以下のように更新：
     ```xml
     <xacro:macro name="gz_joint_ctrl" params="name command_effort p_gain i_gain d_gain">
       <gazebo>
         <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
           <joint_name>${name}</joint_name>
           <topic>/model/snake/joint/${name}/cmd_pos</topic>
           <p_gain>${p_gain}</p_gain>
           <i_gain>${i_gain}</i_gain>
           <d_gain>${d_gain}</d_gain>
           <!-- Gazebo has no thermal/current-duration model, so use the actuator's physical peak limit. -->
           <cmd_max>${command_effort}</cmd_max>
           <cmd_min>${-command_effort}</cmd_min>
         </plugin>
       </gazebo>
     </xacro:macro>

     <xacro:gz_joint_ctrl name="lift_base" command_effort="${lift_stall_torque_nm}" p_gain="150.0" i_gain="0.05" d_gain="3.0"/><xacro:gz_joint_ctrl name="steer_base" command_effort="${steer_stall_torque_nm}" p_gain="60.0" i_gain="0.0" d_gain="1.5"/>
     <xacro:gz_joint_ctrl name="lift1" command_effort="${lift_stall_torque_nm}" p_gain="150.0" i_gain="0.05" d_gain="3.0"/><xacro:gz_joint_ctrl name="steer1" command_effort="${steer_stall_torque_nm}" p_gain="60.0" i_gain="0.0" d_gain="1.5"/>
     <xacro:gz_joint_ctrl name="lift2" command_effort="${lift_stall_torque_nm}" p_gain="150.0" i_gain="0.05" d_gain="3.0"/><xacro:gz_joint_ctrl name="steer2" command_effort="${steer_stall_torque_nm}" p_gain="60.0" i_gain="0.0" d_gain="1.5"/>
     <xacro:gz_joint_ctrl name="lift3" command_effort="${lift_stall_torque_nm}" p_gain="150.0" i_gain="0.05" d_gain="3.0"/><xacro:gz_joint_ctrl name="steer3" command_effort="${steer_stall_torque_nm}" p_gain="60.0" i_gain="0.0" d_gain="1.5"/>
     ```
   - `gz_wheel_ctrl` マクロ（L502–510）に `<initial_velocity>0.0</initial_velocity>` を追加。
3. **エッジケース・注意点**:
   - リンク寸法・質量・慣性・衝突箱・センサー位置は一切変更しないこと。
4. **完了条件と検証コマンド**:
   ```bash
   docker exec snake-ros2-1 bash -c "cd /home/ubuntu/project && source /opt/ros/jazzy/setup.bash && colcon build --packages-select snake_description && source install/setup.bash && xacro src/snake_description/urdf/snake.xacro > /tmp/snake_check.urdf && check_urdf /tmp/snake_check.urdf && rm /tmp/snake_check.urdf"
   ```

---

### Step H2: `StairCommand::steer_angle_rad` と協調ステア配信の追加（`stair_gait.hpp` + `snake_controller.cpp`）

1. **対象ファイル・変更箇所**:
   - [stair_gait.hpp](file:///home/yu-rei/snake/src/snake_teleop/include/snake_teleop/stair_gait.hpp)（`StairGaitParameters` L50–55 付近、`StairCommand` L77–89、`command_differential` 宣言 L148–151）
   - [snake_controller.cpp](file:///home/yu-rei/snake/src/snake_teleop/src/snake_controller.cpp)（コンストラクタ L90–100 付近、`publish_steer_commands` L874–898、`timer_callback` L955–1010、メンバ変数 L1045 付近）
2. **具体的な変更内容**:
   - `stair_gait.hpp`:
     - `StairGaitParameters` に以下を追加：
       ```cpp
       double lane_heading_gain = 1.8;
       double max_lane_heading_rad = 0.30;
       double lane_steer_gain = 0.45;
       double max_stair_steer_rad = 0.14;
       ```
     - `StairCommand` に `double steer_angle_rad = 0.0;` を追加。
     - `command_differential` の第3引数にデフォルト引数付きで `double steer_angle_rad = 0.0` を追加：
       ```cpp
       StairCommand command_differential(
         double left_wheel_speed_rad_s,
         double right_wheel_speed_rad_s,
         double steer_angle_rad = 0.0) const;
       ```
   - `snake_controller.cpp`:
     - コンストラクタで4パラメータ（`stair_lane_heading_gain`, `stair_max_lane_heading`, `stair_lane_steer_gain`, `stair_max_steer_angle`）を宣言・接続する。
     - メンバ変数 `double stair_steer_angle_rad_ = 0.0;` を追加（`start_stair_sequence()` と `cancel_stair_sequence()` で `0.0` にリセット）。
     - `timer_callback()` の `if (stair_gait_.blocks_manual_control())` 内で `stair_steer_angle_rad_ = stair_command.steer_angle_rad;`、`else` 側で `stair_steer_angle_rad_ = 0.0;` とする。
     - `publish_steer_commands()` を以下のように更新：
       ```cpp
       if (stair_gait_.blocks_manual_control()) {
         for (size_t i = 0; i < steer_joints_.size(); ++i) {
           const double lower =
             std::max(steer_lower_limits_[i], -max_steer_angle_rad_);
           const double upper =
             std::min(steer_upper_limits_[i], max_steer_angle_rad_);
           auto msg = std_msgs::msg::Float64();
           msg.data = std::clamp(stair_steer_angle_rad_, lower, upper);
           pubs_[steer_joints_[i]]->publish(msg);
         }
         return;
       }
       ```
3. **エッジケース・注意点**:
   - `Prepare` / `Level` / `Fault` / `Idle` / `Complete` では `stair_command.steer_angle_rad == 0.0` となるため、`steer` は必ず `0.0` に戻る。
   - `controller_lift:=false` 排他や CSV 35列フォーマットは変更しないこと。
4. **完了条件と検証コマンド**:
   ```bash
   cd /home/yu-rei/snake && g++ -std=c++17 -Wall -Wextra -Wpedantic -Isrc/snake_teleop/include -c src/snake_teleop/src/stair_gait.cpp -o /tmp/stair_gait.o && rm /tmp/stair_gait.o
   ```
   （※ Step H3 で `command_differential` 定義側も3引数へ合わせるため、H2・H3 を連続実施してコンパイル確認してよい）

---

### Step H3: ターゲット方位角型 `apply_lane_tracking()` 実装と下り `17 mm` 調整（`stair_gait.cpp`）

1. **対象ファイル・変更箇所**:
   - [stair_gait.cpp](file:///home/yu-rei/snake/src/snake_teleop/src/stair_gait.cpp)（`validate_parameters` L107–115、`apply_lane_tracking` L430–465、`command_differential` L511–524、下り `17 mm` 持ち上げ角 L779・L793・L844）
2. **具体的な変更内容**:
   - `validate_parameters()`：
     `!(parameters_.lane_heading_gain >= 0.0) || !(parameters_.max_lane_heading_rad > 0.0 && parameters_.max_lane_heading_rad <= 0.75) || !(parameters_.lane_steer_gain >= 0.0) || !(parameters_.max_stair_steer_rad >= 0.0 && parameters_.max_stair_steer_rad <= 0.35)` を検証に追加。
   - `command_differential()`：3引数 `(left_wheel_speed_rad_s, right_wheel_speed_rad_s, steer_angle_rad)` にし、`result.steer_angle_rad = steer_angle_rad;` を設定。
   - `apply_lane_tracking()`（L456–464）：
     ```cpp
     const double target_yaw_left = clamp_symmetric(
       parameters_.lane_heading_gain * y_err_left,
       parameters_.max_lane_heading_rad);
     const double heading_err = target_yaw_left - yaw_err;

     const double u_diff = clamp_symmetric(
       parameters_.lane_yaw_gain * heading_err,
       parameters_.max_wheel_diff_rad_s);
     const double steer_angle = clamp_symmetric(
       parameters_.lane_steer_gain * heading_err,
       parameters_.max_stair_steer_rad);

     const double left_speed = std::max(0.0, forward_wheel_speed_rad_s - u_diff);
     const double right_speed = std::max(0.0, forward_wheel_speed_rad_s + u_diff);
     return command_differential(left_speed, right_speed, steer_angle);
     ```
   - 下り `17 mm` 中間モジュール（`j < 3`）持ち上げ角：
     - Stage 1（L779）：`-0.30` → `-0.22`
     - Stage 2（L793）：`-0.30` → `-0.22`
     - Stage 3/4（L844）：`-0.28` → `-0.20`
3. **エッジケース・注意点**:
   - `forward_wheel_speed_rad_s <= 0.0` の早期リターン `return command(...)` はそのまま維持し、停止・微後退時は `steer_angle_rad == 0.0` を保証すること。
   - `ament_uncrustify`（1行100文字以内・2スペースインデント）厳守。
4. **完了条件と検証コマンド**:
   ```bash
   cd /home/yu-rei/snake && g++ -std=c++17 -Wall -Wextra -Wpedantic -Isrc/snake_teleop/include -c src/snake_teleop/src/stair_gait.cpp -o /tmp/stair_gait.o && rm /tmp/stair_gait.o
   ```

---

### Step H4: 単体テスト追加・`colcon test` 全 PASS・全体ビルド

1. **対象ファイル・変更箇所**:
   - [test_stair_gait.cpp](file:///home/yu-rei/snake/src/snake_teleop/test/test_stair_gait.cpp)（`test_lane_tracking_differential_signs()` L439–477 付近）
2. **具体的な変更内容**:
   - `test_lane_tracking_differential_signs()` に以下のアサーションを追加：
     1. 上り・下り双方で `steer_angle_rad` の符号が車輪差動と一致すること（左へ曲がるとき `steer_angle_rad > 0.0` かつ `w_l < w_r`、右へ曲がるとき `steer_angle_rad < 0.0` かつ `w_l > w_r`、絶対値が `max_stair_steer_rad` 以下）。
     2. **崖際逆操舵防止テスト（`t = 50.23 s` 再現）**：下りで `y0 = -0.12, y4 = +0.12`（`y_avg = 0.0 < 0.223` で左崖際、かつ機首が右へ `~11°` 向いて中央復帰中）のポーズを渡したとき、`cmd.left_wheel_speed_rad_s > cmd.right_wheel_speed_rad_s` かつ `cmd.steer_angle_rad < 0.0`（中央側へ操舵し続け、崖側へ逆操舵しないこと）を検証。
3. **完了条件と検証コマンド**:
   ```bash
   cd /home/yu-rei/snake && g++ -std=c++17 -Wall -Wextra -Wpedantic -Isrc/snake_teleop/include src/snake_teleop/src/stair_gait.cpp src/snake_teleop/test/test_stair_gait.cpp -o /tmp/test_stair_gait && /tmp/test_stair_gait && rm /tmp/test_stair_gait
   docker exec snake-ros2-1 bash -c "cd /home/ubuntu/project && source /opt/ros/jazzy/setup.bash && colcon build && colcon test --packages-select snake_teleop && colcon test-result --verbose"
   ```
   ※ `Summary: ... 0 errors, 0 failures` かつ全5パッケージビルド成功であること。

---

### Step H5: ユーザー実走検証手順の案内＆失敗時ログ診断プロトコル

Step H4 が全 PASS したら、ユーザーへ以下の手順を案内して実走結果を待つこと：

1. **① まず5秒アイドリング静止確認（上りスポーンで起動し、`/snake/stairs/up` を呼ぶ前に機体が滑らず `-2.90 m` に静止していることを目視確認）**：
   ```bash
   # ターミナル A（上りスポーン）
   docker exec -it snake-ros2-1 bash -c "cd /home/ubuntu/project && source /opt/ros/jazzy/setup.bash && source install/setup.bash && ros2 launch snake_bringup snake_bringup.launch.py spawn_x:=-2.90 spawn_y:=0.223 spawn_z:=0.02 spawn_yaw:=0.0"
   ```
   - 静止していることを確認したら、ターミナル B で `/snake/stairs/up` を実行。
2. **② 終了掃除後、下りスポーン（`spawn_x:=2.85 spawn_y:=0.223 spawn_z:=1.42 spawn_yaw:=3.14159`）で起動し、静止確認後に `/snake/stairs/down` を実行**。
3. **成功判定基準（厳守）**：
   - 最新 `log/stair_run_{up|down}_*.log` で `# END note=complete phase=complete`、`t_seq < 90.0 s`、全行 `|roll0_deg| < 25`・`|roll4_deg| < 25`、待機中 `Prepare` ドリフト `< 2 mm/s`。
   - 上り最終行：`x0 >= 1.30`, `z0 ∈ [1.425, 1.470]`, `z4 ∈ [1.425, 1.470]`, `|ml0..3| < 0.15`。
   - 下り最終行：`x0 <= -1.30`, `z0 ∈ [0.025, 0.070]`, `z4 ∈ [0.025, 0.070]`, `|ml0..3| < 0.15`。
4. **万一未完走時のルール（Hydrogen 厳守）**：
   - 闇雲に数値を書き換えて再試行せず、最新ログから「`Prepare` 中のドリフト速度、`y_avg`・`yaw` の推移、詰まった時刻・ステージ、全5モジュール `(x, y, z)`、指令角 vs 実測角、車輪速度、ロール角」を抽出してユーザーへ報告し停止すること。
