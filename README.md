# snake

車輪付き多関節ヘビ型ロボットの **ROS 2 Jazzy / Gazebo** シミュレーション・操縦環境です。
6 モジュールを lift（ピッチ）と steer（ヨー）の関節で直列につないだ機体を Gazebo 上に出し、PS5 DualSense で操縦します。
競技フィールド中央にある細い階段を自動で上り下りするシーケンスも入っています。

- **機体モデル**: 6 モジュール、車輪 12 輪、lift 5 軸、steer 5 軸。3D LiDAR とカメラ 2 台を搭載（`snake_description`）
- **操縦**: DualSense で走行・ステア・lift を操作。ステアは一定曲率で制御（`snake_teleop`）
- **GUI 操作（JSP 版）**: `joint_state_publisher_gui` のスライダーで lift と steer を直接動かす（`snake_bringup_jsp.launch.py`）
- **階段昇降**: 階段の形状から姿勢曲線を作り、曲げを先頭から尾部へ送る shift control（[STAIRS.md](src/snake_teleop/STAIRS.md)）
- **開発環境**: Docker（`osrf/ros:jazzy-desktop-full` ベース）と micro-ROS agent
- **Windows Bluetooth コントローラーの起動手順**: [BROWSER_JOY_SETUP.md](BROWSER_JOY_SETUP.md)
- **単体検証**: PyBullet で URDF の関節と仮想 IMU を確認するツール（[algorithm_test/README.md](algorithm_test/README.md)）

---

## リポジトリの集計

この README を追加する前（2026-12-10 時点）の集計です。対象は `git ls-files` で追跡されているファイルです。
その後の変更（JSP 版の追加など）は数に含めていません。

| 項目 | 値 |
|---|---|
| 追跡ファイル数 | 81 |
| ROS 2 パッケージ | 5（すべて `ament_cmake`） |
| C++ | 6 ファイル / 1,599 行 |
| Python | 5 ファイル / 1,312 行 |
| ユニットテスト | C++ 5 ケース、Python 8 ケース |
| コミット数 | 4（2026-07-17 〜 2026-11-15） |

### 種類別の内訳

| 区分 | ファイル数 | 行数 | 主なファイル |
|---|---:|---:|---|
| C++（`.cpp` / `.hpp`） | 6 | 1,599 | `snake_controller.cpp` 793、`stair_gait.cpp` 389、`test_stair_gait.cpp` 164 |
| Python | 5 | 1,312 | `urdf_joint_viewer.py` 696、`module_imu.py` 254、`snake_bringup.launch.py` 216 |
| シェルスクリプト | 8 | 52 | `scripts/*.sh` ×6、`Build.sh`、`algorithm_test/run.sh` |
| URDF / Xacro / SDF | 4 | 777 | `snake.xacro` 439、`snake.trans` 246、`world.sdf` 78 |
| ビルド設定（`CMakeLists.txt`、`package.xml`） | 10 | 315 | パッケージごとに 1 組 |
| Docker（`Dockerfile`、Compose） | 4 | 118 | `Dockerfile` 63、`docker-compose.yml` 40 |
| ドキュメント | 3 | 334 | `STAIRS.md`、`algorithm_test/README.md`、`controller_mapping.txt` |
| GUI 設定 | 2 | 1,621 | `gz_config.config`（Gazebo GUI）、`snake.rviz` |
| STL メッシュ | 30 | — | 機体 29 個 + 競技フィールド `field.stl`（計 約 0.8 MB） |
| その他 | 9 | — | TF ツリー PDF ×2、`.gv`、`.bak` ×2、`LICENSE`、`.gitignore` ×2、`requirements.txt` |

### パッケージ別の内訳

| パッケージ | 役割 | bringup で起動 | 規模 |
|---|---|:---:|---|
| `snake_description` | URDF/Xacro、メッシュ、Gazebo ワールド、RViz・Gazebo の GUI 設定 | ✓ | Xacro 439 行、STL 30 |
| `snake_bringup` | Gazebo・ブリッジ・RViz・操縦ノードをまとめて起動する launch（通常版と JSP 版） | ✓ | Python 216 行 |
| `snake_teleop` | `snake_controller`（DualSense 操縦・階段シーケンス）、`stair_gait` ライブラリとテスト | ✓ | C++ 1,464 行 |
| `sim_snake_teleop` | GUI（JSP）で動かした関節角を Gazebo へ転送。通常版の `controller_lift:=false` では lift だけ、JSP 版では lift と steer | 条件付き | C++ 42 行 |
| `joy2end` | Joy 入力を積分して目標エンドエフェクタの TF（`base_link` → `target_endeffector`）を配信 | — | C++ 93 行 |
| `algorithm_test/`（ROS パッケージではない） | PyBullet による関節・仮想 IMU の検証ツール | — | Python 1,062 行 |

---

## ディレクトリ構成

```text
.
├── Dockerfile                      # ROS 2 Jazzy 開発イメージ
├── docker-compose.yml              # ros2 / microros_serial / microros_udp サービス
├── docker-compose.nvidia.yml       # NVIDIA GPU を使うときに追加で指定する
├── docker-compose.override.yml     # 空（GPU 設定は既定で読み込まない）
├── Build.sh                        # コンテナ内でビルドして bringup を起動
├── Build_jsp.sh                    # 同上（JSP 版を起動）
├── scripts/                        # コンテナの起動・停止スクリプト
├── algorithm_test/                 # PyBullet による URDF 関節・仮想 IMU の検証ツール
├── frames_*.pdf / frames_*.gv      # TF ツリーのスナップショット（tf2_tools view_frames の出力）
└── src/
    ├── snake_description/          # URDF・メッシュ・ワールド・RViz 設定
    │   ├── urdf/snake.xacro        # 機体モデル本体
    │   ├── meshes/*.stl            # 機体メッシュと競技フィールド field.stl
    │   ├── worlds/world.sdf        # snake_world（地面 + 競技フィールド）
    │   ├── config/                 # snake.rviz、gz_config.config
    │   └── launch/robot_description.launch.py
    ├── snake_bringup/launch/
    │   ├── snake_bringup.launch.py      # 通常版（DualSense で操縦）
    │   └── snake_bringup_jsp.launch.py  # JSP 版（GUI のスライダーで関節を操作）
    ├── snake_teleop/
    │   ├── src/snake_controller.cpp
    │   ├── src/stair_gait.cpp, include/snake_teleop/stair_gait.hpp
    │   ├── src/controller_mapping.txt   # DualSense のボタン割り当てと制御仕様
    │   ├── test/test_stair_gait.cpp
    │   └── STAIRS.md                    # 中央階段の昇降手順
    ├── sim_snake_teleop/
    └── joy2end/
```

`*.bak`（`snake.xacro.bak`、`snake_controller.cpp.bak`）は旧版のバックアップです。旧コントローラは TF と IK で関節角を求める方式でした。

---

## ロボットモデル（`snake_description`）

Fusion 360 のモデルから fusion2urdf で出力した URDF をもとに、質量・トルク・摩擦を実機に近い値へ調整したモデルです。

### 構造

```text
base_link（座標の原点。質量はほぼ 0）
└─ base_start_1   モジュール 0（尾部）+ 左右の車輪
   └─ lift_base（ピッチ）→ steer_base（ヨー）
      └─ base1_1   モジュール 1 + 左右の車輪
         └─ lift1 → steer1 → base2_1 → … → lift4 → steer4
            └─ base_end_1   モジュール 5（先頭）+ 左右の車輪 + LiDAR
```

R2 で前進させると、機体は先頭（`base_end_1`）の方向へ進みます。

| 種類 | ジョイント | 数 | 回転軸 | 可動範囲 | Gazebo での制御 |
|---|---|---:|---|---|---|
| lift（ピッチ） | `lift_base`, `lift1`〜`lift4` | 5 | Y | ±1.5708 rad | 位置制御 `cmd_pos`（P=800, I=0.1, D=10） |
| steer（ヨー） | `steer_base`, `steer1`〜`steer4` | 5 | Z | ±1.5708 rad | 位置制御 `cmd_pos`（同上） |
| 車輪 | `wheel_{left,right}_{base,1,2,3,4,end}` | 12 | ±Y | 連続回転 | 速度制御 `cmd_vel` |
| 固定 | `Rigid_1`, `Rigid_3`〜`Rigid_7`, `end_lidar_joint` | 7 | — | — | — |

### 物理パラメータ

| 項目 | 値 |
|---|---|
| 質量 | 1 モジュール 約 1.0 kg、全体 約 6.0 kg（LiDAR 0.1 kg を含む） |
| モジュール間ピッチ | 0.325 m（`base_start_1` から `base_end_1` までの原点間距離は 1.625 m） |
| 関節サーボ | FEETECH STS3215-C018（12 V） |
| steer のトルク上限 | 2.94 N·m（30 kgf·cm、ストール時のピーク値） |
| lift のトルク上限 | 5.88 N·m（サーボ 2 個で 1 軸を駆動） |
| 定格トルク | 0.98 N·m（サーボ 1 個あたり） |
| 無負荷速度 | 4.717 rad/s（60° / 0.222 s） |
| 摩擦係数（初期推定値） | タイヤ 0.9、樹脂外装 0.5 |

駆動輪モータのトルク・減速比・最高回転数はまだモデルに入っていません（[STAIRS.md](src/snake_teleop/STAIRS.md) を参照）。

### センサ

| センサ | 取付位置 | Gazebo のトピック | ROS へのブリッジ |
|---|---|---|:---:|
| カメラ（800×800、30 Hz、水平画角 1.2 rad） | `base_end_1`（先頭）の後方上 | `/model/snake/tail_camera` | ✓ |
| カメラ（同上） | `base_link`（尾部）の後方上 | `/model/snake/head_camera` | ✓ |
| 3D LiDAR（Livox Mid-360 相当、400×64 点、10 Hz、0.1〜40 m） | `end_lidar_link`（`base_end_1` 上） | `/model/snake/lidar/points` | ✓ |
| 下向き測距（1 ビーム、0.01〜0.5 m、10 Hz） | 各モジュール（6 個） | `/model/snake/lidar/{start,1,2,3,4,end}` | — |
| IMU（50 Hz） | 各モジュール（6 個） | `/model/snake/imu/{start,1,2,3,4,end}` | — |

カメラはトピック名と取付位置が逆になっています（先頭側のカメラが `tail_camera`）。下向き測距と IMU は Gazebo 側にだけ出ており、ROS へのブリッジは設定されていません。

---

## 環境構築（Docker）

### 必要なもの

- Linux ホスト、Docker、Docker Compose v2
- GUI（Gazebo、RViz）を表示するための X11
- （任意）NVIDIA GPU と NVIDIA Container Toolkit
- （任意）PS5 DualSense。コンテナは `privileged` で `/dev` をマウントしているため、ホストに接続したコントローラをそのまま参照できます

### コンテナの起動

リポジトリのルートで実行します。スクリプトの中身は `sudo docker compose` です。初回はイメージのビルドに時間がかかります。

```bash
./scripts/start_ros_jazzy.sh
```

NVIDIA GPU を使う場合は Compose ファイルを重ねて起動し、別のコマンドでコンテナに入ります。

```bash
sudo docker compose -f docker-compose.yml -f docker-compose.nvidia.yml up -d ros2
```

```bash
./scripts/enter_ros.sh
```

GUI が表示されないときは、ホスト側で X サーバへの接続を許可してください。

```bash
xhost +local:
```

| スクリプト | 内容 |
|---|---|
| `scripts/start_ros_jazzy.sh` | `ros2` サービスを起動し、コンテナの bash に入る |
| `scripts/enter_ros.sh` | 起動中の `ros2` コンテナに入る（起動していなければ終了コード 1） |
| `scripts/start_all.sh` | 全サービスを再起動（`down` → `up -d`）して `ros2` に入る。micro-ROS agent も起動する |
| `scripts/start_mros_serial.sh` | micro-ROS agent をシリアル（`/dev/ttyUSB0`）で起動 |
| `scripts/start_mros_udp.sh` | micro-ROS agent を UDP（ポート 8888）で起動 |
| `scripts/stop.sh` | 全サービスを停止（`docker compose down`） |

### イメージとサービスの内容

- **ベース**: `osrf/ros:jazzy-desktop-full`。ユーザー `ubuntu`（パスワードなし sudo）、作業ディレクトリ `/home/ubuntu/project`
- **追加パッケージ**: Cartographer、imu-tools、Navigation2、joint_state_publisher_gui、`libgz-tools2-dev`、neovim、tree
- **マイコン開発**: PlatformIO（`~/pio-venv`）と micro-ROS のビルドに必要な Python パッケージ。ファームウェア本体はこのリポジトリにはありません
- **`ros2` サービス**: ホストのネットワークと IPC を共有し、`/dev`、X11 ソケット、リポジトリ（`/home/ubuntu/project`）をマウント。`GZ_IP=127.0.0.1`
- **`microros_serial` / `microros_udp`**: `microros/micro-ros-agent:jazzy`

---

## ビルドと起動

コンテナの中（`/home/ubuntu/project`）で実行します。

```bash
colcon build
```

```bash
source install/setup.bash
```

```bash
ros2 launch snake_bringup snake_bringup.launch.py
```

`./Build.sh` は、前回の起動（`ros2` と Gazebo）を止めてから、この 3 つをまとめて実行します。ビルドに失敗した場合は起動しません。引数は launch にそのまま渡ります（例: `./Build.sh controller_lift:=false`）。

bringup では次のノードが起動します。

- Gazebo（`snake_world`）と、モデル `snake` のスポーン
- `ros_gz_bridge`（関節指令、関節状態、時計、姿勢、カメラ、点群）
- `robot_state_publisher` ×2（`ideal/` 系と `sim/` 系）、静的 TF
- RViz2、`joy_node`（デッドゾーン 0.1、autorepeat 20 Hz）、`snake_controller`
- `controller_lift:=false` のときだけ `joint_state_publisher_gui` と `lift_gui_bridge`

### launch 引数

| 引数 | 既定値 | 説明 |
|---|---|---|
| `controller_lift` | `true` | `false` にすると lift を GUI のスライダーで操作する。このとき階段シーケンスは開始できない |
| `spawn_x` / `spawn_y` / `spawn_z` | `8.0` / `-0.8` / `1.5` | スポーン位置 [m] |
| `spawn_yaw` | `3.14159` | スポーン時の向き [rad] |
| `stair_wheel_speed` | `3.0` | 階段走行時の車輪速度 [rad/s] |

```bash
ros2 launch snake_bringup snake_bringup.launch.py controller_lift:=false
```

### JSP 版（GUI のスライダーで関節を操作）

`joint_state_publisher_gui`（JSP）を復活させた起動ファイルです。GUI のスライダーで決めた lift と steer の角度を、Gazebo の機体へそのまま送ります。

```bash
ros2 launch snake_bringup snake_bringup_jsp.launch.py
```

`./Build_jsp.sh` を実行すると、前回の起動（`ros2` と Gazebo）を止めてから、ビルドと起動をまとめて行います。引数は launch にそのまま渡ります（例: `./Build_jsp.sh spawn_x:=-1.55`）。

- `snake_controller` と `joy_node` は起動しません。`snake_controller` も steer と lift に指令を出すため、同時に動かすと競合します。
- JSP の値は `/joint_states_ideal` に出ます。`jsp_gui_bridge`（`sim_snake_teleop`）が、そのうち `lift*` と `steer*` を `/model/snake/joint/<joint>/cmd_pos` へ転送します。転送する関節は `sim_snake_teleop` のパラメータ `joint_prefixes` で決まります。既定値は `['lift']` で、JSP 版の launch は `['lift', 'steer']` を渡します。
- 車輪には指令を送りません（Gazebo 側の速度指令は 0 rad/s のまま）。GUI の車輪スライダーは `ideal/` 系の TF にだけ反映され、Gazebo の機体は動きません。
- launch 引数は `spawn_x` / `spawn_y` / `spawn_z` / `spawn_yaw` で、既定値は通常版と同じです。

---

## 操作方法（PS5 DualSense）

| 入力 | 動作 |
|---|---|
| R2 / L2 | 前進 / 後退。速度は (R2 − L2) × `max_wheel_speed`（既定 15 rad/s）。起動直後は L2・R2 を一度離すまで走行しない |
| 左スティック 左右 | ステア。フル入力で全 steer が 30°（曲率 約 1.61 1/m、旋回半径 約 0.62 m） |
| L1 / R1 | 操作する lift を選ぶ（`lift_base`〜`lift4`） |
| 右スティック 上下 | 選択中の lift を連続して動かす（1.0 rad/s） |
| ○ / × | 選択中の lift を +0.087 rad / −0.087 rad（約 5°）動かす |
| □ | すべての lift を 0 rad（水平）に戻す |
| 十字キー 上 / 下 | 中央階段の上り / 下りシーケンスを開始 |
| △ | 階段シーケンスを即時に中断 |

- Joy の更新が 0.25 秒途絶えると、車輪を 0 rad/s、steer を 0 rad にします。
- lift の角度は ±1.2 rad に制限します。
- ボタンとスティックの軸番号は [`controller_mapping.txt`](src/snake_teleop/src/controller_mapping.txt) にまとめてあります。

### ステアの一定曲率制御

左スティックの入力 u（デッドゾーン処理後、−1〜1）から、すべての steer に同じ曲率を割り当てます。

```text
kappa   = u * theta_max / s_ref          [1/m]
theta_i = clamp(kappa * s_i, 関節の可動範囲) [rad]
```

`s_i` は各 steer が受け持つ弧長で、起動時に `/robot_description` から KDL で計算します（現在のモデルでは全軸とも 約 0.325 m）。

---

## 中央階段の自動昇降

詳しい手順は [STAIRS.md](src/snake_teleop/STAIRS.md) を参照してください。

1. **prepare**: lift を、現在の角度から階段に入る姿勢へ角速度を制限しながら動かす（1.5 秒以上、4 秒でタイムアウト）
2. **traverse**: 6 モジュールそれぞれの位置で階段曲線の接線角を求め、隣り合う角度の差を 5 つの lift に指令する。進んだ距離は左右 12 輪のエンコーダ増分の中央値から求め、姿勢曲線を尾部方向へずらしていく。lift の追従誤差が 0.30 rad を超えている間は走行を止める
3. **level**: 尾部が階段を抜けたら車輪を止め、すべての lift を 0 rad に戻す
4. **complete**: 手動操作に戻る

全体が 45 秒を超えた場合や、関節が目標に届かない場合は **fault** になります。fault では車輪を止め、lift はその時点の角度を保持します。再開する前に `cancel` を実行してください。

```bash
ros2 service call /snake/stairs/up std_srvs/srv/Trigger '{}'
```

```bash
ros2 service call /snake/stairs/status std_srvs/srv/Trigger '{}'
```

```bash
ros2 service call /snake/stairs/cancel std_srvs/srv/Trigger '{}'
```

下りは `/snake/stairs/down` です。

階段の形状は `field.stl` から読み取った値を `StairGaitParameters` に入れています。

| 項目 | 値 |
|---|---|
| 蹴上げの位置 [m] | 0.110, 0.285, 0.952, 1.082, 1.221 |
| 蹴上げの高さ [m] | 0.166, 0.359, 0.285, 0.288, 0.285（合計 1.383 m） |
| 階段の水平長さ | 1.260 m |
| 走行距離 | 3.135 m（モジュール間距離 1.625 m + 階段 1.260 m + 余裕 0.250 m） |

---

## `snake_controller` のパラメータ

| パラメータ | 既定値 | 説明 |
|---|---|---|
| `stick_deadzone` | 0.10 | スティックのデッドゾーン |
| `trigger_deadzone` | 0.05 | L2/R2 を離した側のデッドゾーン |
| `joy_timeout` | 0.25 s | Joy が途絶えてから停止するまでの時間 |
| `max_wheel_speed` | 15.0 rad/s | 車輪の最大指令速度 |
| `max_steer_angle` | 0.5236 rad | フル入力時の steer 角（30°） |
| `lift_rate` | 1.0 rad/s | 右スティックで lift を動かす速さ |
| `control_lift` | true | lift の指令を controller が出すか（launch 引数 `controller_lift` から設定） |
| `stair_joint_state_topic` | `/joint_states_sim` | 関節角とエンコーダの取得元 |
| `stair_wheel_speed` | 3.0 rad/s | 階段走行時の車輪速度 |
| `stair_wheel_radius` | 0.060 m | 車輪半径 |
| `stair_drive_efficiency` | 0.75 | エンコーダを取得できないときの距離換算係数 |
| `stair_riser_blend` | 0.320 m | 蹴上げを滑らかにつなぐ距離 |
| `stair_max_lift_angle` | 1.20 rad | 階段シーケンス中の lift 上限 |
| `stair_max_lift_rate` | 0.80 rad/s | 階段シーケンス中の lift 角速度の上限 |
| `stair_joint_pause_error` | 0.30 rad | この追従誤差を超えると走行を一時停止する |
| `stair_timeout` | 45.0 s | シーケンス全体のタイムアウト |

---

## ROS インタフェース

```mermaid
flowchart LR
    DS["DualSense"] --> JOY["joy_node"]
    JOY -- "/joy" --> SC["snake_controller"]
    CLI["ros2 service call"] -- "/snake/stairs/*" --> SC
    RSP["robot_state_publisher<br/>rsp_sim / rsp_ideal"] -- "/robot_description" --> SC
    SC -- "cmd_pos / cmd_vel" --> BR["ros_gz_bridge"]
    BR <--> GZ["Gazebo<br/>snake_world"]
    BR -- "/joint_states_sim" --> SC
    BR -- "/joint_states_sim" --> RSP
    BR -- "/clock, /tf, カメラ, 点群" --> RV["RViz2"]
    RSP -- "/tf" --> RV
    subgraph DBG["controller_lift:=false または JSP 版"]
        GUI["joint_state_publisher_gui"] -- "/joint_states_ideal" --> LB["sim_snake_teleop<br/>lift_gui_bridge / jsp_gui_bridge"]
    end
    LB -- "cmd_pos（lift / steer）" --> BR
```

枠内の 2 ノードは、通常版では `controller_lift:=false` のときだけ起動し、lift の指令を出します（このとき `snake_controller` は lift の指令を出しません）。JSP 版（`snake_bringup_jsp.launch.py`）では `snake_controller` と `joy_node` を起動せず、枠内の 2 ノードが lift と steer の指令を出します。ブリッジのノード名は、通常版が `lift_gui_bridge`、JSP 版が `jsp_gui_bridge` です。

### トピック

| トピック | 型 | 向き | 内容 |
|---|---|---|---|
| `/joy` | `sensor_msgs/Joy` | joy_node → controller | DualSense の入力 |
| `/model/snake/joint/<joint>/cmd_pos` | `std_msgs/Float64` | ROS → Gazebo | lift・steer の目標角 [rad] |
| `/model/snake/joint/<wheel>/cmd_vel` | `std_msgs/Float64` | ROS → Gazebo | 車輪の目標角速度 [rad/s] |
| `/joint_states_sim` | `sensor_msgs/JointState` | Gazebo → ROS | Gazebo 上の関節状態（`/model/snake/joint_state` を remap） |
| `/joint_states_ideal` | `sensor_msgs/JointState` | GUI → ROS | GUI の関節角（`controller_lift:=false` のとき、または JSP 版） |
| `/clock` | `rosgraph_msgs/Clock` | Gazebo → ROS | シミュレーション時刻 |
| `/tf` | `tf2_msgs/TFMessage` | Gazebo → ROS | 各リンクのワールド姿勢（`/model/snake/pose` を remap） |
| `/model/snake/head_camera`、`/model/snake/tail_camera` | `sensor_msgs/Image` | Gazebo → ROS | カメラ画像 |
| `/model/snake/lidar/points` | `sensor_msgs/PointCloud2` | Gazebo → ROS | 3D LiDAR の点群 |

### サービス（すべて `std_srvs/srv/Trigger`）

| サービス | 内容 |
|---|---|
| `/snake/stairs/up` | 上りシーケンスを開始 |
| `/snake/stairs/down` | 下りシーケンスを開始 |
| `/snake/stairs/cancel` | 中断。車輪を止めて lift を保持し、fault も解除する |
| `/snake/stairs/status` | フェーズ・方向・進んだ距離を返す（fault 中は `success=false`） |

### TF

| フレーム | 配信元 | 内容 |
|---|---|---|
| `snake_world` → `snake` → `snake/<link>` | Gazebo（PosePublisher） | Gazebo 上の実際の位置と姿勢 |
| `sim/<link>` | `rsp_sim` | `/joint_states_sim` の関節角による姿勢 |
| `ideal/<link>` | `rsp_ideal` | `/joint_states_ideal` の関節角による姿勢 |
| `world` → `sim/base_link`、`ideal/base_link`、`snake_world` | 静的 TF | 恒等変換。`sim/` と `ideal/` は world の原点に固定される |
| `snake/arm-yaw4_1` → `snake/arm-yaw4_1/livox_mid360` | 静的 TF | 点群のフレーム |

ルートの `frames_2026-07-21_01.42.12.pdf` は、シミュレーション実行中に取得した TF ツリーのスナップショットです。

---

## テスト

**C++（階段シーケンスのロジック）**: フェーズの遷移、追従誤差による停止、タイムアウトと cancel、角速度の制限を確認します。`stair_gait` は ROS に依存しないので、g++ だけでも実行できます。

```bash
g++ -std=c++17 -I src/snake_teleop/include src/snake_teleop/src/stair_gait.cpp src/snake_teleop/test/test_stair_gait.cpp -o /tmp/test_stair_gait && /tmp/test_stair_gait
```

成功すると `stair gait tests: PASS` と表示されます。コンテナ内では colcon からも実行できます。

```bash
colcon test --packages-select snake_teleop --ctest-args -R stair_gait
```

```bash
colcon test-result --verbose
```

**Python（URDF の前処理と IMU の座標変換）**: 標準ライブラリだけで動きます。

```bash
python3 -m unittest discover -s algorithm_test -v
```

**PyBullet による関節の確認**: ROS や Gazebo を起動せずに、Xacro を展開して関節と仮想 IMU を確認できます。セットアップと使い方は [algorithm_test/README.md](algorithm_test/README.md) を参照してください。

```bash
algorithm_test/.venv/bin/python algorithm_test/urdf_joint_viewer.py --mode check --ignore-gravity
```

---

## 注意点・既知の課題

- **ワールドが絶対パスを参照している**: `world.sdf` は `field.stl` を `file:///home/ubuntu/project/...` で読み込みます。コンテナの外で起動する場合はパスを合わせてください。
- **初回起動にはネットワークが必要**: 地面（Ground Plane）を Gazebo Fuel から取得します。
- **NVIDIA 以外の GPU**: イメージの `.bashrc` が NVIDIA 用の `__EGL_VENDOR_LIBRARY_FILENAMES` と `__GLX_VENDOR_LIBRARY_NAME` を常に export します。Gazebo や RViz が描画できないときは、この 2 つを unset してください。
- **車輪の左右の名前**: ジョイント名（`wheel_right_*` が −Y 側）と、子リンク名（`wheel_left_*_1`）の左右が逆です。コントローラはジョイント名を使っています。
- **rosdep**: `snake_teleop/package.xml` の `<depend>tf2_geometry</depend>` は Jazzy に存在しないパッケージ名です（あるのは `tf2_geometry_msgs`）。`rosdep install` では解決できませんが、CMake 側では参照していないのでビルドには影響しません。
- **メタデータ**: `snake_bringup`、`snake_teleop`、`sim_snake_teleop`、`joy2end` の `package.xml` は、description と license が `TODO` のままです。
- **実機に近づける前に**: 駆動輪のモータ仕様が未設定で、摩擦係数も初期推定値です。lift のトルクはストール時のピーク値なので、連続して出せるトルクとして扱わないでください（[STAIRS.md](src/snake_teleop/STAIRS.md)）。

---

## 開発履歴

| 日付 | コミット | 内容 |
|---|---|---|
| 2026-07-17 | `8601298` | 初回登録（Docker 環境、スクリプト、5 つの ROS パッケージ、メッシュ） |
| 2026-07-17 | `45f5223` | ビルド成果物（`build/`、`install/`、`log/`）を削除し、`.gitignore` を追加 |
| 2026-08-09 | `b61c60e` | 階段昇降（`stair_gait`）、一定曲率ステア、URDF ジョイントビューア、モデルを実機に近い値へ調整、NVIDIA 設定を任意に変更、micro-ROS agent を jazzy 版に変更 |
| 2026-11-15 | `aaac5ac` | ROS コンテナを対話モードで起動したままにし、対話端末で入れるように変更 |

## ライセンス

リポジトリ全体のライセンスはまだ決まっていません。`src/snake_description/LICENSE` は MIT ライセンスで、fusion2urdf が出力したテンプレートに含まれていたものです。
