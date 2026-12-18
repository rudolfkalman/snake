# snake_hardware

ROS 2 bridge between the snake controller/Qt lift sliders and the C2E UDP protocol.

```sh
ros2 run snake_hardware can2ethernet_node
```

The bridge converts the controller's existing `/model/snake/joint/<name>/cmd_pos`
steering commands and `cmd_vel` wheel commands into the five type `0x04` module
records. It reads lift positions from `/joint_states_ideal`, published by the
Qt UI as the four `pitch_joint_1..4` states. `enable` defaults to false and is also controlled by the Qt UI through
`/snake/hardware/enable`.

The hardware launch starts `joy_node`, so the game controller continues to
drive forward/back/left/right through `snake_controller` and its IK. The Qt UI
provides four centered ±90° lift sliders and four ±90° yaw sliders. Yaw sliders
only take control when “manual steering” is enabled; otherwise controller IK
owns steering. Its four 0x101 buttons publish MG996R endpoint angles
to `/snake/hardware/extra_servos`: open 0°, close 180°, up 90°, down 180°.
Type `0x03` battery/quaternion data is published as a 50-value
`Float64MultiArray` on `/snake/hardware/telemetry` (ten values per module:
battery-valid, attitude-valid, three cell mV, pack mV, Q14 w/x/y/z).
In the hardware launch, `imu_state_node` uses module 0x101 for the `world` to
`base_link` TF and estimates four lift joints from module gravity. The bridge's
own base TF is disabled to avoid duplicate TF publishers.
The hardware RViz launch reads the authenticated MJPEG
stream at `http://192.168.1.168/action/live.flv` and displays it on
`/snake/camera/image`. The camera credentials are configured in the hardware
launch file. The stream is decoded directly by Python and Pillow.

`lift_zero_deg`, `lift_sign`, `steer_zero_count`, `steer_sign`, and
`dc_forward_direction` are calibration parameters. Defaults follow the
direction notes in `../lift_dir.txt` and `../dc_dir.txt`: lift PWM starts at
135° with signs `[+1, -1, +1, -1]`, and forward DC direction bits are
`[0, 1, 1, 1, 1]`.
The fifth module is the tail and has no steering joint; its STS field stays
fixed at the 180-degree center (2048 raw counts). The other four STS fields
move around center toward 0° or 360°, clamped to ±90° (counts about 1024..3071).
The module and
actuator mapping comes from `../main_module_fw/CAN_TEST.md` and
`../0x101_servo.txt`.

## 実機IMUからのlift推定・RViz表示

起動はこれまでと同じです。ビルド後、`snake_imu_state` が追加で起動します。

```sh
./Build_hardware.sh
```

- `/joint_states_ideal`: UIのlift指令と、ブリッジが発行するSTS指令角。
  これまでどおり実機への指令に使用します。
- `/joint_states_hardware`: RViz用。liftは重力からの推定値、yawはSTS指令角、
  車輪は既存の表示値です。推定ノードはこのトピックだけにJointStateを発行し、
  推定値を実機のサーボ指令に戻しません。
- `/snake/hardware/lift_estimate_valid`: lift 1〜4の推定が有効かを示す
  `std_msgs/BoolMultiArray`。状態が変わるとログにも表示します。

処理は以下の順です。

1. 各モジュールのQ14クォータニオンを正規化し、固定の基板取付回転を合成。
2. ワールドの下方向 `[0, 0, -1]` を各モジュールのローカル座標へ変換。
   `g_module = R_world_from_module^T g_world` なので、センサごとのワールドyawは
   この計算で消えます。全IMUのyawを同時にゼロ合わせする必要はありません。
3. 隣接するモジュールの重力方向に対し、STS指令角とURDFの関節原点・軸を使い、
   `g_parent = O_lift R_lift(angle) O_yaw R_yaw(command) g_child` を解きます。
   lift軸に垂直な平面への投影から符号付き角度を求めます。
   現在の実機URDFの軸は `-Y, +Y, -Y, +Y`。PWM用の `lift_sign` はここでは使いません。
4. 時定数0.15秒の平滑化後、4つのpitch関節としてRVizに反映します。

### 基板の取付方向

`snake_hardware.launch.py` の `sensor_from_module_wxyz` は、URDFの各モジュール座標を
センサ座標に変換する固定クォータニオンです。順番は0x101〜105、各4値の `w,x,y,z`。
モジュールのリンクは `base_link, yaw_link_1, yaw_link_2, yaw_link_3, yaw_link_4` です。

**初期設定は5枚とも同じ向き、X軸まわり180°で裏向きという仮定**で、
`[0, 1, 0, 0]` を5組指定しています。実機での対応は未確認です。
異なる向きに付いている基板は、該当する4値を個別に変更します。
基板の取付補正は、センサの誤差を補正するキャリブレーションとは別です。

`quat_axis_viewer.py` のEuler角交換・符号変更は軸方向を確認するための表示処理です。
それをそのまま重力推定へ適用すると、複合回転で固定の取付回転と一致しません。
推定ノードでは元のクォータニオンと固定取付回転を使い、ビューア自体は変更しません。

### 欠測と推定の限界

- 101の姿勢で機体全体を表示します。起動後の最初の有効姿勢でyawだけをゼロにし、
  roll/pitchは維持します。他モジュールへ自動で基準を切り替えません。
  基準yaw自体の長時間ドリフトは残ります。
- STSの角度は実測ではなく指令角です。追従遅れや脱調でlift推定にも誤差が出ます。
  STS指令がまだ届いていない関節は推定しません。
- センサ欠測、lift軸が重力に近い場合、重力ベクトルの整合性が低い場合、
  URDFの可動範囲から外れる場合は、該当liftの最後の推定値を保持します。
  推定前の表示は0°です。UIのlift指令への自動切り替えはしません。
- UDPテレメトリが0.5秒途絶えると全liftを無効扱いにします。
  個々のIMUの古さはFWのvalidフラグに従います。現プロトコルには各IMUの
  サンプル時刻が含まれないため、FW内の約2秒の失効待ちはPC側で短縮できません。
- 欠測中も最後の姿勢・関節値を再発行してRViz表示を維持します。
  メッセージの発行時刻はIMU計測時刻ではありません。
- 初期パラメータは `min_gravity_projection=0.15`、`max_gravity_residual=0.25`
  （単位重力ベクトルの差のノルム）。走行時の加速度・振動でも誤差が出ます。

推定状態を見るには:

```sh
ros2 topic echo /snake/hardware/lift_estimate_valid
ros2 topic echo /joint_states_hardware
```

## 初期姿勢ボタン

Qt画面の「初期姿勢へ（Lift・Yawを中央）」は、実機の4つのliftと4つのyawへ
0 radを指令します。既存の変換でliftは135°、STSは2048カウントになります。
全スライダーを中央にし、IKで上書きされないよう手動操舵モードに入ります。
通常操舵へ戻すときは「ステア角度を手動指定する」を解除してください。
モータ電源状態や追加サーボ2個の値は変更しません。
RVizのliftは実機IMUによる推定のままで、表示だけをゼロにする操作ではありません。

DualSenseからも同じ操作ができます。L3で初期姿勢、OptionsでLivox走査停止、
R3でLivox走査再開です。各ボタンは押した瞬間に一度だけ反応します。
Options/R3は操作画面内の停止・再開ボタンと同じMID-360S操作サービスを呼びます。

## Livox MID-360S

`../github_backup` のドライバとSDKを `src/livox_ros_driver2` に取り込みました。
`./Build_hardware.sh` で一緒にビルド・起動します。Dockerfileにもビルド依存を追加済みです。
既存コンテナを使う場合はイメージを再ビルドするか、依存パッケージを導入してください。

```sh
sudo apt install build-essential cmake libpcl-dev ros-jazzy-pcl-conversions ros-jazzy-rosidl-default-generators
```

Qtの「Livox モータ停止」「Livox モータ再開」が、ドライバの
`/snake/livox/set_motor` (`std_srvs/SetBool`) を呼び出します。
停止はIdle (0x02)、再開はSampling (0x01)です。
画面の「指令を機器が受理」はACK確認を意味し、物理的な停止・起動完了の検出ではありません。
再検出時は最後の指令を維持しますが、ドライバを再起動すると通常の計測開始動作に戻ります。
動作モードの値は[Livox公式プロトコル](https://github.com/Livox-SDK/livox_wiki_en/blob/master/source/tutorials/new_product/mid360/livox_eth_protocol_mid360.md)に従います。

- IPはバックアップ設定と同じ `192.168.1.106`。
- PC側IPはLiDARへの経路から自動選択。`livox_host_ip:=192.168.1.50` 等で明示できます。
- `/livox/lidar` はPointCloud2で、RVizにLivox表示を追加しています。
- バックアップ側のLivoxドライバは同時起動せず、こちらの統合起動を使ってください。

```sh
# LiDARを起動しない場合
./Build_hardware.sh livox_enable:=false

# IPを指定する場合
./Build_hardware.sh livox_ip:=192.168.1.106 livox_host_ip:=192.168.1.50
```

### LiDARの取付フレーム

`snake_description/snake_ros.urdf` に `base_link -> livox_frame` の固定関節を追加。
実機URDFの前方は+Xです。LiDARの+Zが機体前方を向き、+Xが機体左を向くよう、
URDFで `rpy=(+90°, 0°, +90°)` を初期設定にしています。
これは機体左向きの軸まわりに90°倒す取付です。センサの前後の向きは実機で確認してください。

**XYZは未計測のため `(0,0,0)` の仮置き**です。エクスポート時に2つのLiDARと
取付部が非表示だったため、正確な位置は取得できていません。
XYZはメートル、回転はラジアンで起動時に変更できます。

```sh
# 以下の値は書式例。実測したbase_linkからLiDAR原点までの値に置き換えること。
./Build_hardware.sh livox_x:=0.0 livox_y:=0.0 livox_z:=0.0
```

回転の引数は `livox_roll` / `livox_pitch` / `livox_yaw`。
SDK設定のextrinsicはゼロのままにし、回転を二重に掛けないようTF側で適用します。
