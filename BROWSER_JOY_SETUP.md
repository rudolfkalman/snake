# Windows の Bluetooth コントローラーで Gazebo を操作する

Windows に Bluetooth 接続したコントローラーを、Windows ブラウザーの Gamepad API から Docker 内の ROS 2 `/joy` へ中継するテスト手順です。Windows や WSL にパッケージをインストールしません。コマンドはリポジトリのルートから実行します。

## 起動

### 1. ROS 2 コンテナを起動してビルドする

```bash
docker compose up -d ros2
docker compose exec ros2 bash -lc 'cd /home/ubuntu/project && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install'
```

古いビルド先の `CMakeCache.txt` が原因でビルドに失敗した場合は、コンテナ内で該当パッケージの `build/` を整理してから再ビルドします。ホストには ROS 2 のパッケージを入れません。

### 2. Gazebo を起動する（ターミナル A）

```bash
docker compose exec ros2 bash -lc 'cd /home/ubuntu/project && source /opt/ros/jazzy/setup.bash && source install/local_setup.bash && ros2 launch snake_bringup snake_bringup.launch.py joy_timeout:=1.5'
```

**ブラウザー経由のテストでは `joy_timeout` を 1.5 秒に指定します。** これは Windows ブラウザーの送信間隔が一時的に延びることを見込んだテスト設定です。launch の既定値は 0.25 秒で、通常の起動には影響しません。入力が途切れた場合、設定したタイムアウト後にコントローラーは車輪速度をゼロにします。

### 3. ブラウザー用サーバーを起動する（ターミナル B）

```bash
docker run --rm -d --name snake-browser-joy -p 127.0.0.1:8766:8765 -v "$PWD:/home/ubuntu/project:ro" --entrypoint python3 ros-jazzy:latest /home/ubuntu/project/scripts/browser_joy_bridge.py serve
```

`snake-browser-joy` という名前の古いコンテナが残っていて起動に失敗する場合は、`docker stop snake-browser-joy` で停止してから再実行します。

### 4. ブリッジを ROS 2 コンテナで起動する（ターミナル B）

```bash
BRIDGE_IP=$(docker inspect -f '{{range .NetworkSettings.Networks}}{{.IPAddress}}{{end}}' snake-browser-joy)
docker compose exec -d ros2 bash -lc "source /opt/ros/jazzy/setup.bash && python3 -B /home/ubuntu/project/scripts/browser_joy_bridge.py publish --url http://${BRIDGE_IP}:8765/state --max-age-ms 1200"
```

`--max-age-ms 1200` は、このテスト用ブリッジがブラウザーの最後の入力を有効とみなす最大時間です。ブリッジ用コンテナの IP は起動ごとに変わり得るため、毎回 `docker inspect` で取得します。

### 5. Windows で操作する

1. Windows の Edge または Chrome で <http://localhost:8766/> を開きます。
2. コントローラーのボタンを押し、ページに「送信中」と表示されることを確認します。
3. R2 を離した状態で約 3 秒待ってから、R2 を押して前進を確認します。左スティック左右で操舵します。

操作中は**ブラウザーのページを前面に置きます**。ページが背面になると Gamepad API の更新が止まることがあります。Gazebo を横に並べると動きを見ながら操作できます。十字キー上下は階段動作を開始するため、通常の走行テストでは押さないでください。

## 確認と終了

走行指令の確認は、別ターミナルで次を実行します。

```bash
docker compose exec ros2 bash -lc 'source /opt/ros/jazzy/setup.bash && source /home/ubuntu/project/install/local_setup.bash && ros2 topic echo --once /snake/actuator_command snake_interfaces/msg/ActuatorCommand'
```

R2 を押している間は `joy_fresh: true` と車輪速度が表示されます。入力を止めると車輪速度はゼロに戻ります。階段動作の `fault` で手動走行が止まった場合は、状態を確認して解除します。

```bash
docker compose exec ros2 bash -lc 'source /opt/ros/jazzy/setup.bash && source /home/ubuntu/project/install/local_setup.bash && ros2 service call /snake/stairs/status std_srvs/srv/Trigger "{}"'
docker compose exec ros2 bash -lc 'source /opt/ros/jazzy/setup.bash && source /home/ubuntu/project/install/local_setup.bash && ros2 service call /snake/stairs/cancel std_srvs/srv/Trigger "{}"'
```

終了するときは R2 を離し、ブラウザーのページを閉じ、ターミナル A の launch を `Ctrl+C` で止めます。その後、サーバーと ROS 2 コンテナを停止します。

```bash
docker stop snake-browser-joy
docker compose stop ros2
```

コンテナの状態を保存する必要はありません。起動時の `joy_timeout:=1.5` とブリッジのコマンドで同じテスト条件を再現できます。
