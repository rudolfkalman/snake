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
