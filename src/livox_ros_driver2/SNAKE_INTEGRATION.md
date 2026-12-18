# Snake workspace integration

Copied from `../github_backup/livox-mid360s_ros/src/livox_ros_driver2`.
Original MIT license notices are preserved.

Source provenance from that backup:

- Driver: https://github.com/Livox-SDK/livox_ros_driver2.git,
  base commit `4a1def929e5b59c7a8122d19fce6efba581ce9f7`.
- Bundled SDK2: https://github.com/Livox-SDK/Livox-SDK2.git,
  base commit `08f523c930b2f0ba1e98a6afaa8d7476bf479908`.
- The backup already includes local modifications, including MID-360S support.

Workspace changes:

- ROS 2 CMake builds the bundled SDK together with the driver. No global SDK
  installation, Git submodule initialization, or network download is needed.
- `/snake/livox/set_motor` (`std_srvs/SetBool`) controls the device identified by
  `motor_control_ip` (default `192.168.1.106`). `true` requests Sampling (0x01);
  `false` requests Idle (0x02). This is for the MID-360 series; the SDK's enum
  labels are shared with other models and are not the MID-360 status names.
- A successful service response means the device acknowledged the mode command,
  not that spin-up or spin-down has finished. Failed or missing ACKs return false.
- The last requested mode is retained on rediscovery for the life of the driver.
  The original unbounded retry that always requested Normal has been removed so
  an old startup failure cannot restart a stopped motor.
- A fresh driver process still requests Sampling on discovery, as upstream does.
- `snake_hardware.launch.py` selects PointCloud2, `livox_frame`, and the network
  settings. SDK extrinsics are zero; the URDF fixed joint supplies the transform.

Protocol reference: [Livox MID-360 series working status and command protocol](https://github.com/Livox-SDK/livox_wiki_en/blob/master/source/tutorials/new_product/mid360/livox_eth_protocol_mid360.md).

The same LiDAR should have one controlling driver process. Stop the old backup
workspace driver before starting the integrated hardware launch.
