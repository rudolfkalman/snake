# C2E communication layer

`c2e_transport` implements the C2E wire packet and UDP echo check. It does not
convert ROS joint commands into actuator values or send to the real C2E board
by itself. No executable or launch file in this package currently calls it.

The packet is 31 bytes: type `0x00`, followed by five six-byte records. Each
record is `enable, PWM degrees, STS low byte, STS high byte, DC direction,
DC duty percent`. The encoder checks `enable` and direction are 0 or 1, PWM is
0..180, STS is 0..65535, and duty is 0..100. It leaves the caller's packet
unchanged if validation fails. The format follows
`../can2ethernet_fw/shared/protocols.{h,c}`.

`C2eUdpClient::send_and_check` sends one packet and waits for an echo from the
configured IPv4 address and UDP port. It compares the full length and every
byte. A wrong-source datagram is ignored; a bad echo from the expected source
is reported as a mismatch if no correct echo arrives before the deadline.
Pending datagrams are discarded before a new send. Because the wire protocol
has no sequence number, an old echo arriving after that discard cannot be
distinguished from a new echo with identical bytes. Echo success confirms UDP
reception by C2E, not CAN delivery or actuator motion.

`C2eWatchdog` uses a monotonic clock to gate future active commands. It starts
blocked, requires a received command with `joy_fresh=true`, and requires a
matching echo. A stale command, stale echo, `joy_fresh=false`, or any echo/send
failure blocks active output. The command and echo age limits are configured
separately; both must be positive. A fresh command and matching echo restore
readiness automatically. The future ROS bridge must call `note_command` when it
receives an `ActuatorCommand`, call `note_echo` after each UDP exchange, and
check `block_reason` before building an active packet. This class does not
transmit a stop packet. Stop-packet servo values require verified hardware
neutral settings.

The tests start mock UDP sockets on `127.0.0.1` with temporary ports. They never
contact `192.168.1.107`. Run inside the Docker container:

```sh
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to snake_teleop
colcon test --packages-select snake_teleop
colcon test-result --verbose
```

Before connecting this library to hardware, confirm the module-to-joint wiring,
servo neutral values and limits, wheel-to-duty conversion, and the receiving
CAN board's behavior when `enable=0` or communication stops. A future bridge
must default to no hardware transmission until those settings are confirmed.
