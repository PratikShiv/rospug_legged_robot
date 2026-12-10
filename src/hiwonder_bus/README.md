# HiWonder bus driver

The node owns `/dev/ttyTHS1` at 500000 baud. On startup it selects ROSpug
robot type 1 and sends zero speed to all four MCU motors. It does not move the
robot into a standing pose automatically.

With the robot stable and its area clear, start the driver:

```bash
source /opt/ros/humble/setup.bash
cd /home/jetson/Desktop/rospug_legged_robot
colcon build --packages-select hiwonder_bus
source install/local_setup.bash
ros2 run hiwonder_bus servo_bus_node
```

In another terminal, explicitly request the original ROSpug stand-up sequence:

```bash
source /opt/ros/humble/setup.bash
source /home/jetson/Desktop/rospug_legged_robot/install/local_setup.bash
ros2 service call /stand_up std_srvs/srv/Trigger "{}"
```

This sends stop, gait configuration, and the initial pose command to the MCU.
The pose uses a 0.5 second transition. A successful response means the
commands were written to the serial port; the MCU does not acknowledge the
stand-up sequence.

For Xbox control, the default mapping uses **A** to stand and **B** to sit
slowly. The B-button command stops walking and moves the body to the crouched
pose (`z=-0.10 m`) over 3 seconds:

```bash
ros2 service call /sit_down std_srvs/srv/Trigger "{}"
```

To launch teleop and the servo driver together through robot bringup, ensure
the controller is stable and start with the separate MCU bridge disabled; both
nodes would otherwise contend for `/dev/ttyTHS1`:

```bash
ros2 launch pug_bringup robot.launch.py hardware:=mock mcu:=false servo_bus:=true
```

Do not run another process that owns `/dev/ttyTHS1` (including `pug_mcu`'s
`mcu_bridge`) at the same time as this node.

While polling servos, the node also reads MCU battery reports and publishes
`battery_V` on `/diagnostics`. The OLED reads this directly, so battery display
does not depend on the diagnostics aggregator being active.

## Start the backend automatically at boot

The user service uses systemd lingering and starts at the user manager's
`default.target`; it does not run from `.bashrc` or start another copy for each
terminal. It can start before desktop login. However, the Xbox input device is
normally granted to the logged-in desktop user by logind, so the joystick may
not be accessible before login when using this user service.

For ROS **and Xbox input** to work before anyone logs in, install the provided
system service. It runs as `jetson` and adds only the `input`, `dialout`, and
`i2c` device groups to the service. Run these commands once:

```bash
cd /home/jetson/Desktop/rospug_legged_robot
systemctl --user disable --now rospug-backend.service
sudo install -m 0644 src/pug_bringup/systemd/rospug-backend.service \
  /etc/systemd/system/rospug-backend.service
sudo systemctl daemon-reload
sudo systemctl enable --now rospug-backend.service
```

Check or control the system service with:

```bash
sudo systemctl status rospug-backend.service
sudo systemctl restart rospug-backend.service
sudo systemctl stop rospug-backend.service
```

The user-service setup currently active on this Jetson can be checked or
controlled with:

```bash
systemctl --user status rospug-backend.service
systemctl --user restart rospug-backend.service
systemctl --user stop rospug-backend.service
```

The current bringup uses mock `ros2_control` because this workspace does not
include the configured real `pug_hardware` plugin. The HiWonder node still
connects to the physical servo bus. Walking `body_cmd` currently has no
subscriber; the stand/sit services and servo feedback are available.
