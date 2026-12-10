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
ros2 launch pug_bringup robot.launch.py hardware:=real mcu:=false servo_bus:=true
```

Do not run another process that owns `/dev/ttyTHS1` (including `pug_mcu`'s
`mcu_bridge`) at the same time as this node.

While polling servos, the node also reads MCU battery reports and publishes
`battery_V` on `/diagnostics`. The OLED reads this directly, so battery display
does not depend on the diagnostics aggregator being active.
