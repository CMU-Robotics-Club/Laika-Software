# Laika-Software
A repository for the software packages for the Laika quadruped robot.

# Wiki
Check out the wiki: [Wiki](../../wiki)

# Run the leg over USB (Jetson -> STM32 -> ODrives)
Needs the STM32 firmware from CMU-Robotics-Club/quads_firmware#8. The user must be in the `dialout` group.

Build:
```bash
cd laika_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select laika_hardware_interface laika_description laika_bringup
```

In every terminal, from `laika_ws`:
```bash
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST  # other machines on the Wi-Fi can't command the motors
```

1. With motor power OFF, reset the STM32.
2. Start ROS and wait for `STM32 state: 1 WAIT_CAN`:
   ```bash
   ros2 launch laika_bringup leg.launch.py hardware:=usb controller_type:=position \
     serial_port:=$(ls /dev/serial/by-id/usb-CMU_Robotics_Club_Quads_MCU_*-if00)
   ```
3. Keep clear, hand on the e-stop. Turn motor power on and wait for `5 RUNNING`. The motors are now armed.
4. In a second terminal, send a target in rad, `[hip, knee]`, and read the joints:
   ```bash
   ros2 topic pub --once /position_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.05, 0.0]}"
   ros2 topic echo --once /joint_states sensor_msgs/msg/JointState
   ```
5. To stop, turn motor power off first, then Ctrl+C. After `6 FAULT`, start again from step 1.

Targets are absolute. Zero is where the joints are when the STM32 enters RUNNING, so it changes after every reset.
