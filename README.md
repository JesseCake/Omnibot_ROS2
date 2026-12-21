# Tommy: Omnibot ROS 2 bringup

Launches the micro-ROS agent, gyro, lidar, sensor fusion and Nav2:

    ros2 launch tommy bringup_launch.py

Keep the robot still while it starts: the gyro calibrates then.

## Speed limits

The robot's true top speed is about 0.11 m/s. Asking for more leaves the wheels
flat out, with nothing left to correct their speed.

| Setting | Value | File |
|---|---|---|
| Forward speed | 0.09 m/s | `config/controller_server_params.yaml` |
| Turning speed | 0.8 rad/s | `config/controller_server_params.yaml`, `config/behavior_server_params.yaml` |
| Acceleration | 0.13 m/s^2 | matches the Pico, to protect the old plastic gears |

## Motor tuning

It is saved on the Pico, not set at launch. The firmware repo
(`Omnibot_ROS2_bodylink`) explains how to change it.
`config/omnibot_drive_params.yaml` is only a record.

## Heading

There are two wheels each side, so they scrub sideways in turns and wheel
odometry is poor at measuring them. `config/ekf_odom.yaml` uses the gyro
(`/imu`) for turning and the wheels for distance.
