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

## Finding itself on the map

The launch file assumes a fixed starting spot. If the robot is anywhere else,
launch it, leave about 40 cm clear around the driven wheels (the tray's corners
swing out 36 cm), stand back, and run:

    python3 ~/ros2_ws/src/Tommy/tools/find_me.py --publish

It turns once on the spot, matches the lidar against the whole map, and sets the
position only if one place clearly fits best. `find_me.png` shows the result:
the red dots should sit on the walls. You can also set the position by hand with
**2D Pose Estimate** in RViz.

It stops if the lidar sees something in the way or if the body seems to be
touching something. The lidar sees about 60 degrees either side of straight
ahead, at one height, so watch it.

## Lidar motor

The lidar spins whenever nothing holds it off, and closing its USB port lets go
of it. `tools/lidar_park.py` keeps the port open and the motor off while no
driver is using it. Normal launches still work.
It runs as a user service:

    mkdir -p ~/.config/systemd/user
    cp tools/lidar-park.service ~/.config/systemd/user/
    systemctl --user daemon-reload
    systemctl --user enable --now lidar-park
    sudo loginctl enable-linger $USER      # start at boot without logging in

To remove it: `systemctl --user disable --now lidar-park`.

During a launch, `tools/lidar_gate.py` also stops the lidar after about 5 seconds
without a goal or drive command (`idle_seconds`). Each new goal wakes it first and
waits for fresh scans and a fresh position, which takes about 3-4 seconds. If the
lidar doesn't recover, the goal fails and the robot stays put. RViz shows no new
scans while it sleeps. To wake it by hand:

    ros2 service call /lidar/wake std_srvs/srv/Empty

Driving by hand wakes it too, but doesn't wait for it. Opening the lidar's serial
port from another program stops the motor, so don't do that during a drive.

## Depth sensor

A MaixSense A010 sits low at the front, on its side with its left edge down, to
see the floor and low obstacles the lidar misses. Its lens is 19.5 cm ahead of
the middle of the wheels and 7.4 cm up (`depth_tf` in the launch file).
`depth_floor_filter` finds the floor and keeps anything over 1 cm above it that
stays put over several pictures (see its README). Nav2 gives the depth sensor its
own costmap layer, `depth_layer`, so the lidar can't clear low things it sees over.
It sees the floor from about 11 cm ahead of the lens.

Depth readings are used only out to 1 m (`max_range` in the launch file). From
this low, the A010 looks along the floor at a shallow angle, and past about 1 m
it reads the floor as rising: 2-4 cm by 1.4 m. With the 1 cm obstacle height,
that marked a false wall across the hallway, and the planner found no way
through. Within 1 m socks and the like are caught reliably, which at this
robot's speed is about 10 seconds of warning. To see further, the obstacle
height would have to grow with distance (say 1 cm close in, about 5 cm at
1.5 m), so taller things are still seen far out; that isn't done yet.

The Pi doesn't get a power offer from the battery pack, so it assumes 3 A and
limits all its USB ports together to 600 mA. Starting the lidar motor while the
depth sensor's light is on goes over that: every USB device drops out, the
Pico included. So they take turns:

- The launch file starts the lidar only once the depth driver says its light is
  off. It starts lit when powered, and the driver turns it off as it starts.
- `lidar_gate.py` turns the depth sensor's light off before each lidar start,
  and back on once scans arrive. It sleeps with the lidar.

Once both are running, together they stay under the limit. Plugging in anything
else may not; a powered USB hub would remove the limit.

## Gyro driver

This needs [our fork](https://github.com/JesseCake/ros2_mpu6050_driver) of
hiwad-aziz's `ros2_mpu6050_driver`. The original
reports turning speed in degrees per second, which gives wrong turning readings.
To fetch it on a new setup (needs `vcstool`):

    cd ~/ros2_ws
    vcs import src < src/Tommy/dependencies.repos

That also fetches [our fork](https://github.com/JesseCake/MaixSense_ROS) of Sipeed's
driver for the MaixSense A010 depth sensor, and
[depth_floor_filter](https://github.com/JesseCake/depth_floor_filter), which picks
low obstacles out of its readings.
