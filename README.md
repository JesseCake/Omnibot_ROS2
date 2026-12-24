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

## Making a new map

The lidar draws the map; the depth sensor still keeps the robot off low things,
which never go into the map (they come and go). Clear the floor as much as you
can, open the doors, put the robot somewhere with room to turn, and launch in
mapping mode:

    ros2 launch tommy bringup_launch.py mapping:=true
    python3 ~/ros2_ws/src/Tommy/tools/frontier_explorer.py --name NAME

The explorer drives to the edges of what is mapped, and up to any wall it hasn't yet
seen from within 1.5 m (`--near`), until it can reach no more, or for 30 minutes
(`--minutes`). A place it can't reach gets a second try at the end. Then it saves `config/NAME.yaml` and `.pgm`, plus
slam_toolbox's own copy (`.posegraph`, `.data`) and `NAME_seen.npy`, the walls seen close up (pass it to
`--seen` when carrying on with the same map). Give a new `--name` each time so a
bad run can't replace a good map. Ctrl-C stops it and saves; `--save-only` just
saves the map so far, and `--dry-run` shows the choices without moving. How it
chooses is described at the top of the script. The lidar can't see low, high or
behind, so stay nearby.

If the wheels slip driving forwards (a rug edge), it backs up 15 cm, turns right round
and reverses over it. Without room for that, it backs up 10 cm, turns 20 degrees and
tries again. If the wheels don't turn at all, it stops and saves: usually the motor
battery bank has gone to sleep, so replug it (`tools/motion_check.py`).

Where Nav2's planner has no way through, such as the bedroom door, it goes in turns and
straight drives instead (`tools/tight_fit.py`), backing up when stuck. This is slow and
not reliable yet. To try one trip, without saving a map (metres and degrees on the map):

    python3 ~/ros2_ws/src/Tommy/tools/frontier_explorer.py --goto=X,Y,DEG

Before mapping, check the map is built from the lidar only: under Subscribers,
`ros2 node info /slam_toolbox` should show `/scan` as its one sensor.

To carry on from a saved map, say where the robot is on it (metres, radians):

    ros2 launch tommy bringup_launch.py mapping:=true continue_map:=$HOME/ros2_ws/src/Tommy/config/house_map_7 start_pose:=x,y,yaw

If you pick the robot up while mapping, SLAM doesn't notice. Restart it like this
with the new position before driving or saving.

`house_map_7` is the best map so far. It draws the gap at the foot of the bed about
10 cm too narrow and part of the hall's left wall twice. To use it:

    ros2 launch tommy bringup_launch.py map:=$HOME/ros2_ws/src/Tommy/config/house_map_7.yaml

or change `map` in the launch file to make it the default. `find_me.py` takes
`--map` the same way.

Mapping mode plans with Nav2's Smac State Lattice planner, which checks the real
outline, tray included, and drives with Regulated Pure Pursuit. When stuck, Nav2
waits, backs up 15 cm once, then clears its costmaps. What was tried, and why it
was kept or dropped, is in `MAPPING_GOALS.md`.

While mapping the lidar never sleeps, and the global costmap is a 20 m square
that rolls with the robot (`config/global_costmap_mapping.yaml`), because the
map starts smaller than the house and may not even include the robot.
It also gets the depth sensor, so routes go round low things such as a bin's pedal.
That costmap is never saved and never reaches the map.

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
the middle of the wheels and 7.4 cm up, turned 3 degrees right to agree with the
lidar (`depth_tf` in the launch file). Its distances are within about 4 cm of the
lidar's; how far out depends on the wall.
`depth_floor_filter` finds the floor and keeps anything over 2 cm above it that
stays put over several pictures, and drops false points behind edges such as door
frames (`trail_deg`; see its README). Nav2's local costmap gives the depth sensor
its own layer, `depth_layer`, so the lidar can't clear low things it sees over. The
planner's costmap has it only in mapping mode: one false reading there could shut a
doorway, and only the explorer clears old marks after a failed goal.
It sees the floor from about 11 cm ahead of the lens.

Depth readings are used only out to 1 m (`max_range` in the launch file). From
this low, the A010 looks along the floor at a shallow angle, and past about 1 m
it reads the floor as rising: 2-4 cm by 1.4 m. With the earlier 1 cm obstacle height,
that marked a false wall across the hallway, and the planner found no way
through. Within 1 m low things over 2 cm should be caught (not retested since it
was raised from 1 cm; flat socks may be missed), which at this
robot's speed is about 10 seconds of warning. To see further, the obstacle
height would have to grow with distance (say 2 cm close in, about 5 cm at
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
