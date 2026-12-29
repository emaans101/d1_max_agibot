# AGIBOT D1 Max: simulation, SLAM and autonomous navigation

Simulate the AGIBOT D1 Max robot in Gazebo, drive and pose it from the keyboard, map a world with
SLAM, and send it to goals with Nav2. In a simulated lab it can also patrol named places and avoid
people and chairs that are not on the map. Programs for the real robot are included, but untested on it. Everything runs in Docker with Ubuntu 22.04, ROS 2 Humble and
Gazebo Fortress, so you do not need ROS on your computer.

![The simulated lab in Gazebo](docs/lab_world.png)

**Already set up?** Jump to [the simulation](#5-start-the-simulation),
[mapping](#7-make-a-map-with-slam), [navigation](#8-autonomous-navigation-with-nav2),
[patrol](#9-named-places-patrol-and-surprises) or [the real robot](#10-real-robot).

## What you need

- A computer with Ubuntu and a desktop (used on Ubuntu 24.04 with Intel graphics)
- About 10 GB of free disk space and an internet connection for the setup

## 1. Install Docker (once)

```bash
sudo apt update
sudo apt install -y git docker.io docker-buildx x11-xserver-utils
sudo usermod -aG docker $USER
```

**Restart the computer** so the Docker permission takes effect.

## 2. Download and set up (once)

```bash
git clone https://github.com/emaans101/d1_max_agibot.git
cd d1_max_agibot
./d1.sh setup
./d1.sh check
```

`setup` downloads several GB. It builds the Docker image, downloads AGIBOT's robot model and builds
the code. `check` should print `Screen: OK`. If the renderer is `llvmpipe`, everything runs without
the graphics card, so it is slow.

## 3. Open a Humble terminal

Every `ros2` command below runs inside Docker. **For each terminal**, open a new terminal window, go
to the `d1_max_agibot` folder and run:

```bash
./d1.sh
```

The prompt changes to `robot@...:/ws$`. Press Ctrl+C to stop a command, and type `exit` to leave.

## 4. See the robot in RViz

```bash
ros2 launch d1_max_sim display.launch.py
```

The window can stay empty for a while the first time. Press Ctrl+C before the next section.

## 5. Start the simulation

Empty world:

```bash
ros2 launch d1_max_sim sim.launch.py world:=blank
```

Two rooms with obstacles (press Ctrl+C first if the empty world is running):

```bash
ros2 launch d1_max_sim sim.launch.py world:=room
```

A lab with a big ring of tables, chairs, desks and a bench:

```bash
ros2 launch d1_max_sim sim.launch.py world:=lab
```

The lab's sizes are estimates. To change them, edit the numbers at the top of
`src/d1_max_sim/scripts/make_lab_world.py`, then run that file with `python3` outside Docker.

Options: `meshes:=true` shows the detailed robot (slower), `gui:=false` hides Gazebo, `rviz:=false`
hides RViz.

## 6. Drive and pose the robot

Keep the simulation running. In a second Humble terminal:

```bash
ros2 run d1_max_sim teleop_key.py
```

| Keys | Action |
| --- | --- |
| `w` `s` | Forward, back (hold the key) |
| `a` `d` | Turn left, turn right |
| Space | Stop |
| `+` `-` | Faster, slower |
| `r` `f` | Body higher, lower |
| `i` `k` | Nose down, nose up |
| `j` `l` | Lean left, lean right |
| `1` `2` `0` | Stand, crouch, level |

The keyboard terminal must be the active window.

## 7. Make a map with SLAM

Finished maps are already in `maps/`, so you can skip to section 8. Saving a new map as `room`
replaces it.

Stop everything first, then use four Humble terminals:

```bash
# Terminal 1: simulation
ros2 launch d1_max_sim sim.launch.py world:=room view:=map

# Terminal 2: SLAM
ros2 launch d1_max_sim slam.launch.py

# Terminal 3: drive slowly through both rooms and around the obstacles
ros2 run d1_max_sim teleop_key.py

# Terminal 4: save the map when it looks complete
ros2 run nav2_map_server map_saver_cli -f /ws/maps/room
```

![Map of the room world, made with SLAM](docs/room_map.png)

The map is saved on your computer as `maps/room.pgm` and `maps/room.yaml`.

For the lab, use `world:=lab` in terminal 1 and `-f /ws/maps/lab_sim` in terminal 4. Drive once around
the ring of tables and once into the middle, about 1 m away from the chairs.

## 8. Autonomous navigation with Nav2

Press Ctrl+C in all the terminals from section 7. SLAM and Nav2 must not run together.

```bash
# Terminal 1: simulation
ros2 launch d1_max_sim sim.launch.py world:=room view:=map

# Terminal 2: start this once the robot is standing
ros2 launch d1_max_sim nav.launch.py map:=/ws/maps/room.yaml
```

For the lab, use `world:=lab` and `map:=/ws/maps/lab_sim.yaml`.

In RViz:

1. Wait until the map appears and the red scan points lie on its walls.
2. Click **2D Goal Pose**.
3. Click a free spot on the map and drag to set the direction.

A green path appears and the robot drives to the goal, at up to 0.8 m/s. To change the speed, edit
`desired_linear_vel` and the first number of `max_velocity` in `src/d1_max_sim/config/nav2.yaml`,
then start `nav.launch.py` again.

## 9. Named places, patrol and surprises

These work in the simulated lab. Start the simulation and navigation from section 8 with the lab world
and map. Then use a normal terminal (not a Humble one) in the `d1_max_agibot` folder:

```bash
./d1.sh go --list                                 # show the places
./d1.sh go desks                                  # drive to one place
./d1.sh patrol screen bench desks middle printer start   # again and again, Ctrl+C stops
./d1.sh go --save sofa                            # name the place where the robot is now
./d1.sh surprise person                           # someone walks across the floor, Ctrl+C removes them
./d1.sh surprise chair 2 0.1                      # a chair that is not on the map
./d1.sh surprise box 2 0.1
./d1.sh surprise clear                            # remove them all
```

The places are in `places/lab_sim.yaml` and fit a map that was started with the robot at its starting
point. Keep places at least 1 m away from furniture, so that the robot has room to turn.

## 10. Real robot

**Not tested on a real D1 Max yet**, only against a simulated one that answers through AGIBOT's SDK.
Have a second person at the robot's red button, and do these in order:

| Command | What it does | Can it move the robot? |
| --- | --- | --- |
| `./d1.sh robot python3 robot_check.py` | Lists the sensors and their speed | No |
| `./d1.sh link` | Joins the laptop to the robot, leave it running | No |
| `python3 dog_scan.py` (on the robot, from `dog/`) | Turns both LiDARs into one small scan | No |
| `./d1.sh lab ros2 launch d1_max_real position.launch.py` | Shows position and scan | No |
| `./d1.sh lab ros2 launch d1_max_real map_lab.launch.py` | Makes a map while you drive with the remote | No |
| `./d1.sh lab ros2 launch d1_max_real drive.launch.py` | Lets `lab_teleop.py` drive, at most 0.3 m/s | **Yes** |
| `./d1.sh lab ros2 launch d1_max_real navigate.launch.py map:=/ws/maps/lab.yaml drive:=true` | Drives to goals | **Yes** |

Robot software 0.1.0 to 0.2.4 needs `sdk:=0.1.1` at the end of the launch commands. This older version
is the least tested.

## 11. Stop everything

On your computer, in the `d1_max_agibot` folder:

```bash
./d1.sh stop
```

Your maps and code are kept.

## If something goes wrong

| Problem | Fix |
| --- | --- |
| `permission denied` for the Docker socket | Restart the computer after section 1 |
| `groups: cannot find name for group ID ...` | Harmless, ignore it |
| `Screen: NOT reachable` | Use a terminal on the computer's own desktop, not SSH, then run `./d1.sh stop` and `./d1.sh check` |
| `ros2: command not found` | You are outside Docker. Run `./d1.sh` first |
| `Package 'd1_max_sim' not found` | Run `./d1.sh setup` again, then open a new Humble terminal |
| `Failed to change state for node` | An old navigation is still running. Run `./d1.sh stop`, then start again |
| `go` or `patrol` says that navigation is not running | Start `nav.launch.py` and wait until it says `Managed nodes are active` twice |
| Everything moves in slow motion | Add `gui:=false` to `sim.launch.py` and watch in RViz |
| The scan does not line up with the map | Click **2D Pose Estimate** in RViz and mark where the robot really is |

## Topics

| Topic | What it is |
| --- | --- |
| `/cmd_vel` | Drive command (`Twist`) |
| `/body_pose` | Body roll, pitch and height (`Vector3`) |
| `/front_lidar`, `/rear_lidar` | LiDAR point clouds |
| `/scan` | Both LiDARs merged into one flat scan |
| `/imu_driver/imu_central` | IMU |
| `/front_camera` | Camera image |

## Folders

| Path | Contents |
| --- | --- |
| `Dockerfile`, `d1.sh` | Docker setup |
| `src/d1_max_sim/launch` | Launch files |
| `src/d1_max_sim/scripts` | Keyboard control, places, patrol, surprises, leg poses, LiDAR merging, model conversion |
| `src/d1_max_sim/config` | SLAM and Nav2 settings |
| `src/d1_max_sim/worlds` | Gazebo worlds |
| `src/d1_max_real` | Programs for the real robot |
| `dog` | The program that runs on the robot's own computer |
| `robot_check.py` | Lists the real robot's sensors |
| `docs` | Pictures |
| `maps` | Saved maps |
| `places` | Named places for `./d1.sh go` and `./d1.sh patrol` |

## Limits

- This is a simulation. The robot rolls on its wheels and does not walk, climb or move sideways.
- Its position data comes from the simulator and is exact. A real robot's position will drift.
- The programs for the real robot have not been used with a real D1 Max yet.

The robot model comes from [AGIBOT's repository](https://github.com/AgibotTech/Agibot_D1_Max).
`./d1.sh setup` downloads it and AGIBOT's SDK. They are not included here.
