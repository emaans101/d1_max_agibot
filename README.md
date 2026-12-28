# AGIBOT D1 Max simulation (ROS 2 Humble, Docker)

Simulate, drive, map and navigate the AGIBOT D1 Max robot in Gazebo Fortress. Everything runs in
a Docker container with Ubuntu 22.04 and ROS 2 Humble, so the ROS version on the laptop is not touched.

![Map of the simulated world, made with SLAM](docs/room_map.png)

## Install

    sudo apt install -y docker.io docker-buildx unzip x11-xserver-utils
    sudo usermod -aG docker $USER      # then restart the laptop

In this folder:

    ./d1.sh setup      # builds the image, downloads AGIBOT's robot model, builds the package
    ./d1.sh check      # tests the screen and graphics

`./d1.sh` opens a Humble terminal. Open one for each command below. `./d1.sh stop` stops everything.
This folder appears as `/ws` inside Docker.

## Use

| Task | Command in a Humble terminal |
| --- | --- |
| Model in RViz | `ros2 launch d1_max_sim display.launch.py` |
| Blank world | `ros2 launch d1_max_sim sim.launch.py world:=blank` |
| World with obstacles | `ros2 launch d1_max_sim sim.launch.py world:=room` |
| Keyboard control | `ros2 run d1_max_sim teleop_key.py` |
| SLAM (start the world with `view:=map`) | `ros2 launch d1_max_sim slam.launch.py` |
| Save the map | `ros2 run nav2_map_server map_saver_cli -f /ws/maps/room` |
| Navigation (stop SLAM first) | `ros2 launch d1_max_sim nav.launch.py map:=/ws/maps/room.yaml` |

For navigation, click **2D Goal Pose** in RViz and choose a free spot on the map.

## Folders

- `Dockerfile`, `d1.sh`: the Docker setup
- `src/d1_max_sim`: launch files, worlds, scripts, and SLAM and Nav2 settings
- `maps`: saved maps

## Limits

- The simulated robot rolls on its wheels. It does not walk or move sideways.
- Odometry comes from the simulator and is exact.
- The `./d1.sh robot` connection has not been tested with a real D1 Max. The real robot is driven
  through AGIBOT's SDK, and a bridge from `/cmd_vel` is not included.

The robot model comes from [AGIBOT's repository](https://github.com/AgibotTech/Agibot_D1_Max) and is not
included here.
