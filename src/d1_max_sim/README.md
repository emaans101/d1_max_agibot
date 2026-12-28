# d1_max_sim

Gazebo Fortress simulation, keyboard teleop, SLAM and Nav2 for the AGIBOT D1 Max.
Runs on Ubuntu 22.04 with ROS 2 Humble; `d1.sh` in the top folder provides that in Docker
(`/ws` inside the container is the `d1_humble` folder on the laptop). It needs AGIBOT's `max_description` package, which is
not included; `./d1.sh setup` downloads it: https://github.com/AgibotTech/Agibot_D1_Max (folder `urdf/max_description`).

    ros2 launch d1_max_sim display.launch.py                 # model in RViz
    ros2 launch d1_max_sim sim.launch.py world:=blank        # empty world
    ros2 launch d1_max_sim sim.launch.py world:=room         # two rooms with obstacles
    ros2 run d1_max_sim teleop_key.py                        # keyboard
    ros2 launch d1_max_sim slam.launch.py                    # mapping
    ros2 launch d1_max_sim nav.launch.py map:=/ws/maps/room.yaml

Options of `sim.launch.py`: `meshes:=true` (detailed model, needs a stronger GPU), `gui:=false`, `rviz:=false`,
`view:=map` (use it with SLAM and Nav2).

What is simplified: the robot rolls on its wheels and does not step or walk sideways;
each LiDAR is a 180 degree half with 32 rows; odometry comes from the simulator and is
exact. Leg gains, wheel friction and the 0.46 m effective wheel spacing were tuned in
simulation and are not AGIBOT values.
