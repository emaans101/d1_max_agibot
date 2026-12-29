#!/usr/bin/env bash
# Runs ROS 2 Humble for the D1 Max in Docker. This folder appears as /ws inside.
#   ./d1.sh setup   build the image, fetch AGIBOT's robot model, build the package
#   ./d1.sh         open a Humble terminal (run it again for each extra terminal)
#   ./d1.sh run CMD open nothing, just run one command in Humble
#   ./d1.sh check   test the screen and graphics connection
#   ./d1.sh go PLACE         simulation: drive to a named place (go --help shows more)
#   ./d1.sh patrol PLACES    simulation: visit places again and again, Ctrl+C stops
#   ./d1.sh surprise THING   simulation: add a chair, box or walking person
#   ./d1.sh robot   open a terminal on the real robot's own ROS network (to look at its sensors)
#   ./d1.sh link    connect this laptop to the real robot; leave it running
#   ./d1.sh lab     open a terminal for mapping and navigating with the real robot
#   ./d1.sh stop    stop everything (files in this folder are kept)
set -euo pipefail
HERE="$(dirname "$(readlink -f "$0")")"
IMAGE=d1-humble
NAME=d1-humble
MODEL_REPO=https://github.com/AgibotTech/Agibot_D1_Max.git
ROBOT_IP=192.168.168.100      # the robot's navigation computer

[ "$(id -u)" -ne 0 ] || { echo "Run this without sudo."; exit 1; }

start() {
  [ -z "$(docker ps -q -f "name=^${NAME}$")" ] || return 0
  docker rm -f "$NAME" >/dev/null 2>&1 || true
  local gpu=()
  if [ -d /dev/dri ]; then
    gpu+=(--device /dev/dri)
    # the container user needs the groups that own the graphics devices
    for g in $(stat -c %g /dev/dri/card* /dev/dri/renderD* 2>/dev/null | sort -u); do
      gpu+=(--group-add "$g")
    done
  else
    echo "Note: no /dev/dri here, graphics will be slow."
  fi
  docker run -d --init --name "$NAME" --network host --ipc host ${gpu[@]+"${gpu[@]}"} \
    -v /tmp/.X11-unix:/tmp/.X11-unix:ro -v "$HERE:/ws" "$IMAGE" sleep infinity >/dev/null
}

enter() {   # enter [-e VAR=value ...] -- command
  local opts=(-e "DISPLAY=${DISPLAY:-:0}" -e QT_QPA_PLATFORM=xcb -e QT_X11_NO_MITSHM=1)
  while [ "$1" != "--" ]; do opts+=("$1"); shift; done; shift
  [ -t 0 ] && opts+=(-it)
  # allow only your own user to open windows from the container
  command -v xhost >/dev/null && xhost "+si:localuser:$(id -un)" >/dev/null 2>&1 || true
  docker exec "${opts[@]}" "$NAME" "$@"
}

# Real robot: its own programs use domain 24. Ours use 25, so the two cannot mix.
ROBOT=(-e ROS_DOMAIN_ID=24 -e RMW_IMPLEMENTATION=rmw_zenoh_cpp)
LAB=(-e ROS_DOMAIN_ID=25 -e RMW_IMPLEMENTATION=rmw_zenoh_cpp)
# Simulation: own ROS domain, this laptop only, so it can never reach a real robot.
SIM=(-e ROS_DOMAIN_ID=42 -e ROS_LOCALHOST_ONLY=1)

case "${1:-shell}" in
  setup)
    docker build -t "$IMAGE" --build-arg "UID=$(id -u)" --build-arg "GID=$(id -g)" "$HERE"
    docker rm -f "$NAME" >/dev/null 2>&1 || true
    start
    enter -- bash -c "set -e
      if [ ! -d src/max_description ]; then
        rm -rf /tmp/agibot
        git clone --depth 1 $MODEL_REPO /tmp/agibot
        rm -rf /tmp/agibot/urdf/max_description/{build,install,log}
        cp -r /tmp/agibot/urdf/max_description src/ && rm -rf /tmp/agibot
      fi
      # AGIBOT's SDK, one per robot software version. Fixed commits, so nothing changes unnoticed.
      get_sdk() {
        [ ! -d sdk/\$1 ] || return 0
        rm -rf /tmp/sdk && git clone -q --filter=blob:none --no-checkout $MODEL_REPO /tmp/sdk
        dir=\"ubuntu22.04(x86_64_arm64)/RobotSDK-\$1\"
        git -C /tmp/sdk checkout -q \$2 -- \"\$dir/include\" \"\$dir/lib\"
        mkdir -p sdk && cp -r \"/tmp/sdk/\$dir\" sdk/\$1 && rm -rf /tmp/sdk
      }
      get_sdk 0.2.1 6238ff1e2b96081142fe721dc883518f074cce92
      get_sdk 0.1.1 73947555352020f60648efa0c33ed0e5fa22f8f7
      source /opt/ros/humble/setup.bash
      colcon build --symlink-install --cmake-args -DBUILD_TESTING=OFF"
    echo "Ready. Open a Humble terminal with: ./d1.sh" ;;
  shell) start; enter "${SIM[@]}" -- bash ;;
  run)   shift; start; enter "${SIM[@]}" -- bash -ic 'exec "$@"' _ "$@" ;;
  go|patrol|surprise)
    what=$1; shift; start
    case $what in patrol) set -- go.py --patrol "$@" ;; *) set -- "$what.py" "$@" ;; esac
    enter "${SIM[@]}" -- bash -ic 'exec ros2 run d1_max_sim "$@"' _ "$@" ;;
  check)
    start
    enter -- bash -c 'xdpyinfo >/dev/null 2>&1 && echo "Screen: OK" || echo "Screen: NOT reachable"
      glxinfo -B 2>/dev/null | grep -E "OpenGL renderer|Accelerated" || echo "Graphics: no OpenGL"' ;;
  robot)
    shift; start
    if [ $# -gt 0 ]; then enter "${ROBOT[@]}" -- bash -ic 'exec "$@"' _ "$@"
    else enter "${ROBOT[@]}" -- bash; fi ;;
  link)
    start
    echo "Connecting to $ROBOT_IP. Leave this terminal open. Ctrl+C disconnects."
    enter "${LAB[@]}" -e "ZENOH_CONFIG_OVERRIDE=connect/endpoints=[\"tcp/$ROBOT_IP:7447\"];listen/endpoints=[\"tcp/0.0.0.0:7447\"]" \
      -- bash -ic 'exec ros2 run rmw_zenoh_cpp rmw_zenohd' ;;
  lab)
    shift; start
    if [ $# -gt 0 ]; then enter "${LAB[@]}" -- bash -ic 'exec "$@"' _ "$@"
    else enter "${LAB[@]}" -- bash; fi ;;
  stop) docker rm -f "$NAME" >/dev/null 2>&1 || true; echo "Stopped." ;;
  *) sed -n '2,14p' "$0"; exit 1 ;;
esac
