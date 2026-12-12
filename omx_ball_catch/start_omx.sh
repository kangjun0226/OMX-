#!/usr/bin/env bash
set -e -o pipefail

project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
omx_workspace="$HOME/open_manipulator"

detect_only=false
if [[ "${1:-}" == --panel-managed ]]; then
    launch_manager=false
    shift
else
    launch_manager=true
fi
launch_args=("start_manager:=$launch_manager")
if [[ "$launch_manager" == false && "${OMX_RAISED_TEST_HOME:-0}" == 1 ]]; then
    launch_args+=(raised_test_home:=true)
fi
discovery_args=()
wrist_first=false
case "${1:-}" in
    --detect-only)
        detect_only=true
        shift
        ;;
    --inference)
        discovery_args=(--follower-only)
        camera2_width=640
        camera2_height=480
        shift
        start_throw_panel=false
        while [[ "${1:-}" == --wrist-first || "${1:-}" == --camera2-low-res || "${1:-}" == --with-throw ]]; do
            case "$1" in
                --with-throw) start_throw_panel=true ;;
                --wrist-first) wrist_first=true ;;
                --camera2-low-res) camera2_width=320; camera2_height=240 ;;
            esac
            shift
        done
        launch_args+=(start_leader:=false "start_throw_panel:=$start_throw_panel" "camera2_width:=$camera2_width" "camera2_height:=$camera2_height")
        ;;
esac

source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-3}"
hardware=$(/usr/bin/python3 "$project_dir/omx_ball_catch/discover_hardware.py" "${discovery_args[@]}" "$@")
mapfile -t devices <<< "$hardware"
if [[ "${#devices[@]}" -ne 5 ]]; then
    printf '%s\n' 'OMX hardware detection did not return the expected arm and camera fields.' >&2
    exit 1
fi

printf 'OMX-F: %s\nOMX-L: %s\nFixed camera: %s\nGripper camera: %s\nAdditional camera: %s\n' "${devices[@]}"
if [[ "$detect_only" == true ]]; then
    exit 0
fi

exec 9>"${XDG_RUNTIME_DIR:-/tmp}/omx-bringup-$(id -u).lock"
if ! flock -n 9; then
    printf '%s\n' 'OMX bringup is already running. Stop it before starting another mode.' >&2
    exit 1
fi

cd "$omx_workspace"
colcon build --symlink-install --packages-up-to \
    open_manipulator_bringup om_joint_trajectory_command_broadcaster
source install/setup.bash

cd "$project_dir"
colcon build --symlink-install --packages-select omx_ball_catch
source install/local_setup.bash

camera1_device=${devices[2]}
camera2_device=${devices[3]}
if [[ "$wrist_first" == true ]]; then
    camera1_device=${devices[3]}
    camera2_device=${devices[2]}
    printf 'Model input camera1 (wrist): %s\nModel input camera2 (fixed): %s\n' \
        "$camera1_device" "$camera2_device"
fi

# ROS 2 rejects empty name:= arguments. Omit unavailable optional devices.
if [[ -n "${devices[1]}" ]]; then
    launch_args+=("leader_port:=${devices[1]}")
fi
if [[ -n "${devices[4]}" && "${devices[4]}" != - ]]; then
    launch_args+=("camera3_device:=${devices[4]}")
fi

exec ros2 launch open_manipulator_bringup omx_ai.launch.py \
    "follower_port:=${devices[0]}" \
    "camera1_device:=$camera1_device" "camera2_device:=$camera2_device" \
    "${launch_args[@]}"
