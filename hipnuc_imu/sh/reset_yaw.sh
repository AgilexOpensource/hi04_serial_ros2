#!/bin/bash
# Unlock the head IMU command channel, then reset yaw.
# Prints one line for log capture: 成功, or 报错: <step>: <reason>.
#
# Usage: reset_yaw.sh [service_prefix]
#        ros2 run hipnuc_imu reset_yaw.sh [service_prefix]
#   service_prefix defaults to /imu_head/IMU_publisher

set -u

if (($# > 1)); then
    printf '报错: 参数过多，用法: %s [service_prefix]\n' "$0"
    exit 1
fi

SERVICE_PREFIX="${1:-/imu_head/IMU_publisher}"
SERVICE_PREFIX="${SERVICE_PREFIX%/}"
if [[ -z "$SERVICE_PREFIX" ]]; then
    printf '报错: service_prefix 不能为空\n'
    exit 1
fi
CALL_TIMEOUT=20

fail() {
    printf '报错: %s\n' "$1"
    exit 1
}

ensure_ros2() {
    if command -v ros2 >/dev/null 2>&1; then
        return 0
    fi
    local script_dir ros_setup ws_setup
    script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
    ros_setup="/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
    ws_setup="${script_dir}/../../../setup.bash"
    if [[ ! -f "$ws_setup" ]]; then
        ws_setup="/home/agilex/develop/lookie_ws/aaa_ws/install/setup.bash"
    fi
    if [[ -f "$ros_setup" ]]; then
        # shellcheck disable=SC1090
        source "$ros_setup"
    fi
    if [[ -f "$ws_setup" ]]; then
        # shellcheck disable=SC1090
        source "$ws_setup"
    fi
    command -v ros2 >/dev/null 2>&1
}

call_trigger() {
    local name=$1
    local output rc=0
    output=$(timeout "$CALL_TIMEOUT" ros2 service call \
        "${SERVICE_PREFIX}/${name}" std_srvs/srv/Trigger '{}' 2>&1) || rc=$?
    if (( rc == 124 )); then
        fail "${name}: 服务调用超时（${CALL_TIMEOUT}s）"
    fi
    if [[ "$output" =~ success=(True|False),\ message=\'([^\']*)\' ]]; then
        if [[ "${BASH_REMATCH[1]}" == True ]]; then
            return 0
        fi
        local msg="${BASH_REMATCH[2]}"
        [[ -n "$msg" ]] || msg="success=False"
        fail "${name}: ${msg}"
    fi
    local flat
    flat=$(printf '%s' "$output" | tr '\n' ' ' | sed 's/[[:space:]]\+/ /g; s/^ //; s/ $//')
    [[ -n "$flat" ]] || flat="ros2 service call 退出码 ${rc}"
    fail "${name}: ${flat}"
}

if ! ensure_ros2; then
    fail "reset_yaw: 找不到 ros2，请先 source ROS 环境"
fi

call_trigger reset_command_channel
call_trigger reset_yaw
printf '%s\n' "成功"
