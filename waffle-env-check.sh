#!/usr/bin/env bash
# Inspect the VM without installing packages or changing configuration.
set -u
export LC_ALL=C

section() { printf '\n== %s ==\n' "$1"; }

section "OS and resources"
if [[ -r /etc/os-release ]]; then
    ( . /etc/os-release; printf '%s (%s)\n' "$PRETTY_NAME" "${VERSION_CODENAME:-unknown}" )
fi
uname -smr
printf 'CPUs: '; nproc
free -h
df -h --output=source,size,used,avail,pcent,target / "$PWD"
printf 'Desktop session: %s\n' "${XDG_SESSION_TYPE:-unknown}"
if [[ -n ${DISPLAY:-}${WAYLAND_DISPLAY:-} ]]; then
    printf 'Desktop display available in current shell\n'
fi
if command -v glxinfo >/dev/null && command -v timeout >/dev/null; then
    timeout 8 glxinfo -B 2>/dev/null | awk -F ': ' '/OpenGL (vendor|renderer|core profile version) string/ {print $1 ": " $2}'
fi

section "Current tools"
for tool in python3 python git gcc g++ cmake colcon rosdep ros2 gz ign gazebo docker podman distrobox; do
    if command -v "$tool" >/dev/null; then
        printf '%s: %s\n' "$tool" "$(command -v "$tool")"
    fi
done
for interpreter in python3 /usr/bin/python3; do
    if command -v "$interpreter" >/dev/null; then
        "$interpreter" -B -c 'import importlib.util as i, sys; print(sys.executable, sys.version.split()[0]); print("  discoverable:", ", ".join(m for m in ("rclpy", "numpy", "cv2", "yaml") if i.find_spec(m)))' 2>&1
    fi
done
printf 'Active ROS distribution: %s\n' "${ROS_DISTRO:-none}"
for setup in /opt/ros/*/setup.bash; do
    [[ -r $setup ]] && printf '%s\n' "$setup"
done

section "Installed packages"
dpkg-query -W -f='${db:Status-Status}\t${Package}\t${Version}\n' 2>/dev/null |
    awk -F '\t' '$1 == "installed" && $2 ~ /^(ros-[^-]+-(ros-base|desktop|rclpy|ros-gz.*|navigation2|nav2-(bringup|costmap-2d|controller)|slam-toolbox|turtlebot3-gazebo)|ros2-apt-source|gz-(harmonic|sim.*)|libgz-sim.*|ignition-(fortress|gazebo.*)|libignition-gazebo.*|gazebo[0-9]*|python3-(colcon.*|rosdep.*|numpy|opencv|yaml)|docker\.io|docker-ce|podman|distrobox|open-vm-tools(-desktop)?)$/ {print $2, $3}'
printf 'rosdep default apt list: '
if [[ -r /etc/ros/rosdep/sources.list.d/20-default.list ]]; then printf 'present\n'; else printf 'absent\n'; fi

section "Container tools"
for engine in docker podman; do
    if command -v "$engine" >/dev/null; then
        "$engine" --version
    fi
done
if [[ -S /var/run/docker.sock ]]; then
    if [[ -w /var/run/docker.sock ]]; then
        printf 'Default Docker socket is writable by current user\n'
    else
        printf 'Default Docker socket exists, current user lacks write access\n'
    fi
fi

section "Project checkout"
if [[ -f src/mse_simulation/package.xml && -f src/mse_bringup/package.xml ]]; then
    printf 'Found waffle_co_mapy packages in current directory\n'
    git rev-parse --verify HEAD 2>/dev/null || true
else
    printf 'Project packages absent from current directory\n'
fi
