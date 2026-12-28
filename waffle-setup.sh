#!/usr/bin/env bash
# Build and run waffle_co_mapy with ROS 2 Jazzy on an Ubuntu 22.04 host.
set -euo pipefail

usage() {
    cat <<'EOF'
Usage:
  bash waffle-setup.sh                  Install dependencies and build
  bash waffle-setup.sh run              Build if needed and launch Gazebo + RViz
  bash waffle-setup.sh run --headless   Launch without Gazebo GUI or RViz
  bash waffle-setup.sh run --rviz       Launch with RViz only
Additional ROS launch arguments can follow the run mode.
EOF
}

die() { printf '%s\n' "$*" >&2; exit 1; }

action=${1:-setup}
mode=gui
case "$action" in
    setup) if (( $# )); then shift; fi ;;
    run)
        shift
        case "${1:-}" in
            --headless) mode=headless; shift ;;
            --rviz) mode=rviz; shift ;;
        esac ;;
    -h|--help) usage; exit 0 ;;
    *) usage >&2; exit 2 ;;
esac
if [[ $action == setup && $# -ne 0 ]]; then usage >&2; exit 2; fi
(( EUID != 0 )) || die 'Run this script as your ordinary user, without sudo.'
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
repo=$(pwd -P)
[[ -f src/mse_bringup/package.xml && -f src/mse_simulation/package.xml ]] ||
    die 'Place this script at the root of the waffle_co_mapy checkout.'

install_host_packages() {
    local missing=() package
    for package in "$@"; do
        if [[ $(dpkg-query -W -f='${db:Status-Status}' "$package" 2>/dev/null) != installed ]]; then
            missing+=("$package")
        fi
    done
    if (( ${#missing[@]} )); then
        sudo apt-get update
        sudo apt-get install -y --no-remove "${missing[@]}"
    fi
}

if ! command -v podman >/dev/null; then
    install_host_packages podman uidmap slirp4netns fuse-overlayfs
fi
podman info >/dev/null
state="$repo/.waffle-jazzy"
mkdir -p "$state/home"
printf '*\n' > "$state/.gitignore"

temp=$(mktemp -d)
trap 'rm -rf -- "$temp"' EXIT
context="$temp/image"
mkdir -p "$context/dependencies"
shopt -s nullglob
for manifest in src/*/package.xml; do
    package_dir=$(basename "$(dirname "$manifest")")
    mkdir -p "$context/dependencies/$package_dir"
    cp -- "$manifest" "$context/dependencies/$package_dir/package.xml"
done

cat > "$context/Containerfile" <<'EOF'
FROM docker.io/library/ros:jazzy-ros-base-noble
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
COPY dependencies /tmp/waffle-dependencies
RUN apt-get update \
 && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
      build-essential cmake python3-colcon-common-extensions python3-rosdep \
      libboost-serialization-dev libboost-thread-dev libgl1-mesa-dri \
      libegl-mesa0 ros-jazzy-ros-gz \
 && (test -s /etc/ros/rosdep/sources.list.d/20-default.list || rosdep init) \
 && rosdep update --rosdistro jazzy \
 && DEBIAN_FRONTEND=noninteractive rosdep install --from-paths /tmp/waffle-dependencies \
      --ignore-src --rosdistro jazzy -y \
 && rm -rf /var/lib/apt/lists/* /tmp/waffle-dependencies /root/.ros/rosdep \
 && source /opt/ros/jazzy/setup.bash \
 && gz sim --versions | grep -E '(^|[^0-9])8\.[0-9]+\.[0-9]+'
EOF

image_hash=$(
    cd "$context"
    sha256sum Containerfile dependencies/*/package.xml | sha256sum
)
image="localhost/waffle-co-mapy-jazzy:${image_hash:0:16}"
if ! podman image exists "$image"; then
    printf '%s\n' 'Building the isolated Ubuntu 24.04 / Jazzy / Harmonic image...'
    podman build --tag "$image" "$context"
fi

container_options=(
    --rm --userns=keep-id --workdir /workspace
    --volume "$repo:/workspace:rw"
    --env HOME=/workspace/.waffle-jazzy/home
    --env ROS_LOG_DIR=/workspace/.waffle-jazzy/ros-log
    --env LIBGL_ALWAYS_SOFTWARE=1
)
podman run "${container_options[@]}" "$image" bash -ec '
    colcon --log-base .waffle-jazzy/log build \
        --base-paths src --build-base .waffle-jazzy/build \
        --install-base .waffle-jazzy/install --symlink-install --parallel-workers 4 \
        --cmake-args -DBUILD_TESTING=OFF
    source .waffle-jazzy/install/setup.bash
    python3 -c "import rclpy, numpy, cv2, yaml"
    tb3_share="$(ros2 pkg prefix --share turtlebot3_gazebo)"
    test -r "$tb3_share/models/turtlebot3_waffle_pi/model.sdf"
    test -r "$tb3_share/urdf/turtlebot3_waffle_pi.urdf"
    ros2 launch mse_bringup exploration.launch.py --show-args
' waffle-build

if [[ $action == setup ]]; then
    printf '\n%s\n' 'Build and launch-argument check passed.' \
        'Start the simulation with: bash waffle-setup.sh run' \
        'For a terminal-only run:  bash waffle-setup.sh run --headless'
    exit 0
fi

launch_options=()
if [[ $mode == headless ]]; then
    launch_options+=(gui:=false use_rviz:=false)
else
    [[ ${DISPLAY:-} == :* && -d /tmp/.X11-unix ]] ||
        die 'Open a terminal on the VM desktop, or use run --headless.'
    if ! command -v xauth >/dev/null; then install_host_packages xauth; fi
    xauth nlist "$DISPLAY" > "$temp/xauth-list"
    [[ -s $temp/xauth-list ]] ||
        die 'No X11 authorization cookie for this display. Use run --headless or check XAUTHORITY.'
    # Match the same cookie from the container, which has its own hostname.
    sed 's/^..../ffff/' "$temp/xauth-list" | xauth -f "$temp/Xauthority" nmerge -
    container_options+=(
        --volume /tmp/.X11-unix:/tmp/.X11-unix:ro
        --volume "$temp/Xauthority:/tmp/waffle.Xauthority:ro"
        --env "DISPLAY=$DISPLAY" --env XAUTHORITY=/tmp/waffle.Xauthority
        --env QT_QPA_PLATFORM=xcb --env QT_X11_NO_MITSHM=1
    )
    if [[ $mode == rviz ]]; then launch_options+=(gui:=false use_rviz:=true); fi
fi

podman run "${container_options[@]}" "$image" bash -ec '
    source .waffle-jazzy/install/setup.bash
    exec ros2 launch mse_bringup exploration.launch.py "$@"
' waffle-run "${launch_options[@]}" "$@"
