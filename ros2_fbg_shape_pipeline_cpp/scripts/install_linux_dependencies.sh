#!/bin/bash
set -euo pipefail

usage() {
  cat <<'USAGE'
Install build and runtime dependencies for the Linux ROS 2 stack.

Usage:
  bash ./install_linux_dependencies.sh [--ros-distro <name>] [--skip-rosdep-init]

Options:
  --ros-distro <name>   ROS 2 distribution (default: jazzy).
  --skip-rosdep-init    Skip optional rosdep setup.
  -h, --help            Show this help text.

Configure the ROS apt repository before using the system installation.
If FBG_ROS_SETUP names an existing ROS setup file, install only Ubuntu
dependencies and use the ROS packages provided by that underlay.
USAGE
}

ROS_DISTRO_ARG=""
SKIP_ROSDEP_INIT=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --ros-distro)
      if [[ $# -lt 2 ]]; then
        echo "Error: --ros-distro requires a value." >&2
        usage
        exit 1
      fi
      ROS_DISTRO_ARG="$2"
      shift 2
      ;;
    --skip-rosdep-init)
      SKIP_ROSDEP_INIT=1
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "Error: unknown option '$1'." >&2
      usage
      exit 1
      ;;
  esac
done

TARGET_DISTRO="${ROS_DISTRO_ARG:-jazzy}"
APT=(apt-get)
AS_ROOT=()
if [[ "$EUID" -ne 0 ]]; then
  APT=(sudo apt-get)
  AS_ROOT=(sudo)
fi

PACKAGES=(build-essential cmake git python3 python3-colcon-common-extensions
          libboost-system-dev netcat-openbsd)
if [[ "$TARGET_DISTRO" == "jazzy" ]]; then
  PACKAGES+=(liblttng-ust1t64 libspdlog1.12)
fi

if [[ -n "${FBG_ROS_SETUP:-}" ]]; then
  if [[ ! -r "$FBG_ROS_SETUP" ]]; then
    echo "Cannot read the ROS setup file: $FBG_ROS_SETUP" >&2
    exit 1
  fi
  echo "Using the existing ROS underlay at $FBG_ROS_SETUP."
  SKIP_ROSDEP_INIT=1
else
  ROS_PREFIX="ros-${TARGET_DISTRO}"
  PACKAGES+=(
    "$ROS_PREFIX-ros-base"
    "$ROS_PREFIX-ament-cmake-gtest"
    "$ROS_PREFIX-ament-lint-auto"
    "$ROS_PREFIX-ament-lint-common"
    "$ROS_PREFIX-rosidl-default-generators"
    "$ROS_PREFIX-tf2-ros"
  )
  if [[ "$SKIP_ROSDEP_INIT" -eq 0 ]]; then
    PACKAGES+=(python3-rosdep)
  fi
fi

"${APT[@]}" update
"${APT[@]}" install -y "${PACKAGES[@]}"

if [[ "$SKIP_ROSDEP_INIT" -eq 0 ]]; then
  if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
    "${AS_ROOT[@]}" rosdep init
  fi

  rosdep update
fi
echo "Dependency installation complete."
