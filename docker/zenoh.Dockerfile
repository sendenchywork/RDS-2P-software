# Same ROS distribution and overlay layout as docker/desktop.Dockerfile.
ARG ROS_BASE=ros:humble-ros-base
FROM ${ROS_BASE}
ARG DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake git curl unzip libyaml-cpp-dev python3-pip \
      python3-colcon-common-extensions ros-humble-sensor-msgs \
    && rm -rf /var/lib/apt/lists/*

RUN python3 -m pip install --no-cache-dir eclipse-zenoh==1.10.0
RUN set -eu; \
    case "$(dpkg --print-architecture)" in \
      amd64) arch=x86_64; sha=9405459635d80977e983840ccec14994482bcf600cefaa2faf8d14e00cb83848 ;; \
      arm64) arch=aarch64; sha=d10cd9b06f4ad0d26785c6a1054011f2efeeae6355ab0de514d335a1d7ff9d9f ;; \
      *) echo "Zenoh Remote API build supports amd64 and arm64" >&2; exit 1 ;; \
    esac; \
    curl -fsSL --retry 3 -o /tmp/remote.zip \
      "https://github.com/eclipse-zenoh/zenoh-ts/releases/download/1.10.0/zenoh-ts-1.10.0-${arch}-unknown-linux-gnu-standalone.zip"; \
    echo "$sha  /tmp/remote.zip" | sha256sum -c -; \
    unzip -p /tmp/remote.zip zenoh-bridge-remote-api > /usr/local/bin/zenoh-bridge-remote-api; \
    chmod 755 /usr/local/bin/zenoh-bridge-remote-api; rm /tmp/remote.zip; \
    zenoh-bridge-remote-api --version

WORKDIR /opt/rds2p/ros-ws
COPY ros_packages/src/ftservo_ros/ src/ftservo_ros/
ARG FTSERVO_REV=d09c8d9db3f7b69334b117af527b5ff9b809aa2c
RUN set -e; lib=src/ftservo_ros/library/FTServoLibrary; \
    if [ ! -f "$lib/src/SCSCL.cpp" ]; then \
      git init -q "$lib"; \
      git -C "$lib" fetch -q --depth 1 https://github.com/ShiWarai/FTServoLibrary.git "$FTSERVO_REV"; \
      git -C "$lib" checkout -q --detach FETCH_HEAD; \
    fi; \
    . /opt/ros/humble/setup.sh; \
    colcon build --packages-select ftservo_ros --install-base /opt/rds2p/install; \
    . /opt/rds2p/install/setup.sh; \
    test -x /opt/rds2p/install/ftservo_ros/lib/ftservo_ros/motor_controller_node; \
    ros2 interface show ftservo_ros/msg/MotorCommands; \
    python3 -c 'from ftservo_ros.msg import MotorCommands; from rclpy.type_support import check_for_type_support; check_for_type_support(MotorCommands)'

COPY docker/entrypoint.sh /entrypoint.sh
COPY experiments/rds-2p_mujoco_wasm/tools/zenoh/bridge.py /opt/rds2p/bridge.py
ENTRYPOINT ["/bin/bash", "/entrypoint.sh"]
CMD ["python3", "/opt/rds2p/bridge.py"]
