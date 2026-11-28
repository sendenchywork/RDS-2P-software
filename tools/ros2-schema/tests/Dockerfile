FROM ros:humble-ros-base@sha256:a18afd4a42ad603579d03b9012385dfeaf2e848423f0a6c41699766e7849c86c
ENV DEBIAN_FRONTEND=noninteractive
RUN sed -i 's|http://archive.ubuntu.com|https://archive.ubuntu.com|g; s|http://security.ubuntu.com|https://security.ubuntu.com|g' /etc/apt/sources.list \
    && apt-get -o Acquire::Retries=3 -o Acquire::http::Timeout=20 -o Acquire::https::Timeout=20 update \
    && apt-get install -y --no-install-recommends \
      ros-humble-rmw-cyclonedds-cpp=1.3.6-1jammy.20261105.210505 \
      ros-humble-cyclonedds=0.10.5-2jammy.20260226.013234 \
      ros-humble-iceoryx-binding-c=2.0.5-1jammy.20260226.012512 \
      ros-humble-iceoryx-hoofs=2.0.5-1jammy.20260226.011054 \
      ros-humble-iceoryx-posh=2.0.5-1jammy.20260226.011738 \
      acl=2.3.1-1 libacl1-dev=2.3.1-1 libattr1-dev=1:2.5.1-1ubuntu0.1 \
    && rm -rf /var/lib/apt/lists/*
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
WORKDIR /ws
COPY tools/ros2-zenoh-spike/interfaces/ src/ftservo_ros/
COPY ros_packages/src/ftservo_ros/msg/MotorCommand.msg ros_packages/src/ftservo_ros/msg/MotorCommands.msg src/ftservo_ros/msg/
COPY tools/ros2-schema/tests/interfaces/ src/
RUN . /opt/ros/humble/setup.sh && colcon build --event-handlers console_direct+ --packages-up-to ftservo_ros schema_test
COPY tools/ros2-schema/generate.py /schemas/generate.py
COPY tools/ros2-schema/types.json /schemas/types.json
COPY tools/ros2-schema/tests/ros_fixtures.py tools/ros2-schema/tests/test_generator.py /tests/
COPY tools/ros2-zenoh-spike/ros-entrypoint.sh /tests/entrypoint.sh
ENTRYPOINT ["/bin/bash", "/tests/entrypoint.sh"]
