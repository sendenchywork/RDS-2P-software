# Application ROS environment, deliberately separate from both transport images.
# The base tag is produced by ros.Dockerfile from digest-pinned ROS sources.
FROM rds2p/ros-runtime:humble
WORKDIR /ws
COPY docker/zenoh-native/interfaces/ src/ftservo_ros/
COPY ros_packages/src/ftservo_ros/msg/MotorCommand.msg ros_packages/src/ftservo_ros/msg/MotorCommands.msg src/ftservo_ros/msg/
RUN . /opt/ros/humble/setup.sh && colcon build --packages-select ftservo_ros
COPY docker/zenoh-native/ros-sim-entrypoint.sh /ros-sim-entrypoint.sh
ENTRYPOINT ["/bin/bash", "/ros-sim-entrypoint.sh"]
CMD ["sleep", "infinity"]
