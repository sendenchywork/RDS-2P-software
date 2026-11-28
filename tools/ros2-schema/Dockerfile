FROM ros:humble-ros-base@sha256:a18afd4a42ad603579d03b9012385dfeaf2e848423f0a6c41699766e7849c86c
COPY tools/ros2-schema/generate.py /schemas/generate.py
ENTRYPOINT ["/ros_entrypoint.sh", "python3", "/schemas/generate.py"]
