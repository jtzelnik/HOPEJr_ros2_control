# Dockerfile: the recipe for the arm's container image. It holds ROS 2 Jazzy, the servo driver
# and its controllers. No RViz and no MoveIt: those run on the PC.

# Start from the official ROS 2 Jazzy image (Ubuntu 24.04). Docker picks the version for this
# computer's processor, so the same file works on the Pi (arm64) and the PC (amd64).
FROM ros:jazzy-ros-base

# Install the ROS packages robot.launch.xml needs. "&&" runs the next command only if the last one
# worked, and "\" continues the line. The final rm deletes the download lists to keep the image small.
RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      ros-jazzy-controller-manager \
      ros-jazzy-joint-state-broadcaster \
      ros-jazzy-joint-trajectory-controller \
      ros-jazzy-robot-state-publisher \
      ros-jazzy-xacro \
 && rm -rf /var/lib/apt/lists/*

# The workspace folder inside the container. Later commands run here.
WORKDIR /ws

# Copy this repo's src folder into the image. It is a copy: editing files outside
# changes nothing inside until you build the image again.
COPY src src

# Compile. "--executor sequential" builds one package at a time, to fit in the Pi's 4 GB of memory.
# hopejr_arm_controllers is skipped because nothing here uses it.
RUN . /opt/ros/jazzy/setup.sh \
 && colcon build --executor sequential --packages-skip hopejr_arm_controllers

# What the container does when it starts. "exec" hands over to ros2 launch completely,
# so that Docker's stop signal reaches it and it can shut down cleanly.
CMD ["bash", "-c", "source install/setup.bash && exec ros2 launch hopejr_arm_bringup robot.launch.xml"]
