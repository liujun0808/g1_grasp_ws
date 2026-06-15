docker build -t g1-grasp-ros2-foxy -f .devcontainer/Dockerfile .
docker run --rm -it `
  -v ${PWD}:/workspaces/g1_grasp_ws `
  -w /workspaces/g1_grasp_ws `
  g1-grasp-ros2-foxy `
  bash -lc "source /opt/ros/foxy/setup.bash && colcon build --symlink-install"
