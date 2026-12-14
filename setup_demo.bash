# Source this from the workspace root in each new terminal.
source /opt/ros/jazzy/setup.bash
if [[ -d "$PWD/.deps/opt/ros/jazzy" ]]; then
  local_ros="$PWD/.deps/opt/ros/jazzy"
  export PATH="$PWD/.deps/usr/bin:$local_ros/bin:$PATH"
  export GIT_EXEC_PATH="$PWD/.deps/usr/lib/git-core"
  export AMENT_PREFIX_PATH="$local_ros:$AMENT_PREFIX_PATH"
  export PYTHONPATH="$local_ros/lib/python3.12/site-packages:$PYTHONPATH"
fi
export ROS_LOG_DIR="$PWD/log/ros"
if [[ -f install/local_setup.bash ]]; then source install/local_setup.bash; fi
