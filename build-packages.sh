#!/bin/bash

# only src/: the 3rdparty submodules contain packages that must not be built here
colcon list --base-paths src

case $1 in
  -q|--quick)
    colcon build --base-paths src --event-handlers console_direct+ --packages-select basic_robot thumper_arm --symlink-install
    ;;
  *)
    colcon build --base-paths src --event-handlers console_direct+ --symlink-install
    ;;
esac
