#!/bin/bash

colcon list

case $1 in
  -q|--quick)
    colcon build --event-handlers console_direct+ --packages-select basic_robot thumper_arm --symlink-install
    ;;
  *)
    colcon build --event-handlers console_direct+ --symlink-install
    ;;
esac
