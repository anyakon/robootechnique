#!/bin/bash

mkdir -p ./sitl

(cd ./sitl && nice ../3rdparty/ardupilot/Tools/autotest/sim_vehicle.py -D -G --out 127.0.0.1:14550 --out 127.0.0.1:14551 -v Rover --add-param-file=../wildthumper.parm --model JSON --aircraft wildthumper --map --console -m "--load-module horizon")
